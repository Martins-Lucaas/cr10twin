"""
Orquestrador da célula de manufatura (modo autônomo opcional).

No modo GUI (padrão), este nó apenas agrega e republica o estado do sistema.
No modo autônomo (autonomous:=true), executa o ciclo completo sem intervenção:
  Advance → Detect → Grasp → Repeat
Todo passo tem prazo. Ciclo que falha é contado, o objeto dele sai da esteira e
a fila segue. O fim do ciclo é lido no contador `cycles` de /cell/status, que
não se perde como uma mensagem única. Uma parada (/cell/stop, E-STOP do painel)
encerra a fila: nada volta a andar sozinho depois dela.

Publica:
  /pipeline/status  (std_msgs/String JSON) — estado consolidado

Subscreve:
  /conveyor/status  (String JSON)
  /cell/status      (String JSON)
  /detected_objects (Detection2DArray)
"""

from __future__ import annotations

import json
import time
from enum import Enum, auto

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray


class AutoState(Enum):
    IDLE     = auto()
    ADVANCE  = auto()
    WAIT_OBJ = auto()
    GRASP    = auto()
    WAIT_END = auto()
    CLEAR    = auto()
    DONE     = auto()


class PipelineNode(Node):

    def __init__(self):
        super().__init__('conveyor_pipeline')

        self.declare_parameter('autonomous', False)
        self.declare_parameter('loop_rate_hz', 5.0)
        self.declare_parameter('detect_timeout_s', 30.0)
        self.declare_parameter('grasp_timeout_s', 300.0)
        self.declare_parameter('total_cycles', 3)

        self._auto     = self.get_parameter('autonomous').value
        rate           = self.get_parameter('loop_rate_hz').value
        self._det_tmo  = self.get_parameter('detect_timeout_s').value
        self._gsp_tmo  = self.get_parameter('grasp_timeout_s').value
        self._max_cyc  = self.get_parameter('total_cycles').value

        self._conveyor: dict = {}
        self._cell:     dict = {}
        self._last_det: str | None = None
        self._cycle:    int  = 0
        self._ok:       int  = 0
        self._cycles0:  int  = 0        # contador do executor ao pedir a pega
        self._stops0: int | None = None # paradas do executor antes da fila
        self._future         = None     # resposta de serviço esperada

        self._auto_state = AutoState.IDLE
        self._state_t    = time.monotonic()

        self.create_subscription(
            String, '/conveyor/status', self._cb_conv, 10)
        self.create_subscription(
            String, '/cell/status', self._cb_cell, 10)
        self.create_subscription(
            Detection2DArray, '/detected_objects', self._cb_det, 10)

        self._pub = self.create_publisher(String, '/pipeline/status', 10)
        self.create_timer(1.0 / rate, self._step)

        if self._auto:
            self._adv_cli = self.create_client(Trigger, '/conveyor/advance')
            self._ret_cli = self.create_client(Trigger, '/conveyor/retreat')
            self._gsp_cli = self.create_client(Trigger, '/cell/execute_grasp')

        mode = 'autônomo' if self._auto else 'GUI'
        self.get_logger().info(f'Pipeline iniciado — modo: {mode}')

    def _cb_conv(self, msg: String):
        try:
            self._conveyor = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _cb_cell(self, msg: String):
        try:
            self._cell = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _cb_det(self, msg: Detection2DArray):
        if msg.detections:
            self._last_det = msg.detections[0].results[0].hypothesis.class_id
        else:
            self._last_det = None

    def _step(self):
        status = {
            'conveyor': self._conveyor,
            'cell': self._cell,
            'last_detected': self._last_det,
            'cycle': self._cycle,
        }
        if self._auto:
            status['auto_state'] = self._auto_state.name
            self._step_auto()
        self._pub.publish(String(data=json.dumps(status)))

    def _goto(self, state: AutoState) -> None:
        self._auto_state = state
        self._state_t = time.monotonic()
        self._future = None

    def _ask(self, client) -> Trigger.Response | None:
        """Pede (uma vez) e devolve a resposta quando ela chega."""
        if self._future is None:
            if client.service_is_ready():
                self._future = client.call_async(Trigger.Request())
            return None
        if not self._future.done():
            return None
        answer, self._future = self._future.result(), None
        return answer

    def _finish(self, success: bool, reason: str = '') -> None:
        self._cycle += 1
        self._ok += success
        text = f'Ciclo {self._cycle}/{self._max_cyc}: '
        if success:
            self.get_logger().info(text + 'entregue.')
            self._goto(AutoState.IDLE)
        else:
            self.get_logger().error(text + f'falhou ({reason}).')
            self._goto(AutoState.CLEAR)

    def _step_auto(self):
        """FSM autônoma para processar a fila de objetos sem GUI."""
        elapsed = time.monotonic() - self._state_t

        stops = self._cell.get('stops')
        if self._stops0 is None:
            self._stops0 = stops
        elif stops is not None and stops > self._stops0 \
                and self._auto_state != AutoState.DONE:
            self.get_logger().warn(
                f'Célula parada: fila encerrada com {self._ok} de '
                f'{self._cycle} ciclos entregues.')
            self._goto(AutoState.DONE)
            return

        match self._auto_state:
            case AutoState.IDLE:
                if self._cycle >= self._max_cyc:
                    self._goto(AutoState.DONE)
                    self.get_logger().info(
                        f'Pipeline autônomo: {self._ok} de {self._cycle} ciclos entregues.')
                elif self._conveyor.get('has_object'):
                    self._goto(AutoState.WAIT_OBJ)
                else:
                    self._goto(AutoState.ADVANCE)

            case AutoState.ADVANCE:
                answer = self._ask(self._adv_cli)
                if answer is not None and answer.success:
                    self._goto(AutoState.WAIT_OBJ)
                elif elapsed > self._det_tmo:
                    self._finish(False, 'a esteira não trouxe objeto')

            case AutoState.WAIT_OBJ:
                if self._conveyor.get('has_object') and self._last_det:
                    self._goto(AutoState.GRASP)
                elif elapsed > self._det_tmo:
                    self._finish(False, 'a câmera não viu o objeto')

            case AutoState.GRASP:
                if self._future is None:
                    self._cycles0 = self._cell.get('cycles', 0)
                answer = self._ask(self._gsp_cli)
                if answer is not None and answer.success:
                    self._goto(AutoState.WAIT_END)
                elif elapsed > self._det_tmo:
                    self._finish(False, answer.message if answer else
                                 'o executor não respondeu')

            case AutoState.WAIT_END:
                if self._cell.get('cycles', 0) > self._cycles0:
                    last = self._cell.get('last_cycle') or {}
                    self._finish(last.get('success', False), last.get('reason', ''))
                elif elapsed > self._gsp_tmo:
                    self._finish(False, 'prazo do grasp esgotado')

            case AutoState.CLEAR:
                if (not self._conveyor.get('has_object')
                        or self._ask(self._ret_cli) is not None
                        or elapsed > self._det_tmo):
                    self._goto(AutoState.IDLE)

            case AutoState.DONE:
                pass   # pipeline encerrado


def main(args=None):
    rclpy.init(args=args)
    node = PipelineNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():      # senão, só o Ctrl+C derrubando o ROS no meio
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
