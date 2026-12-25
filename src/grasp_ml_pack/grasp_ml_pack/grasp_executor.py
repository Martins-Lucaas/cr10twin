"""
Executor de grasp da célula de manufatura com esteira.

Quem diz o que há na estação, e onde, é a câmera, numa imagem tirada depois do
pedido; cada objeto tem a sua pega, em grasp_strategy.py
(doc/estrategia_de_pega.md). Aqui ficam o movimento do braço e da mão e a
conferência de cada etapa: contato ao fechar, objeto no ar ao subir, objeto
dentro da caixa ao soltar. Pega que falha é refeita uma vez: o braço sai da
frente da câmera, ela olha de novo, e a mão vai aonde o objeto ficou.

Serviços (std_srvs/Trigger; respondem na hora, o movimento roda em thread):
  /cell/execute_grasp  pega o objeto que a câmera vê e entrega na caixa dele
  /cell/approach       mão aberta, acima do objeto
  /cell/hover          desce até o ponto da pega, sem fechar
  /cell/pick           pega e fica com o objeto no ar
  /cell/deliver        entrega o que está na mão e volta à HOME
  /cell/go_home        braço à HOME
  /cell/open_hand, /cell/close_hand   só a mão
  /cell/stop           para o que estiver em curso, no lugar
  /cell/next_phase     no passo a passo, libera a próxima fase
  /cell/step_by_step   (std_srvs/SetBool) liga e desliga o passo a passo

Publica:
  /cell/status  (std_msgs/String JSON) 2 Hz e a cada mudança: state, busy,
    waiting (passo a passo esperando), holding, seen (o objeto que a câmera vê
    na estação), cycles (ciclos terminados), last_cycle (resultado do último,
    com o motivo da falha), stops (paradas; o modo autônomo não segue depois de
    uma), hand e hand_n (último comando da mão, em rad, e quantos já houve: o
    painel os repete na mão real)

Subscreve:
  /detected_objects  (vision_msgs/Detection2DArray) — classe e lugar do objeto
  /gazebo/model_states  — só confere: objeto tombado, se subiu, se caiu na caixa
  /joint_states      (sensor_msgs/JointState)
  /grasp/holding, /grasp/fault  (std_msgs/Bool)     — mão real (grasp_sense)
"""

from __future__ import annotations

import json
import math
import threading
import time

import numpy as np

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from sensor_msgs.msg import JointState
from std_msgs.msg import String, Bool
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration
from vision_msgs.msg import Detection2DArray

try:
    from gazebo_msgs.msg import ModelStates
except ImportError:
    ModelStates = None

from . import grasp_strategy as strategy
from .collision import BIN_BBOX
from .hand_colliders import hand_points
from .kinematics import HAND_LIMITS, HAND_LOWER

# Juntas do braço CR10
_ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

# Juntas primárias da mão
_HAND_PRIMARY = ['Thumb', 'Index', 'Middle', 'Ring', 'Little', 'Rotate']

# Mapa de mimic joints: nome → (junta primária, multiplicador)
# Extraído do URDF linear_covvi_hand_gazebo.urdf
_MIMIC_MAP: dict[str, tuple[str, float]] = {
    '_lisa_j01':            ('Rotate', 1.07338),
    '_thumb_chassis_j01':   ('Rotate', 1.53340),
    '_thumb_proximal_j01':  ('Thumb',  0.72022),
    '_thumb_distal_j01':    ('Thumb',  1.06686),
    '_thumb_link_j01':      ('Thumb',  0.76799),
    '_thumb_follower_j01':  ('Thumb',  0.93733),
    '_index_proximal_j01':  ('Index',  1.51604),
    '_index_distal_j01':    ('Index',  1.33574),
    '_index_knuckle_j01':   ('Index',  1.25182),
    '_index_follower_j01':  ('Index',  0.26423),
    '_index_link_j01':      ('Index',  1.33574),
    '_middle_proximal_j01': ('Middle', 1.51604),
    '_middle_distal_j01':   ('Middle', 1.34986),
    '_middle_knuckle_j01':  ('Middle', 1.25181),
    '_middle_follower_j01': ('Middle', 0.26423),
    '_middle_link_j01':     ('Middle', 1.34986),
    '_ring_proximal_j01':   ('Ring',   1.51604),
    '_ring_distal_j01':     ('Ring',   1.34878),
    '_ring_knuckle_j01':    ('Ring',   1.25182),
    '_ring_follower_j01':   ('Ring',   0.26423),
    '_ring_link_j01':       ('Ring',   1.34878),
    '_little_proximal_j01': ('Little', 1.51604),
    '_little_distal_j01':   ('Little', 1.31664),
    '_little_knuckle_j01':  ('Little', 1.25182),
    '_little_follower_j01': ('Little', 0.26423),
    '_little_link_j01':     ('Little', 1.31664),
}

# Falanges que tocam o objeto, por dígito. Os drivers movem elos virtuais, sem
# colisão: é nelas que o contato aparece.
_PHALANGES = {f: (f'_{f.lower()}_proximal_j01', f'_{f.lower()}_distal_j01')
              for f in ('Thumb', 'Index', 'Middle', 'Ring', 'Little')}

# Pico da junta mais rápida (rad/s)
ARM_SPEED = 1.4       # sem nada na mão
CARRY_SPEED = 1.0     # com o objeto
NEAR_SPEED = 0.5      # descendo, encostando e subindo

HAND_TIME = 0.8       # s, abrir ou cada passo do fechamento
# Atraso da falange em relação ao comando (rad) que conta como contato. Livre
# ela para a menos de 0,001 do alvo; segurando, a 0,2 ou mais no dedo que mais
# aperta. Contato só libera a subida: quem diz se pegou é _still_held.
CONTACT_LAG = 0.01
PICK_ATTEMPTS = 2
MAX_TILT_DEG = 20.0   # objeto além disso está tombado
CAMERA_TIMEOUT = 5.0  # s sem imagem: o que ela viu não vale mais
LOOK_TIME = 1.0       # s de imagens sem objeto: a estação está vazia


class _Stopped(Exception):
    """Ficar onde está: /cell/stop, ou outro programa assumiu o comando."""


def _seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def _duration(t: float) -> Duration:
    return Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))


def _arm_goal(q0: np.ndarray, path: list, speed: float
              ) -> tuple[FollowJointTrajectory.Goal, float]:
    """Trajetória do repouso ao repouso passando por `path`, com pico de
    `speed` rad/s na junta mais rápida (perfil sinusoidal)."""
    Q = np.vstack([q0, *path])
    s = np.concatenate([[0.0], np.cumsum(np.abs(np.diff(Q, axis=0)).max(1))])
    keep = np.concatenate([[True], np.diff(s) > 1e-9])
    Q, s = Q[keep], s[keep]
    total = max(0.3, math.pi / 2 * s[-1] / speed)
    t = np.linspace(0.0, total, max(3, math.ceil(total / 0.05) + 1))
    along = 0.5 * (1.0 - np.cos(math.pi * t / total)) * s[-1]
    P = np.stack([np.interp(along, s, Q[:, j]) for j in range(6)], 1)
    V = np.gradient(P, t, axis=0)
    V[0] = V[-1] = 0.0
    traj = JointTrajectory(joint_names=_ARM_JOINTS)
    traj.points = [JointTrajectoryPoint(positions=p.tolist(), velocities=v.tolist(),
                                        time_from_start=_duration(ti))
                   for p, v, ti in zip(P[1:], V[1:], t[1:])]
    return FollowJointTrajectory.Goal(trajectory=traj), total


def _make_hand_goal(cfg: dict[str, float],
                    duration: float) -> FollowJointTrajectory.Goal:
    """Goal para as juntas da mão (6 primárias + mimics)."""
    names = _HAND_PRIMARY + list(_MIMIC_MAP)
    pos = [float(cfg[j]) for j in _HAND_PRIMARY]
    pos += [float(cfg[primary] * mult) for primary, mult in _MIMIC_MAP.values()]
    return FollowJointTrajectory.Goal(trajectory=JointTrajectory(
        joint_names=names,
        points=[JointTrajectoryPoint(positions=pos,
                                     time_from_start=_duration(duration))]))


class GraspExecutorNode(Node):

    def __init__(self):
        super().__init__('grasp_executor')

        # Mão mais baixa (+) ou mais alta (−) que o padrão na pega; o painel
        # ajusta. Para baixo, só até onde nada encosta (Grip.spare).
        self.declare_parameter('extra_descent_mm', 0.0)

        cb = ReentrantCallbackGroup()

        self._arm_ac = ActionClient(
            self, FollowJointTrajectory,
            '/cr10_group_controller/follow_joint_trajectory',
            callback_group=cb)
        self._hand_ac = ActionClient(
            self, FollowJointTrajectory,
            '/hand_position_controller/follow_joint_trajectory',
            callback_group=cb)

        # Cliente para retirar o objeto da simulação depois da entrega
        self._retreat_cli = self.create_client(
            Trigger, '/conveyor/retreat', callback_group=cb)

        # Estado interno
        self._js: JointState | None = None
        self._seen: tuple | None = None         # (classe, centro) na estação
        self._t_image = self._t_camera = -math.inf      # última: tirada, chegada
        self._target: str | None = None         # objeto da última pega
        self._world_obj: tuple | None = None    # (posição, inclinação em graus)
        self._sense: dict[str, tuple[bool, float]] = {}   # valor e chegada

        self._lock = threading.Lock()
        self._busy = False
        self._status_msg = 'IDLE'
        self._holding: str | None = None
        self._hand_cfg: dict | None = None
        self._hand_n = 0
        self._step = False
        self._waiting = False
        self._next = threading.Event()
        self._stop = threading.Event()
        self._goals: list = []          # goals em execução: alvo de /cell/stop
        self._cycles = 0
        self._stops = 0
        self._last_cycle: dict | None = None

        self._pub_status = self.create_publisher(String, '/cell/status', 10)

        self.create_subscription(
            JointState, '/joint_states', self._cb_joint_state, 1,
            callback_group=cb)
        self.create_subscription(
            Detection2DArray, '/detected_objects', self._cb_detection, 10,
            callback_group=cb)
        if ModelStates is not None:
            self.create_subscription(
                ModelStates, '/gazebo/model_states',
                self._cb_model_states, 1, callback_group=cb)
        # Sinais sentidos da mão real (nó grasp_sense).
        for name in ('holding', 'fault'):
            self.create_subscription(
                Bool, f'/grasp/{name}',
                lambda msg, k=name: self._sense.update(
                    {k: (bool(msg.data), time.monotonic())}),
                10, callback_group=cb)

        self.get_logger().info('GraspExecutor — aguardando action servers...')
        self._arm_ac.wait_for_server(timeout_sec=20.0)
        self._hand_ac.wait_for_server(timeout_sec=20.0)

        def trigger(name, handler):
            self.create_service(Trigger, f'/cell/{name}', handler, callback_group=cb)

        trigger('execute_grasp', lambda _q, r:
                self._cb_pick(r, 'Ciclo iniciado: pegando o', self._run_cycle))
        for name, what, last in (('approach', 'Indo para cima do', 'APPROACH'),
                                 ('hover', 'Descendo, sem fechar, até o', 'ENGAGE'),
                                 ('pick', 'Pegando o', 'LIFTING')):
            trigger(name, lambda _q, r, what=what, last=last:
                    self._cb_pick(r, what, self._pick, last))
        trigger('deliver', self._cb_deliver)
        trigger('go_home', lambda _q, r: self._start(r, 'Indo para HOME.', self._go_home))
        trigger('open_hand', lambda _q, r: self._start(r, 'Abrindo a mão.', self._open_hand))
        trigger('close_hand', lambda _q, r: self._start(r, 'Fechando a mão.', self._close_only))
        trigger('stop', self._cb_stop)
        trigger('next_phase', self._cb_next_phase)
        self.create_service(SetBool, '/cell/step_by_step', self._cb_step,
                            callback_group=cb)

        self.create_timer(0.5, self._publish_status, callback_group=cb)
        self.get_logger().info('GraspExecutor pronto.')

    # ── Estado ───────────────────────────────────────────────────────────
    def _publish_status(self, **extra) -> None:
        seen = self._station()
        self._pub_status.publish(String(data=json.dumps({
            'state': self._status_msg,
            'busy': self._busy,
            'waiting': self._waiting,
            'holding': self._holding,
            'seen': seen and seen[0],
            'cycles': self._cycles,
            'last_cycle': self._last_cycle,
            'stops': self._stops,
            'hand': self._hand_cfg,
            'hand_n': self._hand_n,
            **extra,
        })))

    def _set_state(self, state: str) -> None:
        self._status_msg = state
        self._publish_status()

    def _phase(self, name: str, detail: str = '') -> None:
        """Entra na fase `name`; no passo a passo, espera o operador."""
        if self._step and name != 'APPROACH':
            self._next.clear()
            self._waiting = True
            self._publish_status()
            try:
                while not self._next.wait(0.05):
                    self._check_stop()
            finally:
                self._waiting = False
        self._check_stop()
        self.get_logger().info(f'[{name}] {detail}')
        self._set_state(f'{name}:{detail}' if detail else name)

    # ── Assinaturas ──────────────────────────────────────────────────────
    def _cb_joint_state(self, msg: JointState):
        self._js = msg

    def _cb_model_states(self, msg) -> None:
        """Pose mundial do objeto da esteira direto do Gazebo."""
        pose = next((p for n, p in zip(msg.name, msg.pose)
                     if n.startswith('pick_object')), None)
        if pose is None:
            self._world_obj = None
            return
        p, o = pose.position, pose.orientation
        up = 1.0 - 2.0 * (o.x * o.x + o.y * o.y)        # eixo do objeto · vertical
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up))))
        self._world_obj = (np.array([p.x, p.y, p.z]), tilt)

    def _cb_detection(self, msg: Detection2DArray) -> None:
        """Guarda o objeto que a câmera vê na estação, fora o que a mão leva. Com
        a mão entre os dois, ela o esconde ou corta: vale o que foi visto antes,
        a não ser que apareça outra classe (trocaram o objeto)."""
        best = max((d.results[0] for d in msg.detections), default=None,
                   key=lambda r: r.hypothesis.score)
        seen, before = None, self._seen
        if best is not None and best.hypothesis.class_id in strategy.GRIPS:
            obj, p = best.hypothesis.class_id, best.pose.pose.position
            if p.z > 1e-3 and obj != self._holding:     # z = 0: fora da estação
                seen = obj, np.array([p.x, p.y, p.z])
        if self._hides_station():
            swapped = seen and before and seen[0] != before[0]
            seen = None if swapped else before
        self._seen = seen
        self._t_camera = time.monotonic()
        self._t_image = _seconds(msg.header.stamp)      # por último: _look a espera
        if (seen and seen[0]) != (before and before[0]):
            self._publish_status()

    # ── Serviços ─────────────────────────────────────────────────────────
    def _start(self, response, message: str, fn, *args):
        """Roda `fn` em thread. Um movimento por vez; ao fim, por qualquer
        caminho, o executor volta a aceitar pedidos."""
        with self._lock:
            if self._busy:
                response.success = False
                response.message = f'Executor ocupado ({self._status_msg}).'
                return response
            self._busy = True
            self._stop.clear()

        def run():
            state = 'IDLE'
            try:
                fn(*args)
            except _Stopped as exc:
                state = f'PARADO:{exc}'
                self.get_logger().warn(f'Parado: {exc}')
            except Exception as exc:
                state = f'FALHA:{exc}'
                self.get_logger().error(f'[FALHA] {exc}')
            finally:
                self._busy = False
                self._set_state(state)

        threading.Thread(target=run, daemon=True).start()
        response.success = True
        response.message = message
        return response

    def _hides_station(self) -> bool:
        """A mão está entre a câmera e a estação?"""
        return self._js is not None and strategy.over_belt(self._q())

    def _station(self) -> tuple | None:
        """(classe, centro) do objeto na estação, segundo a câmera."""
        fresh = time.monotonic() - self._t_camera < CAMERA_TIMEOUT
        return self._seen if fresh else None

    def _cb_pick(self, response: Trigger.Response, what: str, fn, *args):
        """Pedido que depende do objeto da estação."""
        if self._holding is not None and not self._busy:
            response.success = False
            response.message = (f'A mão já segura {self._holding}: '
                                'entregue ou abra a mão antes.')
            return response
        return self._start(response, f'{what} objeto que a câmera vê.', fn, *args)

    def _cb_deliver(self, _request, response: Trigger.Response):
        if self._holding is None:
            response.success = False
            response.message = 'Nada na mão para entregar: use o pick antes.'
            return response
        return self._start(response, f'Entregando {self._holding}.', self._deliver)

    def _cb_stop(self, _request, response: Trigger.Response):
        with self._lock:
            self._stop.set()
            self._stops += 1
            goals = list(self._goals)
        for handle in goals:
            handle.cancel_goal_async()
        response.success = True
        response.message = 'Parado.' if self._busy else 'Nada em movimento.'
        return response

    def _cb_step(self, request, response):
        self._step = bool(request.data)
        self._next.set()        # desligar no meio libera quem espera
        response.success = True
        response.message = f'Passo a passo {"ligado" if self._step else "desligado"}.'
        return response

    def _cb_next_phase(self, _request, response: Trigger.Response):
        response.success = self._waiting
        response.message = ('Próxima fase.' if self._waiting else
                            'Nenhuma fase esperando.')
        self._next.set()
        return response

    # ── Movimento ────────────────────────────────────────────────────────
    def _check_stop(self) -> None:
        if self._stop.is_set():
            raise _Stopped('pelo operador')

    def _joints(self, names) -> np.ndarray:
        msg = self._js
        if msg is None:
            raise RuntimeError('sem /joint_states: a simulação está no ar?')
        values = dict(zip(msg.name, msg.position))
        return np.array([values[n] for n in names])

    def _q(self) -> np.ndarray:
        return self._joints(_ARM_JOINTS)

    def _now(self) -> float:
        return _seconds(self._js.header.stamp)

    def _sleep(self, dt: float) -> None:
        """Espera `dt` segundos de SIMULAÇÃO (carimbo de /joint_states)."""
        t0, wall = self._now(), time.monotonic()
        while self._now() - t0 < dt:
            self._check_stop()
            if time.monotonic() - wall > 10.0 + 20.0 * dt:
                raise RuntimeError('/joint_states parou de chegar')
            time.sleep(0.005)

    def _await(self, future, timeout: float, what: str):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        t0 = time.monotonic()
        while not done.wait(0.02):
            self._check_stop()
            if time.monotonic() - t0 > timeout:
                raise RuntimeError(f'{what}: sem resposta em {timeout:.0f} s')
        return future.result()

    def _follow(self, client: ActionClient, goal, seconds: float, what: str) -> None:
        """Executa a trajetória e espera o fim. /cell/stop interrompe, mesmo se
        chegar antes de o controlador aceitar o goal."""
        def register(f):
            handle = f.result()
            with self._lock:
                self._goals.append(handle)
                stopped = self._stop.is_set()
            if stopped:
                handle.cancel_goal_async()

        self._check_stop()
        sent = client.send_goal_async(goal)
        sent.add_done_callback(register)
        handle = self._await(sent, 10.0, what)
        if not handle.accepted:
            raise RuntimeError(f'{what}: o controlador recusou a trajetória')
        try:
            # Prazo de parede folgado: a simulação pode rodar abaixo de 1×.
            res = self._await(handle.get_result_async(), 10.0 + 10.0 * seconds, what)
        finally:
            with self._lock:
                self._goals.remove(handle)
        if res.status != GoalStatus.STATUS_SUCCEEDED:
            self._taken_over(f'{what}: outro programa assumiu o comando')

    def _taken_over(self, why: str) -> None:
        """O robô não fez o que foi pedido aqui: quem o comanda agora é outro.
        Nada abre a mão nem volta à HOME, e a fila autônoma não segue."""
        self._check_stop()
        self._stops += 1
        raise _Stopped(why)

    def _move(self, path: list, speed: float) -> None:
        """Leva o braço pelos pontos de `path` e confere que chegou: comandado
        pelo tópico, o controlador dá por cumprido um goal que não cumpriu."""
        if not path:
            return
        q0 = self._q()
        if np.abs(path[-1] - q0).max() < 1e-3 and len(path) == 1:
            return
        goal, seconds = _arm_goal(q0, path, speed)
        self._follow(self._arm_ac, goal, seconds, 'braço')
        off = math.degrees(np.abs(self._q() - path[-1]).max())
        if off > 1.0:
            self._taken_over(f'braço a {off:.1f}° do destino: outro programa '
                             'assumiu o comando, ou algo o segura')

    def _hand(self, cfg: dict) -> None:
        self._check_stop()
        self._hand_cfg, self._hand_n = cfg, self._hand_n + 1
        self._publish_status()
        self._follow(self._hand_ac, _make_hand_goal(cfg, HAND_TIME), HAND_TIME, 'mão')

    def _shape(self) -> np.ndarray:
        """Pontos da mão como ela está agora, com o objeto que segura."""
        pts = hand_points(dict(zip(_HAND_PRIMARY, self._joints(_HAND_PRIMARY))))
        return pts if self._holding is None else np.vstack(
            [pts, strategy.held_points(self._holding)])

    def _release(self) -> None:
        """Abre a mão no formato da última pega: os dedos se afastam do objeto."""
        self._hand(strategy.GRIPS[self._target].open_hand if self._target
                   else HAND_LOWER)
        self._holding = None

    def _open_hand(self) -> None:
        self._set_state('OPEN_HAND')
        self._hand(HAND_LOWER)
        self._holding = None

    def _close(self, steps) -> bool:
        """Fecha a mão em `steps`. True se algum dedo parou no objeto."""
        self._seen = None                       # daqui em diante ele sai do lugar
        for target in steps:
            self._hand(target)
        if self._world_obj is None:
            return self._real_hand_gripped()
        names = [j for pair in _PHALANGES.values() for j in pair]
        last = self._joints(names)
        for _ in range(15):                     # até a mão parar (≤ 1,5 s)
            self._sleep(0.1)
            now = self._joints(names)
            if np.abs(now - last).max() < 0.005:
                break
            last = now
        touching = []
        for digit, joints in _PHALANGES.items():
            goal = np.array([_MIMIC_MAP[j][1] * target[digit] for j in joints])
            if (goal - self._joints(joints)).max() > CONTACT_LAG:
                touching.append(digit)
        self.get_logger().info(f'[mão] contato em {touching or "nenhum dedo"}')
        return bool(touching)

    def _real_hand_gripped(self) -> bool:
        """Sem objeto no Gazebo quem sente é a mão real, que pode levar mais
        para fechar (até 3 s). Com ela muda não há como saber: a pega segue."""
        for _ in range(30):
            if self._sensed('holding') is not False:
                return True
            self._sleep(0.1)
        return False

    def _close_only(self) -> None:
        """Fecha com a pega do objeto que está sob a mão; longe dele, o punho."""
        self._set_state('CLOSE_HAND')
        obj = self._target if self._hides_station() else None
        if self._close(strategy.GRIPS[obj].close if obj else (HAND_LIMITS,)) and obj:
            self._holding = obj

    # ── Objeto ───────────────────────────────────────────────────────────
    def _look(self) -> tuple[str, np.ndarray]:
        """(classe, centro) do objeto na estação, numa imagem tirada de agora em
        diante. Com a mão na frente dela vale o que a câmera viu antes; se nem
        isso há, o braço sai para ela olhar."""
        if strategy.over_belt(self._q()):
            if (seen := self._station()) is not None:
                return seen
            self._go_home()
        self._set_state('LOOKING')
        asked, t0 = self._now(), time.monotonic()
        while self._t_image <= asked or (seen := self._seen) is None:
            self._check_stop()
            if self._t_image > asked + LOOK_TIME:
                raise RuntimeError('a câmera não vê objeto na estação')
            if time.monotonic() - t0 > CAMERA_TIMEOUT:
                raise RuntimeError('a câmera não mandou imagem: o detector está no ar?')
            time.sleep(0.005)
        return seen

    def _sensed(self, name: str) -> bool | None:
        """Último /grasp/<name> da mão real; None se ela está muda há 1 s."""
        value, t = self._sense.get(name, (None, 0.0))
        return value if time.monotonic() - t < 1.0 else None

    def _still_held(self, z0: float) -> bool:
        """O objeto subiu com a mão? Pela altura no Gazebo; sem ele, pelo
        sensor da mão real; sem os dois, vale o contato medido ao fechar."""
        if self._world_obj is not None:
            return self._world_obj[0][2] - z0 > 0.6 * strategy.LIFT
        return self._sensed('holding') is not False

    def _in_bin(self, obj: str) -> bool | None:
        """Espera o objeto cair e diz se ficou na caixa. None = sem Gazebo."""
        cx, cy, cz, sx, sy, sz = BIN_BBOX[strategy.OBJ_BIN[obj]]
        for _ in range(40):                     # até 2 s
            self._sleep(0.05)
            if self._world_obj is None:
                return None
            x, y, z = self._world_obj[0]
            if (abs(x - cx) < sx / 2 and abs(y - cy) < sy / 2
                    and z < cz + sz / 2):
                return True
        return False

    # ── Sequências ───────────────────────────────────────────────────────
    def _travel(self, q_to: np.ndarray, speed: float) -> None:
        """Vai a `q_to` por um caminho livre. Com a mão na altura da esteira,
        sobe antes (aberta, se não segura nada): girar ali varreria o que está
        na estação."""
        q = self._q()
        low = strategy.hand_bottom(q, self._shape())
        safe = strategy.BELT_TOP_Z + strategy.LIFT
        if low < safe - 0.01 and strategy.over_belt(q):
            if self._holding is None:
                self._release()
            self._move(strategy.rise(q, safe - low), NEAR_SPEED)
        self._move(strategy.route(self._q(), q_to, self._shape()), speed)

    def _pick(self, last: str = 'LIFTING') -> None:
        """Pega o objeto que a câmera vê, com a pega dele, parando depois da
        fase `last`."""
        why = ''
        for attempt in range(1, PICK_ATTEMPTS + 1):
            obj, pos = self._look()
            if self._world_obj is not None and self._world_obj[1] > MAX_TILT_DEG:
                raise RuntimeError(f'{obj} está tombado ({self._world_obj[1]:.0f}°): '
                                   'coloque-o de novo na esteira')
            extra = float(self.get_parameter('extra_descent_mm').value) / 1000.0
            plan = strategy.plan_pick(obj, pos, extra)
            grip, self._target = strategy.GRIPS[obj], obj
            self.get_logger().info(
                f'[PEGA {attempt}/{PICK_ATTEMPTS}] a câmera vê {obj} em '
                f'({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})')

            self._phase('APPROACH', f'{obj} com {grip.name}')
            self._hand(grip.open_hand)
            self._travel(plan.above, ARM_SPEED)
            if last == 'APPROACH':
                return
            self._phase('DESCEND', obj)
            self._move(plan.descend, NEAR_SPEED)
            if plan.engage:
                self._phase('ENGAGE', obj)
                self._move(plan.engage, NEAR_SPEED)
            if last == 'ENGAGE':
                return

            if self._sensed('fault'):
                raise RuntimeError('a mão COVVI acusa falha em um dedo '
                                   '(grasp_sense): verifique antes de fechar')
            self._phase('GRASPING', obj)
            touching = self._close(grip.close)
            if touching:
                self._holding = obj     # já aqui: um Stop na subida não o perde
                self._phase('LIFTING', obj)
                self._move(plan.lift, NEAR_SPEED)
                if self._still_held(pos[2]):
                    return
                why = 'escapou ao subir'
            else:
                why = 'nenhum dedo encostou'
            self.get_logger().warn(f'[PEGA {attempt}/{PICK_ATTEMPTS}] {obj}: {why}')
            # Solta e sai pelo mesmo caminho da entrada, sem varrer o objeto.
            self._release()
            if not touching:
                self._move(plan.engage[-2::-1] + [plan.descend[-1]], NEAR_SPEED)
                self._move(plan.descend[-2::-1] + [plan.above], NEAR_SPEED)
        raise RuntimeError(f'{obj} não ficou na mão em {PICK_ATTEMPTS} tentativas: {why}')

    def _deliver(self) -> None:
        """Leva o objeto da mão à caixa dele, solta e volta à HOME."""
        obj = self._holding
        self._phase('TRANSIT', f'{obj}→{strategy.OBJ_BIN[obj]}')
        self._travel(strategy.place_pose(obj), CARRY_SPEED)
        self._phase('PLACING', obj)
        lost = self._sensed('holding') is False         # só a mão real diz
        self._release()
        landed = self._in_bin(obj)
        self._call_retreat()
        self._phase('HOMING')
        self._travel(strategy.HOME_Q, ARM_SPEED)
        if lost:
            raise RuntimeError(f'{obj} escapou no caminho')
        if landed is False:
            raise RuntimeError(f'{obj} não caiu dentro da caixa')

    def _go_home(self) -> None:
        self._set_state('HOMING')
        self._travel(strategy.HOME_Q, ARM_SPEED if self._holding is None else CARRY_SPEED)

    def _run_cycle(self) -> None:
        """Ciclo completo. O resultado vai em last_cycle e em um CYCLE_DONE."""
        self._target = None
        success, reason = False, ''
        try:
            self._pick()
            self._deliver()
            success = True
        except _Stopped as exc:
            reason = f'parado: {exc}'
            raise
        except Exception as exc:
            reason = str(exc)
            self.get_logger().error(f'[FALHA] {exc}')
            self._set_state(f'FALHA:{exc}')
            if self._target is not None:        # sem ter ido buscar, nada a desfazer
                self._release()
                self._go_home()
            raise
        finally:
            obj = self._target
            self._cycles += 1
            self._last_cycle = {
                'object': obj, 'success': success,
                'grip': obj and strategy.GRIPS[obj].name,
                'box': strategy.OBJ_BIN[obj] if success else 'none',
                'reason': reason}
            self._publish_status(**{**self._last_cycle, 'state': 'CYCLE_DONE'})
            if success:
                self.get_logger().info(
                    f'[SUCESSO] {obj} → {strategy.OBJ_BIN[obj]}')

    def _call_retreat(self):
        """Pede à esteira para tirar da simulação o objeto entregue. Se ela não
        responder, a entrega continua valendo."""
        if not self._retreat_cli.service_is_ready():
            self.get_logger().warn('/conveyor/retreat indisponível — objeto não removido.')
            return
        try:
            res = self._await(self._retreat_cli.call_async(Trigger.Request()),
                              10.0, '/conveyor/retreat')
        except RuntimeError as exc:
            self.get_logger().warn(str(exc))
            return
        if not res.success:
            self.get_logger().warn(f'/conveyor/retreat: {res.message}')


def main(args=None):
    rclpy.init(args=args)
    node = GraspExecutorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():      # senão, só o Ctrl+C derrubando o ROS no meio
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
