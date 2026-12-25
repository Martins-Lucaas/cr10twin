"""
sim_force_bridge.py — fecha a malha de força NA SIMULAÇÃO.

O `ft_receiver` real lê a FA7155 pela RS485; em Gazebo não há porta serial,
então sem este nó `/load_cell/force_net` fica mudo e o explorer recusa todo
ensaio por "leitura velha".

Este nó converte o wrench do plugin `libgazebo_ros_ft_sensor.so` (montado na
junta `load_cell_attach` do touch_tool_tcp.urdf) na mesma grandeza escalar
que o receiver real publica:

    /sim/load_cell/wrench  (geometry_msgs/WrenchStamped)
        └─ force.z  →  sign · force.z − offset  →  /load_cell/force_net (Float32)
                                                →  /load_cell/sample_net
                                                   (é o que o logger grava)

Parâmetros (todos com default sensato):
    sign        -1.0   converte o eixo do plugin p/ "compressão positiva".
                       O sinal certo depende da convenção de frame do plugin
                       na SUA build — se o ensaio empurrar e a força der
                       negativa, troque para +1.0.
    offset       0.0   N a subtrair (tara). O peso da pilha abaixo da célula
                       ≈ 5,5 N com a ferramenta na vertical; deixe 0.0 e use
                       a compensação de gravidade do explorer, ou meça e fixe.
    filter_hz    0.0   1 polo passa-baixa (Hz) p/ imitar a banda da célula.
                       0 = sem filtro (o plugin já traz ruído gaussiano).
    rate_hz     80.0   taxa de republicação.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float32, String
from geometry_msgs.msg import WrenchStamped
from touch_pack_msgs.msg import LoadCellSample

from .lc_filter import QOS_SENSOR   # BEST_EFFORT/KEEP_LAST(1), mesmo do receiver real

# Idade máxima do wrench antes de considerar o plugin mudo. Igual ao
# _FORCE_STALE_S do tactile_explorer: a ponte precisa emudecer ANTES de o
# consumidor decidir que a leitura está velha, não depois.
_WRENCH_STALE_S = 0.5


class SimForceBridge(Node):
    def __init__(self) -> None:
        super().__init__('sim_force_bridge')
        self._sign = float(self.declare_parameter('sign', -1.0).value)
        self._offset = float(self.declare_parameter('offset', 0.0).value)
        self._filter_hz = float(self.declare_parameter('filter_hz', 0.0).value)
        rate_hz = float(self.declare_parameter('rate_hz', 80.0).value)

        self._raw: float | None = None
        self._raw_ts = None
        self._filt: float | None = None
        self._t_prev = self.get_clock().now()

        self._pub = self.create_publisher(
            Float32, '/load_cell/force_net', QOS_SENSOR)
        self._seq = 0
        self._sample_pub = self.create_publisher(
            LoadCellSample, '/load_cell/sample_net', QOS_SENSOR)
        self.create_subscription(
            WrenchStamped, '/sim/load_cell/wrench', self._on_wrench, QOS_SENSOR)
        # Mesmo contrato do ft_receiver: o explorer para o run sem resposta.
        self._tare_result_pub = self.create_publisher(
            String, '/load_cell/tare_result', 10)
        self.create_subscription(Empty, '/load_cell/tare', self._on_tare, 10)
        self.create_timer(1.0 / max(1.0, rate_hz), self._tick)

        self.get_logger().info(
            f'sim_force_bridge: /sim/load_cell/wrench.z → /load_cell/force_net '
            f'(sign={self._sign:+.0f}, offset={self._offset:.2f} N, '
            f'filter={"off" if self._filter_hz <= 0 else f"{self._filter_hz:.0f} Hz"})')

    def _on_wrench(self, msg: WrenchStamped) -> None:
        self._raw = self._sign * float(msg.wrench.force.z) - self._offset
        self._raw_ts = self.get_clock().now()

    def _on_tare(self, _msg: Empty) -> None:
        if self._raw is None:
            self._tare_result_pub.publish(String(data='err;no_data;0'))
            return
        self._offset += self._raw
        self._tare_result_pub.publish(String(data=f'ok;{self._offset!r};0.0'))

    def _tick(self) -> None:
        if self._raw is None or self._raw_ts is None:
            return
        now = self.get_clock().now()
        # Plugin mudo ⇒ PARAR de publicar. Republicar o último valor a 80 Hz
        # mantinha /load_cell/force_net eternamente "fresco" e a guarda de
        # leitura velha do explorer (_force_stale_abort) nunca disparava em
        # simulação — exatamente o caso que este nó existe para cobrir.
        if (now - self._raw_ts).nanoseconds * 1e-9 > _WRENCH_STALE_S:
            self._raw = None
            self._filt = None
            self.get_logger().warn(
                f'/sim/load_cell/wrench sem dados há > {_WRENCH_STALE_S:.1f} s '
                '— parando de publicar /load_cell/force_net.',
                throttle_duration_sec=5.0)
            return
        if self._filter_hz > 0.0:
            dt = max(1e-4, (now - self._t_prev).nanoseconds * 1e-9)
            a = 1.0 - math.exp(-2.0 * math.pi * self._filter_hz * dt)
            self._filt = (self._raw if self._filt is None
                          else self._filt + a * (self._raw - self._filt))
            out = self._filt
        else:
            out = self._raw
        self._t_prev = now
        self._pub.publish(Float32(data=float(out)))
        self._seq += 1
        self._sample_pub.publish(LoadCellSample(
            seq=self._seq & 0xFFFFFFFF,
            t_us=(now.nanoseconds // 1000) & 0xFFFFFFFF,
            voltage_raw=self._raw + self._offset,       # antes do filtro
            voltage=out + self._offset,
            force_net_n=float(out), calibrated=True))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimForceBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
