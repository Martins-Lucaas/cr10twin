"""Soltar o E-STOP depois de um run interrompido devolve o braço ao operador.

O explorer fica em FROZEN até o próximo Start. A GUI tratava FROZEN como fim
de run no Start, mas como run em andamento em tudo o que move o braço: o
⌂ Home não fazia nada, e o Start anunciava "Homing the real arm before
palpation…" para desistir 60 s depois.

Enquanto a chave está travada nada muda: FROZEN continua bloqueando.
"""
import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')

from test_salto_para_zeros import (                          # noqa: E402
    HOME, ZEROS, _LacoGUI, _Robo,
)
from touch_pack.kinematics import dobot_to_urdf              # noqa: E402
from touch_pack.palpation_gui import ARM_JOINTS              # noqa: E402

CONTATO = HOME + np.radians([0.0, 6.0, 5.0, -11.0, 0.0, 0.0])


class _Var:
    def __init__(self, v):
        self.v = v

    def get(self):
        return self.v

    def set(self, v):
        self.v = v


class _Run(_LacoGUI):
    """Run parado no contato, com o laço do espelho rodando.

    O simulador e o braço chegam na hora ao alvo de cada comando aceito.
    """

    def __init__(self):
        self.robo = robo = _Robo(CONTATO)
        super().__init__(robo)
        self.real, self.movj = CONTATO.copy(), []
        robo.enable = lambda: None
        robo.read_joints_urdf_latest = lambda: self.real.copy()
        self._movj_do_driver = robo.mov_j_joint_deg
        robo.mov_j_joint_deg = self._movj
        self._anota_servoj = robo.servo_j
        robo.servo_j = self._servoj
        self.g.__dict__.update(
            arm_sliders={j: _Var(math.degrees(q))
                         for j, q in zip(ARM_JOINTS, HOME)},
            _arm_pub=SimpleNamespace(publish=self._trajetoria),
            _cam_arm_gate=None, _mirror_following=False,
            _manip_active=False, _imu_tracking=False,
            _rec_fh=None, _home_known_reported=False)
        self.simulador = []
        self.estado('DESCENDING', CONTATO)

    def _movj(self, q_deg):
        self._movj_do_driver(q_deg)        # recusa com a chave travada
        self.real = dobot_to_urdf(np.radians(q_deg))
        self.movj.append(self.real)

    def _servoj(self, q_rad):
        self.robo._send_motion('ServoJ')   # idem
        self._anota_servoj(q_rad)

    def _trajetoria(self, msg):
        self.simulador.append(np.array(msg.points[-1].positions))
        self.g._latest_joint_rad = list(self.simulador[-1])
        self.g._cb_arm_trajectory(msg)

    def status(self, fase='FROZEN'):
        """O explorer publica a fase a 10 Hz, também depois do fim do run."""
        self.g._cb_status(SimpleNamespace(
            phase=fase, cycle=0, cycles_total=1, paused=False))

    def aperta_estop(self):
        self.g._estop()
        assert self.g._estop_latched
        self.status()

    def solta_estop(self):
        self.g._estop()
        assert not self.g._estop_latched

    def sliders(self):
        return np.radians([self.g.arm_sliders[j].get() for j in ARM_JOINTS])

    def __exit__(self, *exc):
        super().__exit__(*exc)
        self.g._cancel_pending_start()
        self.robo.close()


@pytest.fixture
def run():
    with _Run() as r:
        yield r


def test_travado_nada_se_move(run):
    run.aperta_estop()
    run.g._apply_arm_home()
    time.sleep(0.2)
    assert not run.simulador and not run.movj and not run.robo.servoj


def test_soltar_a_chave_nao_move_o_braco(run):
    """O simulador para um pouco à frente do braço. Com a chave travada o
    laço insistia no ServoJ, limpando o alarme do controlador a cada recusa,
    e a tentativa em curso passava ao soltar: o braço saltava até o
    simulador, por até SERVOJ_MAX_GAP_RAD."""
    run.aperta_estop()
    run.g._latest_joint_rad = list(CONTATO + np.radians(0.3))
    time.sleep(0.3)
    assert 'ClearError()' not in run.robo._dash.cmds
    run.solta_estop()
    run.status()
    time.sleep(0.2)
    assert run.robo.servoj == [] and not run.movj


def test_home_leva_o_braco_depois_de_soltar(run):
    run.aperta_estop()
    run.solta_estop()
    run.status()
    run.g._apply_arm_home()
    time.sleep(0.2)
    assert len(run.movj) == 1 and np.allclose(run.real, HOME, atol=1e-6)
    # O simulador já está na home e o braço vai por MovJ: um ServoJ junto
    # disputaria o mesmo movimento, sem o SpeedFactor.
    assert run.robo.servoj == []


def test_clique_feito_enquanto_a_chave_soltava_ja_vale(run):
    """Soltar congela a tela por ~1 s; o clique dado nesse meio-tempo roda
    antes de o próximo status chegar."""
    run.aperta_estop()
    run.solta_estop()
    run.g._apply_arm_home()
    time.sleep(0.2)
    assert len(run.movj) == 1


def test_start_volta_a_home_e_comeca(run):
    run.aperta_estop()
    run.solta_estop()
    run.status()
    run.g._do_palpation_start({'mode': 'TOUCH'})
    assert run.g._start_published_t == 0.0, 'começou com o braço no contato'
    publicado = []
    run.g._do_palpation_start = lambda _p, prehomed: publicado.append(prehomed)
    limite = time.monotonic() + 3.0
    while not publicado and time.monotonic() < limite:
        time.sleep(0.05)
    assert np.allclose(run.real, HOME, atol=1e-6)
    assert publicado == [True], 'preso em "Homing the real arm…"'


def test_sliders_partem_de_onde_o_braco_parou(run):
    """Eles ficavam na pose de antes do run: o primeiro clique de jog levaria
    o braço inteiro até ela, em vez de 1 mm."""
    run.aperta_estop()
    run.robo.poll_feedback()               # o heartbeat lê a 5 Hz
    run.robo.mede(ZEROS)                   # transição do firmware
    run.solta_estop()
    run.status()
    time.sleep(0.2)
    assert not run.movj and not run.simulador, 'soltar a chave moveu o braço'
    assert np.allclose(run.sliders(), CONTATO, atol=1e-6)

    j1 = run.g.arm_sliders['joint1']
    j1.set(j1.get() + 1.0)
    run.g._publish_arm_from_sliders()
    time.sleep(0.2)
    assert np.allclose(np.degrees(run.real - CONTATO), [1, 0, 0, 0, 0, 0],
                       atol=1e-3)


def test_novo_estop_volta_a_bloquear(run):
    run.aperta_estop()
    run.solta_estop()
    run.status()
    run.aperta_estop()
    run.g._apply_arm_home()
    time.sleep(0.2)
    assert not run.simulador and not run.movj
