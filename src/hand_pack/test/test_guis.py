"""As duas telas do pacote, de verdade, numa tela virtual: o que cada gesto do
operador publica no braço, na mão simulada e na mão real."""

import gc
import math
import os
import signal
import subprocess
import sys
import threading
import time

import pytest

pytest.importorskip('rclpy')
tk = pytest.importorskip('tkinter')

import rclpy                                            # noqa: E402
from rclpy.executors import SingleThreadedExecutor     # noqa: E402
from rclpy.node import Node                             # noqa: E402
from sensor_msgs.msg import JointState                  # noqa: E402

try:
    tk.Tk().destroy()
except tk.TclError:
    pytest.skip('sem tela', allow_module_level=True)

from hand_pack import combined_gui as cg                # noqa: E402
from hand_pack import hand_gui as hg                    # noqa: E402

DEDOS = cg.HAND_JOINTS


@pytest.fixture(autouse=True)
def ros():
    # A janela do teste anterior morre aqui: coletada por uma thread do ROS, o
    # Tcl aborta o processo.
    gc.collect()
    rclpy.init()
    yield
    rclpy.try_shutdown()


class Gravador:
    """No lugar de um publisher: guarda as 6 primeiras posições e a duração."""

    def __init__(self):
        self.msgs = []

    def publish(self, m):
        p = m.points[0]
        t = p.time_from_start
        self.msgs.append((list(p.positions)[:6], t.sec + t.nanosec / 1e9))


def roda(gui, s):
    fim = time.monotonic() + s
    while time.monotonic() < fim:
        gui.root.update()
        time.sleep(0.005)


def juntas(braco_deg=None, mao_pct=None):
    m = JointState()
    if braco_deg is not None:
        m.name += cg.ARM_JOINTS
        m.position.extend(math.radians(v) for v in braco_deg)
    for j, p in (mao_pct or {}).items():
        m.name.append(j)
        m.position.append(cg._slider_to_rad(j, p))
    return m


@pytest.fixture
def tela():
    g = cg.CombinedControlGUI()
    g.arm_pub, g.hand_pub = Gravador(), Gravador()
    yield g
    g.root.destroy()


BRACO = [10.0, -30.0, 80.0, -40.0, -85.0, 5.0]
MAO = dict(zip(DEDOS, (20, 40, 40, 30, 30, 50)))


def test_abrir_a_tela_nao_move_nada(tela):
    roda(tela, 0.6)
    tela._on_joint_state(juntas(BRACO, MAO))
    roda(tela, 0.6)
    assert tela.arm_pub.msgs == [] and tela.hand_pub.msgs == []


def test_sem_simulador_o_braco_nao_recebe_comando(tela):
    roda(tela, 0.4)
    tela.arm_sliders['joint1'].set(20)
    roda(tela, 0.3)
    tela._arm_apply_preset(next(iter(cg.ARM_PRESETS.values())))
    roda(tela, 0.3)
    assert tela.arm_pub.msgs == []


def test_uma_junta_mexida_nao_arrasta_as_outras(tela):
    tela._on_joint_state(juntas(BRACO, MAO))
    roda(tela, 0.5)
    assert [tela.arm_sliders[j].get() for j in cg.ARM_JOINTS] == BRACO
    tela.arm_sliders['joint1'].set(12)
    tela.hand_sliders['Index'].set(45)
    roda(tela, 0.2)
    (q, _), = tela.arm_pub.msgs
    assert [math.degrees(v) for v in q] == pytest.approx([12.0] + BRACO[1:], abs=0.01)
    (h, _), = tela.hand_pub.msgs
    assert h == pytest.approx([cg._slider_to_rad(j, {**MAO, 'Index': 45}[j]) for j in DEDOS])


def test_os_sliders_seguem_o_que_outro_programa_moveu(tela):
    tela._on_joint_state(juntas(BRACO, MAO))
    roda(tela, 0.5)
    outro = [v + 7 for v in BRACO]
    tela._on_joint_state(juntas(outro, {**MAO, 'Ring': 90}))
    roda(tela, 0.5)
    assert [tela.arm_sliders[j].get() for j in cg.ARM_JOINTS] == outro
    assert tela.hand_sliders['Ring'].get() == 90
    assert tela.arm_pub.msgs == [] and tela.hand_pub.msgs == []


def test_o_dedo_parado_no_objeto_continua_apertando(tela):
    tela.time_sl.set(0.1)
    tela._on_joint_state(juntas(BRACO, MAO))
    roda(tela, 0.5)
    tela.hand_sliders['Index'].set(100)          # o objeto para o dedo em 60
    roda(tela, 0.2)
    tela._on_joint_state(juntas(BRACO, {**MAO, 'Index': 60}))
    roda(tela, 1.5)
    tela.hand_sliders['Thumb'].set(25)
    roda(tela, 0.2)
    assert tela.hand_pub.msgs[-1][0][DEDOS.index('Index')] == pytest.approx(1.0)


def test_preensao_so_pela_rampa_de_contato(tela):
    tela._on_joint_state(juntas(BRACO, dict.fromkeys(DEDOS, 0)))
    roda(tela, 0.5)
    label = 'Palm Grip (frasco)'
    tela._hand_apply_grip(cg.HAND_GRIPS[label], label)
    fim = time.monotonic() + 8
    while not tela.hand_pub.msgs and time.monotonic() < fim:
        roda(tela, 0.1)
    aberta = [cg.MIN_RAD[j] for j in DEDOS]
    q, _ = tela.hand_pub.msgs[0]
    passo = cg.CombinedControlGUI._GRASP_STEP_RAD
    assert max(abs(a - b) for a, b in zip(q, aberta)) <= passo + 1e-9
    while tela._grasp_busy and time.monotonic() < fim:
        roda(tela, 0.1)
    assert all(d < 0.2 for _, d in tela.hand_pub.msgs)      # nenhum fechamento de uma vez


@pytest.mark.parametrize('sinal', [signal.SIGINT, signal.SIGTERM])
@pytest.mark.parametrize('modulo', ['combined_gui', 'hand_gui'])
def test_ctrl_c_fecha_a_janela(modulo, sinal):
    p = subprocess.Popen(
        [sys.executable, '-c',
         f'from hand_pack import {modulo} as m; print("pronto", flush=True); m.main()'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=dict(os.environ))
    try:
        assert p.stdout.readline().strip() == 'pronto'
        time.sleep(1.5)
        p.send_signal(sinal)
        _, err = p.communicate(timeout=5)
        assert p.returncode == 0, err
        assert 'Traceback' not in err
    finally:
        if p.poll() is None:
            p.kill()
            p.wait()


# ── mão real ─────────────────────────────────────────────────────────────

pytest_eci = pytest.mark.skipif(not hg.COVVI_AVAILABLE, reason='sem covvi_interfaces')
NS = '/test/server_1'


class MaoFalsa(Node):
    """O que o covvi_hand_driver oferece à tela: dois serviços e a posição."""

    def __init__(self, posicao):
        super().__init__('mao_falsa')
        self.recebidos, self.config = [], None
        self.create_service(hg.SetDigitPosn, f'{NS}/SetDigitPosn', self._mover)
        self.create_service(hg.SetRealtimeCfg, f'{NS}/SetRealtimeCfg', self._configura)
        pub = self.create_publisher(hg.DigitPosnAllMsg, f'{NS}/DigitPosnAllMsg', 10)

        def publica():
            if posicao is not None and self.config and self.config.digit_posn:
                pub.publish(hg.DigitPosnAllMsg(
                    **{f'{j.lower()}_pos': v for j, v in posicao.items()}))
        self.create_timer(0.05, publica)

    def _mover(self, req, resp):
        self.recebidos.append({j: getattr(req, j.lower()) for j in DEDOS})
        return resp

    def _configura(self, req, resp):
        self.config = req
        return resp


@pytest.fixture
def com_mao():
    ex = SingleThreadedExecutor()
    g = hg.HandControlGUI()
    g.sim_pub = Gravador()
    ex.add_node(g)
    gira = threading.Thread(target=ex.spin, daemon=True)
    gira.start()
    nos = [g]

    def monta(posicao):
        nos.append(MaoFalsa(posicao))
        ex.add_node(nos[-1])
        return nos[-1]
    yield g, monta
    ex.shutdown()
    gira.join()
    g.root.destroy()
    for n in nos:
        n.destroy_node()


def espera(g, cond, s=8.0):
    fim = time.monotonic() + s
    while not cond() and time.monotonic() < fim:
        roda(g, 0.05)
    assert cond()


POSICAO = dict(Thumb=60, Index=120, Middle=130, Ring=140, Little=150, Rotate=100)


@pytest_eci
def test_a_mao_real_so_recebe_o_dedo_que_o_operador_mexeu(com_mao):
    g, monta = com_mao
    mao = monta(POSICAO)
    g._connect()
    espera(g, lambda: g.status_lbl['text'].startswith('Conectada'))
    roda(g, 0.5)
    assert mao.recebidos == []
    g.sliders['Index'].set(100)
    espera(g, lambda: mao.recebidos)
    m = mao.recebidos[-1]
    assert m['Index'] == 198                             # fechado do SetDigitPosn
    for j in set(DEDOS) - {'Index'}:
        assert abs(m[j] - POSICAO[j]) <= 1, (j, m[j])


@pytest_eci
def test_sem_posicao_medida_a_mao_real_nao_recebe_comando(com_mao):
    g, monta = com_mao
    mao = monta(None)
    g._on_joint_state(juntas(None, MAO))
    g._connect()
    g._on_joint_state(juntas(None, MAO))                 # o simulador não vale como medida
    roda(g, 1.0)
    g.sliders['Index'].set(77)
    roda(g, 0.5)
    assert mao.recebidos == []
    espera(g, lambda: g.real_client is None)
    assert 'posição' in g.status_lbl['text']


@pytest_eci
def test_driver_ausente_desfaz_a_conexao(com_mao):
    g, _ = com_mao
    g._connect()
    espera(g, lambda: g.real_client is None)
    assert g.status_lbl['text'] == 'Serviço não encontrado'
    assert g.conn_btn['text'] == 'Conectar Mão Real'
