"""O braço real não salta para a pose do simulador, nem para [0,0,0,0,0,0].

Regressão da auditoria de 24/12/2026. Às vezes, logo depois do Start, o braço
real dava um solavanco grande e rápido na direção de zeros. Durante a palpação
o espelho repassa por ServoJ a pose do SIMULADOR, e o ServoJ ignora o
SpeedFactor: qualquer coisa que leve o /joint_states para longe do braço (um
segundo publicador, o controller ainda em zeros, um Start com o robô ainda
conectando) virava um degrau na velocidade máxima da junta.

Quatro defesas, uma seção para cada:
  1. o alvo do ServoJ é comparado com a pose MEDIDA; longe dela, não sai;
  2. leitura zerada do firmware não é pose;
  3. o Start espera a conexão com o CR10 terminar;
  4. o Stop para o braço de verdade, e Stop/E-STOP cancelam a ida à home.
"""
import logging
import math
import socket
import struct
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')

import touch_pack.mirror_node as mirror_node                 # noqa: E402
import touch_pack.palpation_gui as gui                       # noqa: E402
import touch_pack.real_driver as real_driver                 # noqa: E402
import touch_pack.real_pose_sync as real_pose_sync           # noqa: E402
from touch_pack.kinematics import dobot_to_urdf, urdf_to_dobot   # noqa: E402
from touch_pack.real_driver import (                         # noqa: E402
    FEEDBACK_PACKET_SIZE, FEEDBACK_Q_ACTUAL_OFFSET,
    CR10RealDriver, CR10RealDriverError,
)

HOME = np.radians([90.0, 20.0, -145.53, 35.53, -90.0, 0.0])      # URDF
ZEROS = np.zeros(6)


def _pacote(q_urdf) -> bytes:
    b = bytearray(FEEDBACK_PACKET_SIZE)
    struct.pack_into('<H', b, 0, FEEDBACK_PACKET_SIZE)
    struct.pack_into('<6d', b, FEEDBACK_Q_ACTUAL_OFFSET,
                     *np.degrees(urdf_to_dobot(np.asarray(q_urdf))))
    return bytes(b)


class _Dash:
    """Dashboard falso: responde OK a tudo e guarda os comandos."""

    def __init__(self):
        self.cmds, self._resp = [], []

    def sendall(self, dados):
        self.cmds.append(dados.decode().strip())
        self._resp.append(f'0,{{}},{self.cmds[-1]};'.encode())

    def recv(self, _n):
        if not self._resp:
            raise socket.timeout()
        return self._resp.pop(0)

    def settimeout(self, _t):
        pass

    def close(self):
        pass


class _Robo(CR10RealDriver):
    """O driver REAL sobre sockets falsos; o ServoJ só é anotado."""

    def __init__(self, q_urdf=None):
        super().__init__(ip='127.0.0.1')
        self._dash = _Dash()
        self.robo, self._feed = socket.socketpair()
        self._feed.settimeout(self.cfg.recv_timeout_s)
        self.servoj = []
        if q_urdf is not None:
            self.mede(q_urdf)

    def mede(self, *poses):
        self.robo.sendall(b''.join(_pacote(q) for q in poses))

    def servo_j(self, q_rad):
        self.servoj.append(dobot_to_urdf(np.asarray(q_rad)))

    def connect(self):
        pass

    def close(self):
        self.robo.close()
        self._feed.close()


@pytest.fixture
def robo():
    r = _Robo()
    yield r
    r.close()


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def _gui(robo=None, **campos):
    """PalpationGUI sem ROS nem Tk: os métodos são os reais."""
    g = object.__new__(gui.PalpationGUI)
    g._logger = logging.getLogger('teste')
    g.status = []
    g._set_status = lambda texto, *_cor: g.status.append(texto)
    g.root = SimpleNamespace(after=lambda _ms, fn, *a: fn(*a))
    g._lock, g._real_lock = threading.Lock(), threading.Lock()
    g._mirror_timer_lock, g._mirror_timer = threading.Lock(), None
    g._real_driver, g._robot_connected = robo, robo is not None
    g._robot_connecting = g._robot_reconnecting = False
    g._robot_mode, g._latest_phase = 'MIRROR', 'IDLE'
    g._latest_joint_rad = list(HOME)
    g._mirror_last_target, g._last_robot_cmd_t = None, 0.0
    g._drag_enabled, g._exec_movement_id = False, None
    g._manip_active, g._cam_mirror_var = False, None
    g._eci_posn_after = None
    g._exec_stop, g._exec_thread = threading.Event(), None
    g._mirror_follow_until = 0.0
    g._starting_palpation = g._prehoming = g._estop_latched = False
    g._start_published_t = 0.0
    g._arm_home_deg = {j: math.degrees(v)
                       for j, v in zip(gui.ARM_JOINTS, HOME)}
    g.speed_factor_var = SimpleNamespace(get=lambda: 10)
    g._eci_enabled = g._suppressing = False
    g.arm_sliders = {j: SimpleNamespace(set=lambda _v: None)
                     for j in gui.ARM_JOINTS}
    g._stop_pub, g._freeze_pub, g._arm_pub = _Pub(), _Pub(), _Pub()
    g.__dict__.update(campos)
    return g


# ── 1. O alvo do ServoJ tem de estar perto da pose MEDIDA ─────────────

class _LacoGUI:
    """O laço da palpation_gui rodando em outra thread, a 200 Hz."""

    def __init__(self, robo):
        self.g = _gui(robo, _servoj_period_s=0.005,
                      _stop_event=threading.Event())
        self.stops = self.g._stop_pub.msgs
        self._fim = self.g._stop_event
        self._laco = self.g._mirror_poll_loop

    def estado(self, fase, q):
        self.g._latest_joint_rad = list(q)
        self.g._latest_phase = fase

    def __enter__(self):
        self._t = threading.Thread(target=self._laco, daemon=True)
        self._t.start()
        return self

    def __exit__(self, *_):
        self._fim.set()
        self._t.join(2.0)


class _LacoNo(_LacoGUI):
    """O mesmo laço, no mirror_node (no_gui:=true)."""

    def __init__(self, robo):
        n = object.__new__(mirror_node.MirrorNode)
        n._logger = logging.getLogger('teste')
        n._lock = threading.Lock()
        n._servoj_period_s = 0.005
        n._stop = threading.Event()
        n._driver, n._connected, n._last_servoj_q = robo, True, None
        n._stop_pub = _Pub()
        n._phase, n._latest_q = 'IDLE', None
        self.n, self.stops = n, n._stop_pub.msgs
        self._fim, self._laco = n._stop, n._servoj_loop

    def estado(self, fase, q):
        with self.n._lock:
            self.n._phase, self.n._latest_q = fase, list(q)


LACOS = pytest.mark.parametrize('Laco', [_LacoGUI, _LacoNo])


def _maior_salto(robo, medida):
    return max((math.degrees(float(np.max(np.abs(q - medida))))
                for q in robo.servoj), default=0.0)


@LACOS
def test_alvo_longe_do_braco_nao_e_comandado(robo, Laco):
    """O solavanco relatado: braço na home, /joint_states em zeros."""
    robo.mede(HOME)
    with Laco(robo) as laco:
        laco.estado('HOME', ZEROS)
        time.sleep(0.1)
    assert robo.servoj == [], (
        f'ServoJ a {_maior_salto(robo, HOME):.0f}° do braço')
    assert [m.data for m in laco.stops] == ['stop'], (
        'o explorer tem de ser parado, e uma vez só')


@LACOS
def test_salto_no_meio_do_run_congela_ate_o_run_acabar(robo, Laco):
    """Dois publicadores em /joint_states alternam pose boa e zeros. Depois do
    primeiro salto o braço fica parado: seguir as amostras boas seria confiar
    numa fonte que acabou de mentir. O run seguinte começa limpo."""
    robo.mede(HOME)
    perto = HOME + math.radians(0.5)
    with Laco(robo) as laco:
        laco.estado('DESCENDING', HOME)
        time.sleep(0.05)
        antes = len(robo.servoj)
        assert antes >= 1, 'run normal deixou de ser espelhado'
        laco.estado('DESCENDING', ZEROS)
        time.sleep(0.05)
        laco.estado('DESCENDING', perto)
        time.sleep(0.05)
        assert len(robo.servoj) == antes, 'voltou a seguir depois do salto'
        assert len(laco.stops) == 1

        laco.estado('ABORTED', perto)
        time.sleep(0.05)
        laco.estado('HOME', perto)
        time.sleep(0.05)
        assert len(robo.servoj) == antes + 1, 'não voltou no run seguinte'
    assert _maior_salto(robo, HOME) < 1.0


@LACOS
def test_sem_pose_medida_nao_comanda_as_cegas(robo, Laco):
    """Feedback mudo: não há como saber se o alvo está perto."""
    with Laco(robo) as laco:
        laco.estado('HOME', HOME)
        time.sleep(0.05)
    assert robo.servoj == []
    assert len(laco.stops) == 1


@LACOS
def test_braco_que_fica_para_tras_na_palpacao_congela(robo, Laco):
    """Aos poucos também: a folga do SERVOJ_LAG_S é só do braço na câmera."""
    with Laco(robo) as laco:
        for k in range(1, 11):                      # 10° em 0,2 s
            robo.mede(HOME)
            laco.estado('APPROACH', HOME + np.radians([k, 0, 0, 0, 0, 0]))
            time.sleep(0.02)
    assert np.degrees(robo.servoj[-1] - HOME)[0] < 5.5
    assert len(laco.stops) == 1


def test_operador_ve_por_que_o_braco_congelou(robo):
    robo.mede(HOME)
    with _LacoGUI(robo) as laco:
        laco.estado('HOME', ZEROS)
        time.sleep(0.05)
    assert len(laco.g.status) == 1
    assert '146°' in laco.g.status[0] and '/joint_states' in laco.g.status[0]


def test_distancia_usa_o_pacote_mais_novo(robo):
    """Entrada no meio de um pacote, vários acumulados e o último cortado:
    vale o último COMPLETO."""
    novo = HOME + math.radians(3.0)
    robo.robo.sendall(_pacote(ZEROS + 1.0)[700:] + _pacote(HOME) * 4
                      + _pacote(novo) + _pacote(HOME)[:600])
    assert robo.servoj_gap_rad(novo) < 1e-6
    # O resto do pacote cortado chega: o próximo completo é achado do mesmo
    # jeito, sem depender de o fluxo ter ficado alinhado.
    robo.robo.sendall(_pacote(HOME)[600:] + _pacote(HOME))
    assert robo.servoj_gap_rad(HOME) < 1e-6


def test_zeros_e_leitura_velha_nao_servem_de_referencia(robo, monkeypatch):
    robo.mede(ZEROS)
    assert robo.servoj_gap_rad(ZEROS) == math.inf
    robo.mede(HOME)
    assert robo.servoj_gap_rad(HOME) < 1e-6
    robo.mede(ZEROS)                            # blip: vale a última pose boa
    assert robo.servoj_gap_rad(HOME) < 1e-6
    monkeypatch.setattr(real_driver, 'POSE_MAX_AGE_S', -1.0)
    assert robo.servoj_gap_rad(HOME) == math.inf


def test_distancia_nao_espera_pacote_nem_outro_leitor(robo):
    """Roda dentro do laço de ServoJ. Com o lock ocupado (heartbeat lendo) uma
    espera aqui travaria o teste; sem pacote novo, usaria o timeout inteiro."""
    robo.mede(HOME)
    assert robo.servoj_gap_rad(HOME) < 1e-6
    robo._feed.settimeout(5.0)
    t0 = time.monotonic()
    assert robo.servoj_gap_rad(HOME) < 1e-6     # nada novo: usa a última
    with robo._feed_lock:
        assert robo.servoj_gap_rad(HOME) < 1e-6
    assert time.monotonic() - t0 < 1.0
    assert robo._feed.gettimeout() == 5.0, 'timeout do socket não restaurado'


# ── 2. Leitura zerada não é pose ──────────────────────────────────────

def test_driver_recusa_leitura_zerada(robo):
    robo.mede(ZEROS)
    with pytest.raises(CR10RealDriverError, match='zer'):
        robo.read_joints_urdf()
    robo.mede(HOME)
    assert np.allclose(robo.read_joints_urdf(), HOME)


def test_leitura_fresca_ainda_entrega_zeros_a_quem_filtra(robo):
    """O laço do drag ignora o blip por conta própria e desliga o arrasto
    depois de 5 ERROS seguidos: se esta leitura passasse a levantar, um blip
    de 150 ms derrubaria o drag no meio do uso."""
    fim = threading.Event()

    def firmware():
        while not fim.wait(0.005):
            robo.mede(ZEROS)
    t = threading.Thread(target=firmware, daemon=True)
    t.start()
    try:
        assert np.linalg.norm(robo.read_joints_urdf_latest()) < 1e-9
    finally:
        fim.set()
        t.join(1.0)


def test_sincronizacao_ignora_zeros_e_usa_a_pose_que_vier(robo, monkeypatch):
    """Lido em zeros logo após conectar, o simulador ia para zeros."""
    monkeypatch.setattr(gui.time, 'sleep', lambda _s: None)
    g = _gui(robo)
    robo.mede(ZEROS, ZEROS)
    g._sync_gazebo_to_real(robo)
    assert g._arm_pub.msgs == [], 'simulador mandado para zeros'
    assert any('ync' in s for s in g.status), 'o operador não ficou sabendo'

    g = _gui(robo)
    robo.mede(ZEROS, ZEROS, HOME)
    g._sync_gazebo_to_real(robo)
    assert len(g._arm_pub.msgs) == 1
    assert np.allclose(g._arm_pub.msgs[0].points[0].positions, HOME)


def test_captura_da_home_recusa_zeros(tmp_path, monkeypatch):
    """Gravada em zeros, a home virava um MovJ até zeros a cada Start."""
    arquivo = tmp_path / 'home_pose.json'
    monkeypatch.setattr(gui, 'home_pose_file', lambda _ee: str(arquivo))
    monkeypatch.setattr(gui, '_REAL_DRIVER_OK', True)
    leitor = SimpleNamespace(read_joints_urdf_latest=lambda: ZEROS.copy())
    g = _gui(leitor, _end_effector='touch_tool',
             _publish_arm_from_sliders=lambda: None)
    home = dict(g._arm_home_deg)
    g._capture_arm_from_robot()
    assert not arquivo.exists()
    assert g._arm_home_deg == home
    assert 'Failed to read joints' in g.status[-1]


def test_pose_do_launch_recusa_zeros(monkeypatch):
    monkeypatch.setattr(real_pose_sync, '_DRIVER_OK', True)
    monkeypatch.setattr(real_pose_sync, 'CR10RealDriver',
                        lambda ip, config=None: _Robo(ZEROS))
    no = SimpleNamespace(get_logger=lambda: logging.getLogger('teste'))
    assert real_pose_sync.RealPoseSync._read_robot_joints_urdf(
        no, '127.0.0.1') is None


# ── 3. O Start espera a conexão ───────────────────────────────────────

class _Passou(Exception):
    """O Start passou das guardas e começou a montar o run."""


def _aperta_start(**campos):
    def montar_o_run():
        raise _Passou
    g = _gui(None, _suppress=montar_o_run, **campos)
    try:
        g._on_start()
    except _Passou:
        return g, True
    return g, False


@pytest.mark.parametrize('estado', ['_robot_connecting', '_robot_reconnecting'])
def test_start_recusado_enquanto_o_cr10_conecta(estado):
    """O pré-home via "não conectado" e liberava o run como só-simulação; a
    conexão terminava no meio dele e o braço saltava para onde o sim já ia."""
    g, passou = _aperta_start(**{estado: True})
    assert not passou
    assert g._starting_palpation is False, 'o botão Start ficaria travado'
    assert 'connecting' in g.status[-1]


def test_start_so_simulacao_nao_depende_da_conexao():
    _, passou = _aperta_start(_robot_mode='SIM_ONLY', _robot_reconnecting=True)
    assert passou
    _, passou = _aperta_start()                 # MIRROR sem conexão pedida
    assert passou


# ── 4. Stop e E-STOP ──────────────────────────────────────────────────

def _para_movimento_salvo(g):
    g._stop_execution()


@pytest.mark.parametrize('parar', [
    lambda g: g._on_stop_palpation(), _para_movimento_salvo],
    ids=['palpacao', 'movimento_salvo'])
def test_stop_manda_um_comando_que_o_controlador_conhece(robo, parar):
    """`Halt()` não existe no V4.5.1: o controlador respondia -10000 e o braço
    seguia até o fim do movimento, com a tela dizendo que tinha parado."""
    parar(_gui(robo))
    assert 'Stop()' in robo._dash.cmds
    assert not [c for c in robo._dash.cmds if c.startswith('Halt')]


def _parado_no_prehome(robo):
    """Start apertado com o braço a 40° da home: pré-home em curso."""
    longe = HOME.copy()
    longe[0] += math.radians(40.0)
    robo.q = longe
    robo.read_joints_urdf_latest = lambda: robo.q
    g = _gui(robo, _starting_palpation=True)
    g._apply_arm_home = lambda: g._mirror_movj_debounced(list(HOME))
    g._do_palpation_start({'mode': 'TOUCH'})
    assert g._prehoming and g._start_published_t == 0.0
    return g


def _estop(g):
    g._estop_engage()


@pytest.mark.parametrize('parar', [
    lambda g: g._on_stop_palpation(), _estop], ids=['stop', 'estop'])
def test_parar_na_ida_a_home_cancela_a_palpacao(robo, parar):
    """A palpação começava sozinha assim que o braço chegasse à home, mesmo
    depois do Stop, e até depois de um E-STOP solto e do botão Home."""
    g = _parado_no_prehome(robo)
    parar(g)
    robo.q = HOME.copy()                        # o braço chega à home depois
    time.sleep(0.5)
    assert g._start_published_t == 0.0, 'a palpação começou sozinha'
    assert not g._prehoming and not g._starting_palpation, (
        'o Start seguinte ficaria bloqueado')
    assert not [c for c in robo._dash.cmds if c.startswith('MovJ')], (
        'o MovJ da home, ainda no debounce, saiu depois da parada')


def test_stop_depois_de_o_braco_chegar_ainda_cancela(robo):
    """O worker já liberou e o start está na fila do Tk quando o Stop entra."""
    g = _gui(robo, _starting_palpation=True)
    g._on_stop_palpation()
    g._do_palpation_start({'mode': 'TOUCH'}, prehomed=True)
    assert g._start_published_t == 0.0


def test_movj_ja_disparado_nao_sai_depois_do_stop(robo):
    """O debounce venceu e a thread dele espera o Tk; `Timer.cancel()` não a
    alcança mais."""
    g = _gui(robo, _mirror_timer=threading.Timer(60.0, lambda: None))
    g._on_stop_palpation()
    g._mirror_movj_send(list(HOME))
    assert not [c for c in robo._dash.cmds if c.startswith('MovJ')]
