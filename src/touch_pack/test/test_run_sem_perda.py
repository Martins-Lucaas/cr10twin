"""Um run gravado não se perde, e um start velho não move o braço.

Achados da revisão de 24/12/2026, todos silenciosos: o ensaio corria, e o que
faltava só aparecia ao abrir os arquivos.
"""
import os
import pathlib
import sys
import threading
import time
import types

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
os.environ.setdefault('ROS_DOMAIN_ID', '77')

rclpy = pytest.importorskip('rclpy')
from builtin_interfaces.msg import Time                       # noqa: E402
from geometry_msgs.msg import WrenchStamped                   # noqa: E402
from std_msgs.msg import String                               # noqa: E402
from touch_pack_msgs.msg import (                             # noqa: E402
    LoadCellSample, MatrixPoint, PalpationStart, PalpationStatus)

from touch_pack import palpation_logger as PL                 # noqa: E402
from touch_pack.constants import RUN_START_GRACE_S, TOUCH_EVENT_TOPIC  # noqa: E402

RID = '20261224_100000'
HOME = [0.0, 0.0, -90.0, 0.0, 90.0, 0.0]


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture()
def logger(ros, tmp_path, monkeypatch):
    monkeypatch.setattr(PL, 'OUTPUT_DIR', str(tmp_path))
    monkeypatch.setattr(PL.PalpationLogger, '_generate_report',
                        lambda self, path: None)
    lg = PL.PalpationLogger()
    yield lg
    lg.close()
    lg.destroy_node()


@pytest.fixture()
def explorer(ros):
    from touch_pack.tactile_explorer import TactileExplorer
    n = TactileExplorer()
    n._send_hand_pose = lambda *a, **k: None
    n._run_protocol = lambda: None
    yield n
    n.destroy_node()


def _start(run_id=RID, mode='SLIDE', **campos):
    m = PalpationStart()
    m.mode, m.run_id, m.force_n, m.depth_mm = mode, run_id, 1.0, 10.0
    m.speed_mms, m.slide_dist_mm, m.home_deg = 10.0, 10.0, HOME
    for k, v in campos.items():
        setattr(m, k, v)
    return m


def _status(lg, phase):
    lg._cb_status(PalpationStatus(phase=phase))


# ── Start retido de outra sessão ──────────────────────────────────────
@pytest.mark.parametrize('agora_s,carimbo_s,velho', [
    (0.0, 500.0, True),       # nó reiniciado: o /clock ainda não chegou
    (3.0, 500.0, True),       # Gazebo reiniciado do zero
    (560.0, 500.0, True),     # comando de um minuto atrás
    (503.0, 500.0, False),
    (499.5, 500.0, False),    # atraso normal entre dois nós
])
def test_start_de_outra_sessao_nao_move_o_braco(
        explorer, agora_s, carimbo_s, velho):
    explorer.get_clock = lambda: types.SimpleNamespace(
        now=lambda: types.SimpleNamespace(nanoseconds=int(agora_s * 1e9)))
    m = _start(stamp=Time(sec=int(carimbo_s)))
    assert explorer._start_is_stale(m) is velho


def test_home_ausente_e_recusada(explorer):
    """`ros2 topic pub` sem `home_deg` chega como seis zeros, e a HOME é para
    onde o braço vai."""
    assert explorer._start_from_msg(_start(home_deg=[0.0] * 6)) is False
    assert explorer._phase == 'ABORTED'
    assert explorer._start_from_msg(_start()) is True


# ── O arquivo do run ──────────────────────────────────────────────────
def test_start_repetido_nao_apaga_o_run_gravado(logger, tmp_path):
    logger._cb_start(_start())
    csv = pathlib.Path(logger._run_path)
    _status(logger, 'HOLD')
    _status(logger, 'DONE')
    csv.write_text('dados do ensaio\n')
    logger._cb_start(_start())            # logger reaberto: o latch repete
    assert csv.read_text() == 'dados do ensaio\n'
    assert logger._csv_fh is None
    logger._cb_start(_start('20261224_100500'))
    assert logger._csv_fh is not None, 'o run seguinte grava normalmente'


@pytest.mark.parametrize('anterior', ['DONE', 'ABORTED', 'FROZEN'])
def test_status_do_run_anterior_nao_fecha_o_novo(logger, anterior):
    """O MATRIX_MAP leva ~0,5 s para mudar de fase depois do start."""
    logger._cb_start(_start(mode='MATRIX_MAP'))
    for _ in range(5):
        _status(logger, anterior)
    assert logger._csv_fh is not None
    _status(logger, 'DESCENDING')
    _status(logger, anterior)
    assert logger._csv_fh is None, 'o fim do próprio run fecha na hora'


@pytest.mark.parametrize('fase', ['ABORTED', 'IDLE'])
def test_run_recusado_fecha_depois_do_prazo(logger, fase):
    logger._cb_start(_start())
    _status(logger, fase)
    assert logger._csv_fh is not None
    logger._run_t0 -= RUN_START_GRACE_S + 1.0
    _status(logger, fase)
    assert logger._csv_fh is None


def test_start_logo_depois_do_done_vale(explorer):
    """O nó fica ocupado 0,5 s depois do DONE. O Start sumia nesse intervalo,
    e o logger gravava um run que nunca aconteceu."""
    recebidos = []
    explorer._start_is_stale = lambda m: False
    explorer._start_from_msg = lambda m: recebidos.append(m.run_id)
    explorer._busy.set()
    explorer._phase = 'DONE'
    explorer._protocol_thread = threading.Thread(
        target=lambda: (time.sleep(0.3), explorer._busy.clear()))
    explorer._protocol_thread.start()
    explorer._cb_start(_start())
    assert recebidos == [RID]
    explorer._phase = 'HOLD'
    explorer._busy.set()
    explorer._cb_start(_start())
    assert recebidos == [RID], 'no meio de um ensaio continua recusado'
    explorer._busy.clear()


class _GUI:
    """O que PalpationGUI._cb_status toca."""

    def __init__(self, fase):
        self._lock = threading.Lock()
        self._estop_latched = False
        self._latest_phase, self._phase_t_start = fase, time.time() - 60.0
        self._start_published_t = time.time()
        self._rec_fh, self._rec_auto = object(), True
        self._home_known_reported = False
        self._matrix_live_index = 0
        self.fechou = 0
        self.root = types.SimpleNamespace(after=lambda _ms, f, *a: f(*a))

    def _stop_recording(self):
        self.fechou += 1

    def status(self, fase):
        from touch_pack.palpation_gui import PalpationGUI
        PalpationGUI._cb_status(self, PalpationStatus(phase=fase))


def test_gui_nao_fecha_a_gravacao_com_o_status_do_run_anterior():
    g = _GUI('DONE')
    g.status('DONE')
    assert g.fechou == 0
    g.status('DESCENDING')
    g.status('DONE')
    assert g.fechou == 1


@pytest.mark.parametrize('fase', ['ABORTED', 'IDLE'])
def test_gui_fecha_a_gravacao_de_um_run_recusado(fase):
    g = _GUI('DONE')
    g.status('ABORTED')                 # a fase mudou depois do Start
    assert g.fechou == 1
    g = _GUI(fase)
    g.status(fase)
    assert g.fechou == 0
    g._start_published_t -= RUN_START_GRACE_S + 1.0
    g.status(fase)
    assert g.fechou == 1


# ── Cada amostra e cada spike contam ──────────────────────────────────
def test_rajada_de_spikes_e_contada_inteira(logger):
    logger._cb_start(_start())
    n = rclpy.create_node('rajada')
    pub = n.create_publisher(String, TOUCH_EVENT_TOPIC, PL._QOS_SENSOR)
    fim = time.time() + 5.0
    while pub.get_subscription_count() == 0 and time.time() < fim:
        time.sleep(0.02)
    for _ in range(60):
        pub.publish(String(data='RA'))
    fim = time.time() + 5.0
    while logger._evt_counts['RA'] < 60 and time.time() < fim:
        rclpy.spin_once(logger, timeout_sec=0.05)
    n.destroy_node()
    assert logger._evt_counts['RA'] == 60


def test_forca_simulada_tambem_e_gravada(ros):
    from touch_pack.sim_force_bridge import SimForceBridge
    n = SimForceBridge()
    amostras = []
    n._sample_pub = types.SimpleNamespace(publish=amostras.append)
    n._offset = 0.5
    w = WrenchStamped()
    w.wrench.force.z = -3.0
    for _ in range(2):
        n._on_wrench(w)
        n._tick()
    n.destroy_node()
    a, b = amostras
    assert (a.seq, b.seq) == (1, 2)
    assert a.calibrated and a.force_net_n == pytest.approx(2.5)
    # O explorer refaz a força crua por esta conta (_cb_lc_sample_net).
    assert a.force_net_n + a.voltage_raw - a.voltage == pytest.approx(2.5)


def test_logger_aberto_pela_gui_usa_o_sensor_da_gui(monkeypatch):
    """Sem isto o logger subia com a grade 5×5 e descartava todo quadro 4×4."""
    from touch_pack import palpation_gui as G
    from touch_pack.constants import touch_sensor_spec
    cmd = []
    monkeypatch.setattr(G.subprocess, 'Popen', lambda c, **k: (
        cmd.extend(c), types.SimpleNamespace(stdout=[]))[1])
    G.PalpationGUI._ensure_palpation_logger(types.SimpleNamespace(
        _logger_proc=None, _touch_spec=touch_sensor_spec('4'),
        get_node_names=lambda: []))
    args = cmd[cmd.index('--ros-args'):]
    ctx = rclpy.Context()
    rclpy.init(args=args, context=ctx)
    n = rclpy.create_node('confere', context=ctx,
                          automatically_declare_parameters_from_overrides=True)
    try:
        assert n.get_parameter('sensor').value == '4'
    finally:
        n.destroy_node()
        rclpy.shutdown(context=ctx)


def _amostra(lg, seq):
    lg._cb_lc_sample(LoadCellSample(seq=seq, calibrated=True))


@pytest.mark.parametrize('seqs,aviso', [
    ((1, 2, 3), None),
    ((1, 2, 5), '2 of 5'),
    ((4294967295, 0, 1), None),         # uint32 dando a volta
    ((90000, 1, 2), None),              # receiver reiniciado
    ((), 'NO force sample'),
])
def test_a_tela_avisa_quando_faltam_amostras(logger, seqs, aviso):
    avisos = []
    logger._warning_pub = types.SimpleNamespace(
        publish=lambda m: avisos.append(m.data))
    logger._cb_start(_start())
    for s in seqs:
        _amostra(logger, s)
    _status(logger, 'HOLD')
    _status(logger, 'DONE')
    assert (aviso in avisos[0]) if aviso else not avisos


def test_fechar_logo_depois_do_done_espera_o_relatorio(logger, monkeypatch):
    pronto = []
    monkeypatch.setattr(logger, '_generate_report', lambda p: (
        time.sleep(0.3), pronto.append(p)))
    logger._cb_start(_start())
    _amostra(logger, 1)
    _status(logger, 'HOLD')
    _status(logger, 'DONE')
    logger.close()
    assert pronto


def test_cada_linha_do_toque_leva_o_proprio_frame():
    """A serial chega em bloco: três frames de uma vez saíam como três cópias
    do último no sensors.csv."""
    pytest.importorskip('serial')
    from touch_pack.touch_source import TouchSensorSource
    src = TouchSensorSource(rows=5, cols=5, has_total=False,
                            udp_broadcast=False)
    bloco = ''.join('ADC,' + ','.join([str(v)] * 25) + f',t={v}000000\n'
                    for v in (1, 2, 3))
    _, amostras = src._ingest(bloco)
    assert [round(volt[0, 0] * 4095.0 / 3.3) for _, volt, _ in amostras] \
        == [1, 2, 3]
    assert [t for _, _, t in amostras] == [1.0, 2.0, 3.0]


def test_a_carga_da_ferramenta_chega_ao_cr10_sem_a_gui(monkeypatch):
    """Com no_gui o CR10 recebia sempre 0,5 kg, e é com esse número que ele
    decide o que é colisão."""
    from touch_pack import mirror_node as M
    recebido, chegou = {}, threading.Event()

    def driver(ip, config):
        recebido.update(ip=ip, kg=config.payload_kg, cog=config.payload_cog_m)
        chegou.set()
        raise OSError('sem robô no teste')
    monkeypatch.setattr(M, 'CR10RealDriver', driver)
    ctx = rclpy.Context()
    rclpy.init(context=ctx, args=[
        '--ros-args', '-p', 'robot_ip:=127.0.0.1', '-p', 'payload_kg:=1.3',
        '-p', 'payload_cog_z_mm:=80.0'])
    monkeypatch.setattr(M.Node, '__init__', lambda self, nome, _orig=M.Node.
                        __init__: _orig(self, nome, context=ctx))
    n = M.MirrorNode()
    try:
        assert chegou.wait(5.0)
    finally:
        n._stop.set()
        n.destroy_node()
        rclpy.shutdown(context=ctx)
    assert recebido == {'ip': '127.0.0.1', 'kg': 1.3,
                        'cog': (0.0, 0.0, pytest.approx(0.08))}


# ── Números que estavam errados ───────────────────────────────────────
def test_tara_ignora_a_carga_retirada_antes_do_clique():
    """3 N que saíram com a janela ainda aberta: a estabilidade (julgada pela
    mediana) aprovava, e a média punha o zero em 0,60 N."""
    from touch_pack.ft_receiver_node import FT_AXES, FtReceiverNode
    r = types.SimpleNamespace(
        _axis_i=2, _lock=threading.Lock(), _TARE_STABLE_N=0.5,
        _window_drift=FtReceiverNode._window_drift)
    win = [[3.0 if i < 160 else 0.0] * len(FT_AXES) for i in range(800)]
    ok, _ = FtReceiverNode._apply_tare(r, win)
    assert ok and r._tare == [0.0] * len(FT_AXES)


def test_grade_inclinada_nao_inventa_erro_de_posicao(explorer, logger):
    """Toque exatamente no ponto pedido de um plano a 30°: rel == plan."""
    if not hasattr(MatrixPoint(), 'rel_x_mm'):
        pytest.skip('touch_pack_msgs sem recompilar')
    a = np.radians(30.0)
    explorer._attack_dir = np.array([np.sin(a), 0.0, -np.cos(a)])
    explorer._matrix_origin = np.array([0.5, 0.1, 0.3])
    e1, e2, normal = explorer._matrix_plane_basis()
    tcp = explorer._matrix_origin + 0.010 * e1 + 0.005 * e2 - 0.002 * normal
    pontos = []
    explorer._matrix_pub = types.SimpleNamespace(publish=pontos.append)
    explorer._wp_total = 1
    explorer._publish_matrix_point(1, np.array([0.010, 0.005]), tcp, 1.0,
                                   time.time(), 'ok')
    logger._cb_start(_start(mode='MATRIX_MAP'))
    logger._cb_matrix_point(pontos[0])
    d = pathlib.Path(logger._run_dir) / 'matrix.csv'
    logger._close_run_locked('DONE')
    import csv
    linha = list(csv.DictReader(d.open()))[0]
    assert float(linha['rel_x_mm']) == pytest.approx(10.0, abs=1e-3)
    assert float(linha['rel_y_mm']) == pytest.approx(5.0, abs=1e-3)
    assert float(linha['depth_mm']) == pytest.approx(2.0, abs=1e-3)
