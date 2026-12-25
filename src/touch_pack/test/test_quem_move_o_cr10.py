"""O CR10 só anda quando esta tela manda, e nada volta a movê-lo sozinho.

Revisão de 24/12/2026. Em MIRROR e parado, o espelho ouvia o tópico da
trajetória: o jog do rehab_pack em simulação, ou o primeiro toque num slider
da GUI da mão, saía como MovJ no braço real, sem limite de distância. E um
Loop de movimento salvo sobrevivia à desconexão e à queda da rede: conectado
de novo, o CR10 voltava a andar sem ninguém clicar em nada.

Quem muda o braço que os comandos movem (modo, desconexão, queda, conexão)
encerra tudo antes, e um Stop só diz que parou se o controlador confirmou.
"""
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')

from test_movimento_salvo_na_palpacao import _CR10, _tela     # noqa: E402
from test_salto_para_zeros import (                           # noqa: E402
    HOME, _gui, _LacoGUI, _Robo,
)
from touch_pack.real_driver import CR10RealDriverError        # noqa: E402

LONGE = HOME + np.radians([20, 0, 0, 0, 0, 0])


def _botao():
    return SimpleNamespace(set_state=lambda *_a: None)


def _conexao(**campos):
    """O que conectar, desconectar e trocar de modo usam da tela."""
    return dict(
        _robot_connect_btn=_botao(), _robot_heartbeat_thread=None,
        _robot_heartbeat_stop=threading.Event(), _robot_reconnect_thread=None,
        _robot_mode_var=SimpleNamespace(set=lambda _v: None),
        _imu_tracking=False, _save_robot_config=lambda: None,
        _spawn_robot_reconnect=lambda: None, _drag_btn=None,
        _start_robot_heartbeat=lambda: None,
        _sync_gazebo_to_real=lambda _drv: None, _follow_last_q=None,
        **campos)


# ── 1. Só o que esta tela mandou ──────────────────────────────────────

def test_so_o_que_a_tela_manda_vai_ao_cr10():
    g = _gui(_CR10())
    movj = []
    g._mirror_movj_debounced = movj.append
    g._publish_arm_q(LONGE, 0.1)
    assert np.allclose(movj, [LONGE])
    assert np.allclose(g._arm_pub.msgs[0].points[0].positions, LONGE)


@pytest.mark.parametrize('modulo', ['palpation_gui', 'mirror_node'])
def test_ninguem_ouve_o_topico_da_trajetoria(modulo):
    """Num grafo ROS de verdade: outro nó publica, com o espelho parado."""
    import importlib
    import inspect
    mod = importlib.import_module(f'touch_pack.{modulo}')
    fonte = inspect.getsource(mod)
    inscricoes = fonte.split('create_subscription(')[1:]
    assert inscricoes and not any(
        'joint_trajectory' in s[:200] for s in inscricoes)


# ── 2. Loop: nem reconexão, nem troca de modo o levam ao CR10 ─────────

def _em_loop(cr10, **estado):
    g = _tela(cr10, **_conexao(**estado))
    g._arm_pose_deg = lambda: None
    g._start_movement(1, loop=True)
    time.sleep(0.25)
    return g


def _novo_cr10(g):
    cr10 = _CR10()
    g._finish_robot_connect('127.0.0.1', cr10, '')
    time.sleep(0.4)
    return cr10


@pytest.mark.parametrize('cai', [
    lambda g: g._on_robot_connection_lost(),
    lambda g: g._disconnect_real_robot()], ids=['queda', 'desconectar'])
def test_loop_nao_volta_a_mover_o_cr10_ao_reconectar(cai):
    velho = _CR10()
    velho.stop = velho.close = lambda: None
    g = _em_loop(velho)
    assert velho.movj, 'o Loop nem começou'
    cai(g)
    g._exec_thread.join(1.0)
    assert not g._exec_thread.is_alive()
    assert _novo_cr10(g).movj == 0, 'o CR10 andou sem ninguém clicar em Run'


@pytest.mark.parametrize('de, para', [('SIM_ONLY', 'MIRROR'),
                                      ('MIRROR', 'SIM_ONLY')])
def test_loop_acaba_na_troca_de_modo(de, para):
    cr10 = _CR10()
    paradas = []
    cr10.stop_motion = lambda: paradas.append(1)
    g = _em_loop(cr10, _robot_mode=de)
    antes = cr10.movj
    assert bool(antes) == (de == 'MIRROR')
    g._set_robot_mode(para)
    g._exec_thread.join(1.0)
    time.sleep(0.2)
    assert not g._exec_thread.is_alive() and cr10.movj == antes
    assert g._robot_mode == para
    assert bool(paradas) == (de == 'MIRROR'), (
        'a tela diria "só simulação" com o CR10 ainda a caminho')


def test_escolher_o_mesmo_modo_nao_para_nada():
    g = _em_loop(_CR10())
    g._set_robot_mode('MIRROR')
    assert not g._exec_stop.is_set()
    g._exec_stop.set()


def test_loop_em_mirror_sem_robo_respeita_o_tempo_de_cada_pose():
    """Sem driver ele não esperava nada: 34 mil trajetórias em 2 s."""
    g = _em_loop(None)
    time.sleep(0.5)
    g._exec_stop.set()
    assert 3 <= len(g._arm_pub.msgs) <= 10        # 0,1 s por pose


def test_movj_recusado_encerra_o_loop_e_diz_por_que():
    cr10 = _CR10()

    def recusa(_q):
        raise CR10RealDriverError('MovJ falhou: code=-2')

    cr10.mov_j_joint_deg, cr10.modo = recusa, 5       # parado
    g = _em_loop(cr10)
    assert not g._exec_thread.is_alive() and len(g._arm_pub.msgs) == 1
    assert 'code=-2' in g.status[-1]


# ── 3. As outras fontes de movimento param junto ─────────────────────

@pytest.mark.parametrize('gatilho', [
    lambda g: g._on_robot_connection_lost(),
    lambda g: g._disconnect_real_robot(),
    lambda g: g._set_robot_mode('SIM_ONLY'),
    lambda g: g._finish_robot_connect('127.0.0.1', _CR10(), ''),
    lambda g: g._on_stop_palpation(),
    lambda g: g._estop_engage(),
], ids=['queda', 'desconectar', 'modo', 'conectar', 'stop', 'estop'])
def test_tudo_o_que_manda_pontos_para(gatilho):
    cr10 = _CR10()
    cr10.stop = cr10.close = lambda: None
    cr10.emergency_stop = lambda _chave: True
    cancelados = []
    g = _gui(cr10, **_conexao(_starting_palpation=True, _prehoming=True))
    g.root.after_cancel = cancelados.append
    g._imu_tracking = True
    g._imu_stop_tracking = lambda _m: setattr(g, '_imu_tracking', False)
    g._manip_active = True
    g._manip_cancel_drag = lambda: setattr(g, '_manip_active', False)
    g._cam_arm = SimpleNamespace(real=True)
    camera = [True]
    g._cam_mirror_var = SimpleNamespace(set=lambda v: camera.append(v))
    g._eci_posn_after = 'pedido'
    g._mirror_timer = timer = threading.Timer(60, lambda: None)
    g._refresh_estop_button = lambda: None
    g._arm_pose_deg = lambda: None
    gatilho(g)
    assert not g._imu_tracking and not g._manip_active and g._cam_arm is None
    assert camera[-1] is False and g._exec_stop.is_set()
    assert not g._starting_palpation and not g._prehoming
    assert cancelados == ['pedido'], 'a mão ainda fecharia depois da parada'
    assert timer.finished.is_set() and g._mirror_timer is None


# ── 4. Queda ou desconexão no meio de um run ─────────────────────────

def test_run_congela_na_queda_e_nao_salta_ao_reconectar():
    """Sem o CR10 o simulador seguia o run sozinho, e o primeiro ServoJ depois
    da reconexão descarregava a distância inteira num ponto de 30 ms."""
    robo, novo = _Robo(HOME), _Robo(HOME)
    with _LacoGUI(robo) as laco:
        g = laco.g
        g.__dict__.update(_conexao(_rec_fh=None, _home_known_reported=False))
        laco.estado('DESCENDING', HOME)
        time.sleep(0.05)
        assert robo.servoj, 'o laço nem rodou'
        g._on_robot_connection_lost()
        assert len(g._freeze_pub.msgs) == 1 and 'frozen' in g.status[-1]
        # O explorer congela, com o simulador já 3° à frente do braço.
        laco.estado('DESCENDING', HOME + np.radians([3, 0, 0, 0, 0, 0]))
        g._cb_status(SimpleNamespace(phase='FROZEN', cycle=0, cycles_total=1,
                                     paused=False))
        g._finish_robot_connect('127.0.0.1', novo, '')
        time.sleep(0.1)
    assert novo.servoj == [], 'o braço saltaria 3° ao reconectar'


def test_queda_fora_do_run_nao_congela_nada():
    g = _gui(_Robo(HOME), **_conexao())
    g._on_robot_connection_lost()
    assert not g._freeze_pub.msgs


# ── 5. Stop só diz que parou se o controlador confirmou ──────────────

DOIS_STOPS = pytest.mark.parametrize('parar', [
    lambda g: g._on_stop_palpation(), lambda g: g._stop_execution()],
    ids=['stop_palpation', 'stop_do_movimento'])


@DOIS_STOPS
@pytest.mark.parametrize('falha', ['recusado', 'sem_resposta', 'sem_socket',
                                   'reconectando'])
def test_stop_que_nao_chegou_nao_diz_que_parou(parar, falha):
    robo = _Robo(HOME)
    g = _gui(robo, _imu_tracking=False)
    if falha == 'recusado':
        robo._send_dash = lambda cmd: f'-1,{{}},{cmd};'
    elif falha == 'sem_resposta':
        robo._send_dash = lambda cmd: ''
    elif falha == 'sem_socket':
        robo._dash = None
    else:
        g._real_driver, g._robot_connected = None, False
        g._robot_reconnecting = True
    parar(g)
    assert 'NOT confirmed' in g.status[-1] and 'E-Stop' in g.status[-1]


@DOIS_STOPS
def test_stop_confirmado_diz_que_parou(parar):
    robo = _Robo(HOME)
    g = _gui(robo, _imu_tracking=False)
    parar(g)
    assert robo._dash.cmds == ['Stop()', 'Continue()']
    assert 'topped' in g.status[-1] and 'NOT' not in g.status[-1]


def test_stop_em_simulacao_nao_fala_do_cr10():
    g = _gui(None, _robot_mode='SIM_ONLY', _imu_tracking=False)
    g._on_stop_palpation()
    assert g.status[-1] == 'Stopped by the operator.'


# ── 6. Conectar no meio de outra conexão, ou de um run ───────────────

def test_clique_durante_a_reconexao_automatica_so_a_cancela():
    """Abria uma segunda sessão, e uma das duas ficava sem dono."""
    g = _gui(None, **_conexao(_robot_reconnecting=True))
    g._connect_robot_worker = lambda _ip: pytest.fail('segunda conexão')
    g._connect_real_robot()
    assert not g._robot_reconnecting and not g._robot_connecting
    assert 'cancelled' in g.status[-1]


def test_reconexao_cancelada_fecha_o_que_abriu(monkeypatch):
    fechados, entregues = [], []

    class _Drv:
        def __init__(self, **_k): pass
        def connect(self): pass
        def alarme(self): return ''
        def enable(self): g._robot_reconnecting = False      # o clique
        def robot_mode(self): return '0,{5},;'
        def close(self): fechados.append(1)

    g = _gui(None, **_conexao(_robot_reconnecting=True,
                              _stop_event=threading.Event()))
    g._finish_robot_connect = lambda *_a: entregues.append(1)
    monkeypatch.setattr('touch_pack.gui_robot.CR10RealDriver', _Drv)
    monkeypatch.setattr('touch_pack.gui_robot.time.sleep', lambda _s: None)
    g._robot_reconnect_worker('127.0.0.1')
    assert fechados == [1] and not entregues


def test_conectar_no_meio_de_um_run_e_recusado():
    """O run começou só no simulador; o CR10 entraria nele de um salto."""
    g = _gui(None, _latest_phase='SLIDING', **_conexao())
    g._connect_real_robot()
    assert not g._robot_connecting and 'SLIDING' in g.status[-1]
