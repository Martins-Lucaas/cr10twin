"""Alarme ou colisão do CR10 encerra o run, e só o operador limpa.

O laço do espelho respondia a todo ServoJ recusado com ClearError() +
Continue() e repetia o ponto. Depois de uma colisão o alarme sumia em 30 ms,
antes de o heartbeat (1 Hz) vê-lo, e o run seguia até o fim empurrando o que
tinha acabado de bater. A reconexão automática limpava pelo enable().

Colisão é o RobotMode 11, não o 9. Com SetPostCollisionMode(1) ela também
pausa a fila e pode vir como 10, o modo do botão Pause; quem separa os dois é
o 117 do GetErrorID.
"""
import logging
import struct
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')

from test_salto_para_zeros import (                          # noqa: E402
    HOME, LACOS, _Dash, _gui, _LacoGUI, _LacoNo, _pacote, _Pub, _Robo,
)
import touch_pack.gui_robot as gui_robot                     # noqa: E402
import touch_pack.mirror_node as mirror_node                 # noqa: E402
from touch_pack.real_driver import (                         # noqa: E402
    FEEDBACK_ROBOT_MODE_OFFSET, CR10RealDriver, CR10RealDriverError,
)

ALARME, COLISAO, PAUSA = (9, ''), (11, '117'), (10, '117')


class _Controlador(_Dash):
    """Dashboard que entra em alarme e recusa movimento até o ClearError()."""

    def __init__(self):
        super().__init__()
        self.modo, self.ids, self.recusa = 5, '', '-2'
        self.aceitos = 0

    def sendall(self, dados):
        super().sendall(dados)
        cmd = self.cmds[-1]
        nome = cmd.split('(')[0]
        if nome == 'RobotMode':
            self._resp[-1] = f'0,{{{self.modo}}},{cmd};'.encode()
        elif nome == 'GetErrorID':
            self._resp[-1] = (f'0,{{[[{self.ids}],[],[],[],[],[],[]]}},'
                              f'{cmd};').encode()
        elif nome == 'ClearError':
            self.modo, self.ids = 5, ''
        elif cmd == 'EmergencyStop(0)' and 'EmergencyStop(1)' not in self.cmds:
            self._resp[-1] = f'-1,{{}},{cmd};'.encode()     # chave já solta
        elif nome in ('ServoJ', 'MovJ', 'MovL'):
            if self.modo == 5:
                self.aceitos += 1
            else:
                self._resp[-1] = f'{self.recusa},{{}},{cmd};'.encode()

    def mandou(self, *nomes):
        return [c for c in self.cmds if c.split('(')[0] in nomes]


class _CR10(_Robo):
    """_Robo com o ServoJ de verdade: a recusa vem do controlador."""

    servo_j = CR10RealDriver.servo_j

    def __init__(self):
        super().__init__(HOME)
        self._dash = self.ctl = _Controlador()

    def alarma(self, modo, ids='', recusa='-2'):
        self.ctl.modo, self.ctl.ids, self.ctl.recusa = modo, ids, recusa


@pytest.fixture
def cr10():
    r = _CR10()
    yield r
    r.close()


def _anda(laco, passos=8):
    """O simulador segue o run: um alvo novo a cada volta do laço."""
    for _ in range(passos):
        laco.passo = getattr(laco, 'passo', 0) + 1
        laco.estado('SLIDING', HOME + np.radians(0.02 * laco.passo))
        time.sleep(0.015)


def _encerrou(laco):
    """Quantas vezes o run foi encerrado: FREEZE na GUI, stop no nó."""
    if isinstance(laco, _LacoGUI) and not isinstance(laco, _LacoNo):
        return len(laco.g._freeze_pub.msgs)
    return len(laco.stops)


# ── 1. O laço não limpa nem insiste ───────────────────────────────────

@LACOS
@pytest.mark.parametrize('alarme, recusa', [
    (ALARME, '-2'), (COLISAO, '-2'), (PAUSA, '-1')],
    ids=['alarme', 'colisao', 'colisao_em_pausa'])
def test_alarme_encerra_o_run_sem_ser_limpo(cr10, Laco, alarme, recusa):
    with Laco(cr10) as laco:
        _anda(laco)
        antes = cr10.ctl.aceitos
        assert antes >= 1, 'run normal deixou de ser espelhado'
        cr10.alarma(*alarme, recusa)
        _anda(laco)
        assert _encerrou(laco) == 1
        cr10.alarma(5)                 # o controlador voltou por conta própria
        _anda(laco)
    assert cr10.ctl.aceitos == antes, 'o run continuou depois do alarme'
    assert not cr10.ctl.mandou('ClearError', 'Continue')


@LACOS
def test_alarme_so_no_feedback_tambem_encerra(cr10, Laco):
    """Link lento: o ACK da recusa chega depois do timeout do ServoJ e ninguém
    o lê. O RobotMode do pacote de feedback não depende dele."""
    pacote = bytearray(_pacote(HOME))
    struct.pack_into('<Q', pacote, FEEDBACK_ROBOT_MODE_OFFSET, 11)
    with Laco(cr10) as laco:
        _anda(laco)
        antes = cr10.ctl.aceitos
        cr10.robo.sendall(bytes(pacote))
        _anda(laco)
        assert _encerrou(laco) == 1
    assert cr10.ctl.aceitos <= antes + 1


@LACOS
def test_recusa_sem_alarme_ainda_e_repetida(cr10, Laco):
    """Fila pausada sem alarme: o Continue() continua resolvendo."""
    envia = cr10.ctl.sendall

    def fila_pausada(dados):
        envia(dados)
        if dados.startswith(b'ServoJ') and not cr10.ctl.mandou('Continue'):
            cr10.ctl._resp[-1] = b'-1,{},ServoJ();'
    cr10.ctl.sendall = fila_pausada
    with Laco(cr10) as laco:
        _anda(laco, 12)
    assert len(cr10.ctl.mandou('Continue')) == 1
    assert len(cr10.ctl.mandou('ServoJ')) >= 3
    assert not cr10.ctl.mandou('ClearError') and _encerrou(laco) == 0


# ── 2. Travada, a GUI não atrapalha a reação do braço ─────────────────

@pytest.mark.parametrize('alarme, chave', [
    (ALARME, True), (COLISAO, False), ((9, '117'), False)],
    ids=['alarme', 'colisao', 'colisao_no_modo_9'])
def test_colisao_trava_sem_cortar_o_recuo(cr10, alarme, chave):
    """O CR10 recua sozinho depois da colisão (SetBackDistance). Um
    EmergencyStop(1) nessa hora deixaria a ponta apertada."""
    with _LacoGUI(cr10) as laco:
        _anda(laco)
        cr10.alarma(*alarme)
        _anda(laco)
    assert laco.g._estop_latched
    assert bool(cr10.ctl.mandou('EmergencyStop')) is chave
    assert not cr10.ctl.mandou('Stop', 'DisableRobot')
    assert ('COLLISION' in laco.g.status[-1]) is not chave
    with pytest.raises(CR10RealDriverError, match='E-STOP'):
        cr10.mov_j_joint_deg([0.0] * 6)


def test_religar_nao_retoma_o_movimento_da_colisao(cr10, monkeypatch):
    """A colisão pausa a fila sem esvaziá-la: o Continue() do enable()
    terminaria o movimento que bateu, no clique de RECONECTAR."""
    monkeypatch.setattr('touch_pack.real_driver.time.sleep', lambda _s: None)
    cr10.alarma(*COLISAO)
    cr10.emergency_stop(chave=False)
    cr10.release_emergency_stop()
    seq = [c for c in cr10.ctl.cmds
           if c in ('ClearError()', 'Stop()', 'Continue()')]
    assert seq.index('Stop()') < seq.index('Continue()')
    assert 'ClearError()' in seq[:seq.index('Stop()')]
    assert not cr10.estop_engaged


def test_travada_nem_o_continue_sai(cr10):
    """Resume e Stop da tela, com o movimento que bateu ainda pausado."""
    cr10.alarma(*COLISAO)
    cr10.emergency_stop(chave=False)
    with pytest.raises(CR10RealDriverError, match='E-STOP'):
        cr10.resume()
    cr10.stop_motion()
    assert cr10.ctl.mandou('Stop') and not cr10.ctl.mandou('Continue')


def test_estop_no_meio_de_um_servoj_nao_manda_continue(cr10):
    """A trava local arma antes de o RobotMode do controlador mudar."""
    cr10.emergency_stop(chave=False)
    with pytest.raises(CR10RealDriverError, match='E-STOP'):
        cr10.servo_j_run(HOME)
    assert cr10.ctl.cmds == []


def test_estop_encerra_o_movimento_salvo(cr10):
    """Em loop, ele voltava a andar sozinho ao soltar a chave."""
    g = _gui(cr10)
    g._estop_engage()
    assert g._exec_stop.is_set()


# ── 3. Heartbeat: alarme fora do run, ou sem ServoJ recusado ──────────

@pytest.mark.parametrize('alarme, trava', [
    ((5, ''), False), ((7, ''), False), ((10, ''), False),
    (ALARME, True), (COLISAO, True), (PAUSA, True)],
    ids=['pronto', 'andando', 'botao_pause',
         'alarme', 'colisao', 'colisao_em_pausa'])
def test_heartbeat_reconhece_alarme_e_colisao(cr10, alarme, trava):
    cr10.alarma(*alarme)
    cr10.read_joints_urdf_latest = lambda: HOME.copy()
    voltas = iter([False] * 5 + [True])         # RobotMode sai na 5ª
    g = _gui(cr10, _robot_heartbeat_stop=SimpleNamespace(
        is_set=lambda: False, wait=lambda _s: next(voltas)))
    g._robot_heartbeat_loop()
    assert g._estop_latched is trava
    assert not cr10.ctl.mandou('ClearError', 'Continue')


# ── 4. Reconectar não limpa ───────────────────────────────────────────

@pytest.mark.parametrize('alarme, habilita', [
    ((4, ''), True), (ALARME, False), (COLISAO, False)],
    ids=['sem_alarme', 'alarme', 'colisao'])
def test_reconexao_da_gui_nao_limpa_alarme(cr10, monkeypatch, alarme,
                                           habilita):
    monkeypatch.setattr(gui_robot, 'CR10RealDriver', lambda **_k: cr10)
    monkeypatch.setattr(gui_robot.time, 'sleep', lambda _s: None)
    cr10.alarma(*alarme)
    habilitou, entregue = [], []
    cr10.enable = lambda: habilitou.append(1)
    g = _gui(None, _robot_reconnecting=True, _stop_event=threading.Event())
    g._finish_robot_connect = lambda _ip, drv, _modo: entregue.append(drv)
    g._robot_reconnect_worker('127.0.0.1')
    assert entregue == [cr10], 'sem o driver o heartbeat não vê o alarme'
    assert bool(habilitou) is habilita


def test_no_sem_gui_limpa_ao_subir_mas_nao_ao_reconectar(cr10, monkeypatch):
    """Subir o launch é um gesto do operador. A reconexão não é, e um MovJ
    recusado por alarme já bastava para provocá-la."""
    monkeypatch.setattr(mirror_node, 'CR10RealDriver', lambda **_k: cr10)
    habilitou, esperas = [], []
    cr10.enable = lambda: habilitou.append(cr10.ctl.modo)
    cr10.close = lambda: None
    n = object.__new__(mirror_node.MirrorNode)
    n._logger = logging.getLogger('teste')
    n._lock, n._driver, n._connected = threading.Lock(), None, False
    n._ja_conectou = False
    n._servoj_period_s, n._feedback_port = 0.03, 30004
    n._payload_kg, n._payload_cog_z_mm = 0.5, 50.0
    n._robot_ip = lambda: '127.0.0.1'
    n._stop_pub = _Pub()

    def espera(_s):
        esperas.append(n._connected)
        if len(esperas) == 1:                   # conectado: o link cai
            n._drop_connection(CR10RealDriverError('MovJ falhou'))
        elif len(esperas) == 3:                 # o operador limpou no robô
            cr10.alarma(5)
    n._stop = SimpleNamespace(is_set=lambda: len(esperas) >= 4, wait=espera)
    cr10.alarma(*COLISAO)
    n._connect_loop()
    assert esperas == [True, False, False, True]
    assert habilitou == [11, 5]
    assert [m.data for m in n._stop_pub.msgs] == ['stop', 'stop']
    assert not cr10.ctl.mandou('ClearError', 'Continue')
