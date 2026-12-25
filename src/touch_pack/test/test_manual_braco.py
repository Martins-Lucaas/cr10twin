"""Controle manual pela tela: cada gesto move o braço uma vez, e só o pedido.

Na célula simulada, antes: 1 mm de jog depois de um Stop levava o braço 26° de
volta ao alvo abandonado, e 30° depois de um movimento salvo, porque os
sliders seguiam na pose antiga. Digitar 100 numa junta mandava 1°, 10° e 100°.
Um arrasto de slider de 2 s deixava 8 MovJ na fila do CR10.

O nome começa com `m` pelo motivo que está em test_jog_cartesiano.py.
"""
import time
import tkinter as tk
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')

from test_jog_cartesiano import _tk_root, raiz              # noqa: E402,F401
from test_salto_para_zeros import _gui                      # noqa: E402
from touch_pack.constants import ARM_JOINTS                 # noqa: E402
from touch_pack.kinematics import (                         # noqa: E402
    forward_kinematics, T_TOUCH_TOOL_ATTACH,
)
from touch_pack.ui_helpers import confirm_twice             # noqa: E402

A = [90.0, 20.0, -145.0, 35.0, -90.0, 0.0]


def _com_j1(graus):
    return [graus] + A[1:]


class _CR10:
    """O feedback do braço real, e os movimentos que chegam a ele."""

    def __init__(self, q_deg):
        self.paradas, self.movj = 0, []
        self.em(q_deg)

    def em(self, q_deg):
        self._pose_medida = (np.radians(q_deg), time.monotonic())

    def poll_feedback(self):
        pass

    def stop_motion(self):
        self.paradas += 1

    def _send_dash(self, _cmd):
        return '0,{},;'

    def mov_j_joint_deg(self, q_deg):
        self.movj.append(q_deg)

    mov_l_joint_deg = mov_j_joint_deg


class _Tela:
    """A GUI de verdade, com um relógio e um braço que o teste move."""

    def __init__(self, raiz, relogio):
        self.relogio = relogio
        raiz.after = lambda *_a: None              # o teste é quem dá os ticks
        self.g = g = _gui(
            root=raiz, _robot_mode='SIM_ONLY', _end_effector='touch_tool',
            _manip_mirror_on=False, _arm_target_lbl=tk.Label(raiz),
            _man_tab_frame=None)
        g._build_cart_jog_card(raiz)
        g._build_joint_card(raiz)
        self.braco_em(A)

    def conecta(self, q_deg):
        self.g._real_driver, self.g._robot_connected = _CR10(q_deg), True
        self.g._robot_mode = 'MIRROR'

    def passa(self, segundos=0.1):
        for _ in range(round(segundos / 0.1)):
            self.relogio[0] += 0.1
            if self.g._real_driver is not None:       # o feedback não para
                self.g._real_driver.em(
                    np.degrees(self.g._real_driver._pose_medida[0]))
            self.g._manual_tick()

    def braco_em(self, q_deg):
        """O braço que os comandos movem chegou aqui."""
        if self.g._real_driver is not None:
            self.g._real_driver.em(q_deg)
        else:
            self.g._latest_joint_rad = list(np.radians(q_deg))
        self.passa()

    def campo(self, junta='joint1'):
        var = str(self.g.arm_sliders[junta])
        achados, fila = [], [self.g.root]
        while fila:
            w = fila.pop()
            fila += w.winfo_children()
            if type(w).__name__ == 'AngleEntry' and str(w._var) == var:
                achados.append(w)
        return achados[0]

    @property
    def sliders(self):
        return [self.g.arm_sliders[j].get() for j in ARM_JOINTS]

    @property
    def alvos(self):
        """Poses mandadas ao braço, em graus."""
        return [np.degrees(m.points[-1].positions)
                for m in self.g._arm_pub.msgs]


@pytest.fixture
def tela(raiz, monkeypatch):                                 # noqa: F811
    relogio = [1000.0]
    monkeypatch.setattr(time, 'monotonic', lambda: relogio[0])
    return _Tela(raiz, relogio)


def _tcp_mm(q_deg):
    return forward_kinematics(np.radians(q_deg),
                              T_end=T_TOUCH_TOOL_ATTACH)[:3, 3] * 1e3


# ── 1. O jog parte de onde o braço está ───────────────────────────────

@pytest.mark.parametrize('real', [False, True], ids=['sim', 'mirror'])
def test_jog_depois_de_stop_no_meio_do_caminho(tela, real):
    if real:
        tela.conecta(A)
    tela.g._set_joint('joint1', 130.0)
    tela.braco_em(_com_j1(103.5))
    assert tela.sliders[0] == 130.0, 'a caminho, o slider mostra o alvo'
    tela.g._on_stop_palpation()
    tela.passa()
    assert tela.sliders[0] == pytest.approx(103.5, abs=1e-3)
    tela.g._cart_jog(2, +1.0)
    d = _tcp_mm(tela.alvos[-1]) - _tcp_mm(_com_j1(103.5))
    assert d == pytest.approx([0, 0, 1.0], abs=0.02)


def test_jog_depois_de_um_movimento_que_nao_saiu_dos_sliders(tela):
    for j1 in (85.0, 70.0, 60.0):                 # movimento salvo, palpação
        tela.braco_em(_com_j1(j1))
    tela.g._cart_jog(2, +1.0)
    assert tela.alvos[-1][0] == pytest.approx(60.0, abs=0.5)


def test_jog_logo_depois_de_ligar_o_espelho_parte_do_cr10(tela):
    """O simulador em 90° e o CR10 em 60°: sem trazer os sliders, 1 mm de jog
    clicado antes do próximo tick girava o J1 do braço real em 30°."""
    tela.g._save_robot_config = lambda: None
    tela.g._real_driver, tela.g._robot_connected = _CR10(_com_j1(60.0)), True
    tela.g._set_robot_mode('MIRROR')
    tela.g._cart_jog(2, +1.0)
    d = _tcp_mm(tela.alvos[-1]) - _tcp_mm(_com_j1(60.0))
    assert d == pytest.approx([0, 0, 1.0], abs=0.02)


def test_sem_leitura_do_braco_o_jog_e_recusado(tela):
    tela.conecta(A)
    tela.g._real_driver._pose_medida = None
    tela.g._cart_jog(2, +1.0)
    assert tela.alvos == []
    assert 'no reading' in tela.g.status[-1]


def test_cliques_seguidos_de_jog_se_somam(tela):
    for _ in range(3):                      # mais rápidos do que o braço anda
        tela.g._cart_jog(2, +1.0)
        tela.passa(0.2)
    d = _tcp_mm(tela.alvos[-1]) - _tcp_mm(A)
    assert d == pytest.approx([0, 0, 3.0], abs=0.05)
    # Chegado o braço, o ruído da leitura não entra no próximo passo.
    chegou = tela.alvos[-1]
    tela.braco_em(chegou)
    tela.braco_em(chegou + 0.02)
    assert tela.sliders == pytest.approx(list(chegou), abs=1e-4)


def test_alvo_que_o_braco_nao_cumpre_e_largado(tela):
    tela.g._set_joint('joint1', 130.0)
    tela.passa(8.0)                          # MovJ recusado: ele nem se moveu
    assert tela.sliders == pytest.approx(A, abs=1e-3)


def test_em_mirror_os_sliders_mostram_o_braco_real(tela):
    tela.conecta(_com_j1(45.0))              # o simulador segue em 90°
    tela.passa()
    assert tela.sliders[0] == pytest.approx(45.0, abs=1e-3)
    assert 'REAL ARM' in tela.g._arm_target_lbl.cget('text')
    # Sem leitura fresca, ninguém inventa pose.
    tela.g._real_driver._pose_medida = (np.radians(A), tela.relogio[0] - 2.0)
    tela.g._manual_tick()
    assert tela.sliders[0] == pytest.approx(45.0, abs=1e-3)
    assert tela.g._tcp_lbls[0].cget('text') == '—'


@pytest.mark.parametrize('espelha, depois', [(True, 120.0), (False, 90.0)])
def test_arrasto_3d(tela, espelha, depois):
    """Espelhado, o alvo dele é do braço real e vale até a chegada: um jog a
    meio caminho o faria voltar. Só na simulação, não é."""
    tela.conecta(A)
    tela.g._manip_mirror_on, tela.g._manip_active = espelha, True
    tela.g._set_sliders(_com_j1(120.0))
    tela.passa(0.5)
    assert tela.sliders[0] == 120.0
    tela.g._manip_active = False
    tela.passa(0.5)
    assert tela.sliders[0] == pytest.approx(depois, abs=1e-3)


# ── 2. Um gesto, um comando ───────────────────────────────────────────

def test_campo_so_vale_com_enter(tela):
    campo = tela.campo()
    for texto in ('1', '10', '100'):
        campo._txt.set(texto)
        tela.passa()
    assert not tela.alvos, 'cada tecla era um comando'
    assert campo.get() == '100', 'o tick apagou o que estava sendo digitado'
    campo._enter(None)
    assert [a[0] for a in tela.alvos] == pytest.approx([100.0])


@pytest.mark.parametrize('texto, alvo, aviso', [
    ('100,5', 100.5, ''),
    ('200', None, 'outside'),
    ('nan', None, 'outside'),
    ('abc', None, 'not an angle'),
    ('', None, 'not an angle'),
])
def test_o_que_o_campo_aceita(tela, texto, alvo, aviso):
    campo = tela.campo()
    campo._txt.set(texto)
    campo._enter(None)
    assert [a[0] for a in tela.alvos] == ([] if alvo is None else [
        pytest.approx(alvo)])
    assert campo.get() == f'{90.0 if alvo is None else alvo:.2f}'
    assert not aviso or aviso in tela.g.status[-1]


def test_slider_manda_so_ao_soltar(tela):
    tela.g._slider_press(None)
    for v in range(91, 111):
        tela.g.arm_sliders['joint1'].set(v)
        tela.passa()
    assert not tela.alvos, 'cada ponto do arrasto virava um MovJ na fila'
    assert tela.sliders[0] == 110.0, 'o tick tirou o slider da mão do operador'
    tela.g._slider_release(None)
    assert [a[0] for a in tela.alvos] == pytest.approx([110.0])
    tela.g._slider_press(None)
    tela.g._slider_release(None)
    assert len(tela.alvos) == 1, 'clicar sem mover não é um comando'


@pytest.mark.parametrize('estado, motivo', [
    ({'_latest_phase': 'DESCENDING'}, 'DESCENDING'),
    ({'_starting_palpation': True}, 'starting'),
    ({'_estop_latched': True}, 'E-STOP'),
    ({'_exec_movement_id': 1}, 'motion running'),
])
def test_bloqueado_diz_por_que_e_nada_se_move(tela, estado, motivo):
    tela.g.__dict__.update(estado)

    def arrasta():
        tela.g._slider_press(None)
        tela.g.arm_sliders['joint1'].set(110.0)
        tela.g._slider_release(None)
    for gesto in (arrasta, lambda: tela.g._set_joint('joint1', 91.0),
                  lambda: tela.g._cart_jog(2, +1.0)):
        tela.g.status.clear()
        gesto()
        assert motivo in tela.g.status[-1]
        assert tela.sliders == pytest.approx(A, abs=1e-3)
    assert not tela.alvos


def test_ir_para_uma_pose_salva(tela):
    tela.g._poses = [{'id': 1, 'name': 'cima', 'q_deg': _com_j1(60.0)}]
    tela.g._poses_lbx = SimpleNamespace(curselection=lambda: ())
    tela.g._goto_selected_pose()
    assert not tela.alvos and 'Select a pose' in tela.g.status[-1]
    tela.g._poses_lbx = SimpleNamespace(curselection=lambda: (0,))
    tela.g._goto_selected_pose()
    assert tela.alvos[-1] == pytest.approx(_com_j1(60.0))
    assert 'cima' in tela.g.status[-1]


# ── 3. Stop vale para tudo o que move o braço ─────────────────────────

def test_stop_cala_quem_manda_pontos_sem_parar(tela):
    g = tela.g
    tela.conecta(A)
    movj = []
    g._imu_tracking = g._imu_mirror_on = True
    g._imu_stop_tracking = lambda _msg: setattr(g, '_imu_tracking', False)
    g._manip_active = g._manip_mirror_on = True
    g._manip_release_after = None
    g._manip_view = SimpleNamespace(
        abort_drag=lambda: g._manip_on_drag_change(False))
    g._set_sliders(_com_j1(95.0))
    g._cam_mirror_var = tk.BooleanVar(g.root, value=True)
    g._publish_arm_q(np.radians(_com_j1(95.0)), 0.1)
    assert g._mirror_timer is not None, 'o arrasto não chegaria ao CR10'
    g._mirror_movj_debounced = movj.append
    g._on_stop_palpation()
    assert g._mirror_timer is None, 'o MovJ do arrasto sairia depois do Stop'
    assert g._real_driver.paradas == 1
    assert not g._imu_tracking and not g._cam_mirror_var.get()
    tela.passa()
    assert tela.sliders == pytest.approx(A, abs=1e-3), 'alvo abandonado'
    assert not movj, 'o braço andaria depois do Stop'
    g._cart_jog(2, +1.0)
    assert movj, 'o jog seguinte não chegaria ao braço'


def test_stop_segura_o_simulador_onde_ele_esta(tela):
    tela.g._set_joint('joint1', 130.0)
    tela.braco_em(_com_j1(100.0))
    tela.g._on_stop_palpation()
    assert tela.alvos[-1] == pytest.approx(_com_j1(100.0))


def test_stop_na_palpacao_deixa_o_recuo_com_o_explorer(tela):
    tela.conecta(A)
    tela.g._latest_phase = 'HOLD'
    tela.g._on_stop_palpation()
    assert tela.g._mirror_follow_until == 0.0 and not tela.alvos


# ── 4. Gravar por cima da Home pede dois cliques ──────────────────────

def test_gravar_a_home_pede_dois_cliques(raiz):              # noqa: F811
    gravou, prazo = [], []
    b = tk.Button(raiz, text='Save')
    b.after = lambda _ms, fn: prazo.append(fn) or 'id'
    b.after_cancel = lambda _id: None
    confirm_twice(b, 'Again?', lambda: gravou.append(1))
    b.invoke()
    assert not gravou and b.cget('text') == 'Again?'
    prazo[-1]()                                              # passaram 3 s
    assert b.cget('text') == 'Save'
    b.invoke()
    assert not gravou, 'o primeiro clique de novo só avisa'
    b.invoke()
    assert gravou == [1] and b.cget('text') == 'Save'
