"""Mão e braço pela câmera, na GUI: quem pode mover o braço, quando ele para,
e o que chega ao CR10 e à mão COVVI.

O nome começa com `m` pelo motivo que está em test_jog_cartesiano.py.
"""
import math
import time
import tkinter as tk
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')

from test_jog_cartesiano import _tk_root, raiz              # noqa: E402,F401
from test_manual_braco import _CR10                         # noqa: E402
from test_salto_para_zeros import _gui, _LacoGUI, _Robo      # noqa: E402
from touch_pack.constants import ARM_JOINTS, HAND_JOINTS     # noqa: E402
from touch_pack.kinematics import (                          # noqa: E402
    T_HAND_ATTACH, forward_kinematics,
)

HOME = np.radians([94.14, 5.9, -121.83, 25.92, -91.01, 14.5])
DT = 0.033


class _Relogio:
    """time.monotonic e root.after nas mãos do teste."""

    def __init__(self):
        self.t, self.fila, self.n = 1000.0, {}, 0

    def after(self, ms, fn, *a):
        self.n += 1
        self.fila[str(self.n)] = (self.t + ms / 1e3, fn, a)
        return str(self.n)

    def passa(self, s, cada=None):
        fim = self.t + s
        while self.t < fim - 1e-9:
            self.t += 0.001
            if cada is not None:
                cada()
            for k, (quando, fn, a) in list(self.fila.items()):
                if quando <= self.t and self.fila.pop(k, None):
                    fn(*a)


class _Camera:
    """A GUI de verdade com a janela da câmera aberta e uma palma no vídeo."""

    def __init__(self, raiz, relogio):
        self.r = relogio
        raiz.after, raiz.after_cancel = relogio.after, (
            lambda k: relogio.fila.pop(k, None))
        self.g = g = _gui(
            root=raiz, _robot_mode='SIM_ONLY', _end_effector='hand',
            _latest_joint_rad=list(HOME), _imu_mirror_on=False,
            _manip_mirror_on=False, _follow_last_q=None,
            _manip_release_after=None,
            arm_sliders={j: tk.DoubleVar(raiz, value=math.degrees(v))
                         for j, v in zip(ARM_JOINTS, HOME)},
            _cam_mirror_var=tk.BooleanVar(raiz, value=False),
            _cam_teleop=SimpleNamespace(palm=None, box=None, stop=lambda: None),
            _cam_teleop_after=None, _cam_preview_after=None,
            _hand_mirror_active=False)
        g._cam_win = tk.Frame(raiz)
        g._build_cam_arm_panel(g._cam_win)
        self.movj = []
        g._mirror_movj_debounced = self.movj.append
        self.mao = None

    def conecta(self, q_rad=HOME):
        self.g._real_driver, self.g._robot_connected = (
            _CR10(np.degrees(q_rad)), True)
        self.g._robot_mode = 'MIRROR'

    def passa(self, s):
        def cada():
            if self.mao is not None:
                self.g._cam_teleop.palm = (*self.mao, self.r.t)
            drv = self.g._real_driver
            if drv is not None:                       # o feedback não para
                drv.em(np.degrees(drv._pose_medida[0]))
        self.r.passa(s, cada)

    def simulador_chega(self):
        """O simulador cumpre o último ponto publicado."""
        msg = self.g._arm_pub.msgs[-1]
        self.g._latest_joint_rad = list(msg.points[-1].positions)

    def liga_e_pega(self):
        self.g._toggle_cam_arm()
        self.mao = (0.0,) * 5 + (1.0,)
        if self.g._cam_arm.driver is not None:
            self.simulador_chega()
        self.passa(1.4)
        assert self.g._cam_arm.following, self.g.status
        return self.g._cam_arm

    def mao_vai(self, x, y, s=2.0):
        """A palma anda até (x, y), em alturas de vídeo."""
        x0, y0, *resto = self.mao
        for k in np.linspace(0, 1, 12)[1:]:
            self.mao = (x0 + (x - x0) * k, y0 + (y - y0) * k, *resto)
            self.passa(0.05)
        self.passa(s)

    @property
    def aviso(self):
        return self.g._cam_arm_lbl.cget('text')


@pytest.fixture
def cam(raiz, monkeypatch):                                  # noqa: F811
    r = _Relogio()
    monkeypatch.setattr(time, 'monotonic', lambda: r.t)
    return _Camera(raiz, r)


def _alto_mm(q):
    return forward_kinematics(np.asarray(q), T_end=T_HAND_ATTACH)[2, 3] * 1e3


# ── 1. O braço acompanha a mão, só no simulador se não pedirem mais ───

def test_o_braco_nasce_parado_e_sobe_com_a_mao(cam):
    g = cam.g
    cam.mao = (0.0,) * 5 + (1.0,)
    cam.passa(2.0)
    assert not g._arm_pub.msgs, 'a câmera moveu o braço sem ser ligada nele'
    cam.liga_e_pega()
    assert 'simulation only' in cam.aviso
    cam.mao_vai(0.0, 0.11)                             # meia caixa: 2,5 cm
    subiu = _alto_mm(g._arm_pub.msgs[-1].points[-1].positions) - _alto_mm(HOME)
    assert subiu == pytest.approx(25.0, abs=1.6)
    assert g._cam_teleop.box['following']


def test_tombar_a_mao_para_o_lado_dobra_joint5(cam):
    """Com joint5 perto do fim, um dos lados não dá: a janela diz."""
    q0 = np.radians([94, 6, -122, 26, -120, 14])
    cam.g._latest_joint_rad = list(q0)
    cam.liga_e_pega()
    dobrou, avisos = {}, {}
    for lado in (*range(0, 41, 4), *range(40, -41, -4)):
        cam.mao = (0.0, 0.0, 0.0, lado, 0.0, 1.0)
        cam.passa(0.3)
        q = (cam.g._arm_pub.msgs[-1].points[-1].positions
             if cam.g._arm_pub.msgs else q0)
        d = np.degrees(np.abs(np.asarray(q) - q0))
        assert np.delete(d, 4) == pytest.approx(np.zeros(5), abs=0.1)
        dobrou[lado], avisos[lado] = d[4], cam.aviso
    bom, ruim = sorted((40, -40), key=dobrou.get, reverse=True)
    assert dobrou[bom] == pytest.approx(38.5, abs=0.5)        # folga: 1,5°
    assert 'Following your hand' in avisos[bom]
    assert dobrou[ruim] < 20.0 and 'cannot go further' in avisos[ruim]


def test_com_o_robo_ligado_mas_sem_real_so_o_simulador_anda(cam):
    cam.conecta()
    arm = cam.liga_e_pega()
    assert arm.driver is None and not arm.real
    cam.mao_vai(0.0, 0.11)
    cam.simulador_chega()
    assert not cam.movj


# ── 2. Um braço, um dono ──────────────────────────────────────────────

def test_com_a_camera_no_braco_ninguem_mais_o_move(cam):
    g = cam.g
    g._cam_mirror_var.set(True)
    cam.conecta()
    cam.liga_e_pega()
    g.jog_step_mm, g.jog_frame_var = (tk.DoubleVar(g.root, value=1.0),
                                      tk.StringVar(g.root, value='base'))
    n = len(g._arm_pub.msgs)
    g._cart_jog(2, 1.0)
    g._set_joint('joint1', 130.0)
    g._apply_arm_home()
    g._start_movement(1)
    assert len(g._arm_pub.msgs) == n and g._exec_thread is None
    recusas = [s for s in g.status if 'the camera is moving the arm' in s]
    assert len(recusas) == 4, g.status
    assert 'the camera is moving the arm' in g._manip_gate_reason()
    assert 'the camera is moving the arm' in g._imu_block_reason()
    assert not cam.movj


@pytest.mark.parametrize('dono,motivo', [
    (dict(_estop_latched=True), 'E-STOP'),
    (dict(_drag_enabled=True), 'drag teach'),
    (dict(_exec_movement_id=3), 'motion running'),
    (dict(_imu_tracking=True), 'IMU'),
    (dict(_latest_joint_rad=None), 'no reading'),
], ids=lambda v: v if isinstance(v, str) else '')
def test_nao_liga_com_outro_dono(cam, dono, motivo):
    cam.g.__dict__.update(dono)
    cam.g._toggle_cam_arm()
    assert cam.g._cam_arm is None and motivo in cam.aviso


def test_outro_dono_no_meio_tira_o_braco_da_camera(cam):
    cam.liga_e_pega()
    cam.g._drag_enabled = True
    cam.passa(0.05)
    assert cam.g._cam_arm is None and 'drag teach' in cam.aviso


# ── 3. Parar ──────────────────────────────────────────────────────────

@pytest.mark.parametrize('como', ['stop', 'estop', 'alarme', 'janela'])
def test_parar_solta_o_braco_na_hora(cam, como):
    g = cam.g
    g._cam_mirror_var.set(True)
    cam.conecta()
    g._real_driver.emergency_stop = lambda _chave: True
    cam.liga_e_pega()
    cam.mao_vai(0.05, 0.05, s=0.0)
    {'stop': g._on_stop_palpation, 'estop': g._estop,
     'alarme': lambda: g._on_controller_alarm(cam.r.t, True),
     'janela': lambda: g._stop_camera_control('off')}[como]()
    assert g._cam_arm is None
    cam.simulador_chega()
    assert not cam.movj, 'o eco do último ponto virou MovJ'
    n = len(g._arm_pub.msgs)
    cam.mao = None if como == 'janela' else (0.1, 0.1, 0, 0, 0, 1.0)
    cam.passa(1.0)
    assert len(g._arm_pub.msgs) == n
    if como != 'janela':
        assert not g._cam_mirror_var.get()
        assert g._cam_teleop.box is None and 'Stopped' in cam.aviso


# ── 4. O CR10 ─────────────────────────────────────────────────────────

def test_o_cr10_so_entra_com_o_simulador_na_pose_dele(cam):
    g = cam.g
    g._cam_mirror_var.set(True)
    cam.conecta(HOME + np.radians([4.0, 0, 0, 0, 0, 0]))
    g._toggle_cam_arm()
    cam.mao = (0.0,) * 5 + (1.0,)
    cam.passa(2.0)
    arm = g._cam_arm
    assert not arm.real and not arm.following and 'Lining up' in cam.aviso
    assert arm.q0 == pytest.approx(HOME + np.radians([4.0, 0, 0, 0, 0, 0]))
    cam.simulador_chega()                      # publicada: a pose do CR10
    cam.passa(1.5)
    assert arm.real and arm.following and 'REAL ARM' in cam.aviso


def test_marcar_real_no_meio_pede_o_circulo_de_novo(cam):
    g = cam.g
    cam.conecta()
    cam.liga_e_pega()
    cam.mao_vai(0.0, 0.11)
    cam.simulador_chega()
    g._cam_mirror_var.set(True)
    cam.passa(0.05)
    arm = g._cam_arm
    assert arm.driver is g._real_driver and not arm.following
    assert arm.q0 == pytest.approx(HOME), 'a caixa parte de onde está o CR10'
    n = len(g._arm_pub.msgs)
    cam.simulador_chega()
    cam.passa(3.0)                             # a mão segue fora do círculo
    assert arm.real and len(g._arm_pub.msgs) == n


def test_trocar_a_faixa_centra_a_caixa_no_braco(cam):
    cam.liga_e_pega()
    cam.mao_vai(0.0, 0.11)
    cam.simulador_chega()
    aqui = list(cam.g._latest_joint_rad)
    cam.g._cam_arm_vars[0].set(3)
    assert cam.g._cam_range_cm == 3 and not cam.g._cam_arm.following
    assert cam.g._cam_arm.q0 == pytest.approx(aqui)


def test_faixa_que_nao_cabe_diz_por_que(cam):
    cam.g._latest_joint_rad = list(np.radians([94, 6, -122, 26, -5, 14]))
    cam.g._toggle_cam_arm()
    assert cam.g._cam_arm is None and 'joint4 would turn' in cam.aviso


class _LacoCamera(_LacoGUI):
    def __init__(self, robo, arm):
        super().__init__(robo)
        self.g._cam_arm = arm
        self.g._cam_arm_off = lambda msg, _cor: (
            self.g.status.append(msg), setattr(self.g, '_cam_arm', None))


@pytest.mark.parametrize('real', [False, True])
def test_servoj_segue_a_camera_so_com_o_cr10_nela(real):
    robo = _Robo(HOME)
    with _LacoCamera(robo, SimpleNamespace(real=real)) as laco:
        for k in range(1, 11):
            alvo = HOME + np.radians([0.1 * k, 0, 0, 0, 0, 0])
            robo.mede(alvo)
            laco.estado('IDLE', alvo)
            time.sleep(0.02)
        assert len(robo.servoj) == (0 if not real else pytest.approx(10, abs=2))
        laco.g._cam_arm = None                             # Stop
        time.sleep(0.02)
        n = len(robo.servoj)
        laco.estado('IDLE', HOME)
        time.sleep(0.05)
        assert len(robo.servoj) == n
    robo.close()


def test_simulador_longe_do_cr10_solta_o_braco():
    robo = _Robo(HOME)
    with _LacoCamera(robo, SimpleNamespace(real=True)) as laco:
        robo.mede(HOME)
        laco.estado('IDLE', HOME + np.radians([9.0, 0, 0, 0, 0, 0]))
        time.sleep(0.1)
        assert not robo.servoj and laco.g._cam_arm is None
        assert not laco.stops, 'não há run para parar'
        assert '9° away from the arm' in laco.g.status[-1]
    robo.close()


def _gira(laco, robo, atraso_s, s=0.6):
    """Joint6 do simulador a 90°/s, e o CR10 `atraso_s` atrás dela."""
    def alvo(t):
        return HOME + np.radians([0, 0, 0, 0, 0, 90.0 * max(0.0, t)])

    t0 = time.monotonic()
    while (t := time.monotonic() - t0) < s and laco.g._cam_arm is not None:
        robo.mede(alvo(t - atraso_s))
        laco.estado('IDLE', alvo(t))
        time.sleep(0.004)
    return np.degrees(alvo(t) - HOME)[5]


def test_o_cr10_vem_atras_do_punho_sem_soltar():
    """A 90°/s, 0,2 s de atraso são 18°: mais que os 5° da palpação. E se um
    envio demora 70 ms, o alvo seguinte está a mais de 5° do anterior."""
    robo = _Robo(HOME)
    manda = robo.servo_j
    robo.servo_j = lambda q: (manda(q),
                              time.sleep(0.07 * (len(robo.servoj) == 5)))
    with _LacoCamera(robo, SimpleNamespace(real=True)) as laco:
        foi = _gira(laco, robo, 0.2)
        assert laco.g._cam_arm is not None, laco.g.status
        assert np.degrees(robo.servoj[-1] - HOME)[5] > foi - 5.0
    robo.close()


def test_cr10_que_nao_segue_solta_o_braco():
    robo = _Robo(HOME)
    with _LacoCamera(robo, SimpleNamespace(real=True)) as laco:
        _gira(laco, robo, math.inf)
        assert laco.g._cam_arm is None
        assert 'away from the arm' in laco.g.status[-1]
        assert np.degrees(robo.servoj[-1] - HOME)[5] < 36.0
    robo.close()


def test_salto_no_meio_do_giro_nao_chega_ao_cr10():
    robo = _Robo(HOME)
    with _LacoCamera(robo, SimpleNamespace(real=True)) as laco:
        _gira(laco, robo, 0.2, s=0.3)
        n = len(robo.servoj)
        laco.estado('IDLE', np.zeros(6))
        time.sleep(0.05)
        assert len(robo.servoj) == n and laco.g._cam_arm is None
    robo.close()


# ── 5. A mão COVVI ────────────────────────────────────────────────────

class _Mao:
    """A mão real, só o serviço SetDigitPosn."""

    def __init__(self, cam):
        self.cam, self.pedidos = cam, []
        cam.g.__dict__.update(
            _eci_enabled=True, _cli_eci_posn=self, _cli_eci_grip=None,
            _eci_srv=SimpleNamespace(SetDigitPosn=SimpleNamespace(
                Request=SimpleNamespace)),
            _eci_msg=SimpleNamespace(Speed=SimpleNamespace),
            hand_sliders={j: tk.DoubleVar(cam.g.root) for j in HAND_JOINTS},
            _hand_pub=type(cam.g._arm_pub)())

    def service_is_ready(self):
        return True

    def call_async(self, req):
        self.pedidos.append((self.cam.r.t, req.index, req.speed.value))


def _fecha_a_mao(cam, s=1.0):
    n = round(s / DT)
    for k in range(n):
        cam.g._apply_camera_curl(dict.fromkeys(HAND_JOINTS, (k + 1) / n))
        cam.passa(DT)


def test_a_mao_real_acompanha_enquanto_os_dedos_andam(cam):
    """Recomeçando a espera de 60 ms a cada quadro, ela só andava depois."""
    mao = _Mao(cam)
    cam.g._cam_mirror_var.set(True)
    _fecha_a_mao(cam)
    t, index, vel = zip(*mao.pedidos)
    assert 10 <= len(t) <= 17 and np.diff(t).min() > 0.055
    assert list(index) == sorted(index) and set(vel) == {50}
    cam.passa(0.1)
    fechada = mao.pedidos[-1][1]
    cam.g._cam_teleop = None                       # pelos sliders, como antes
    cam.g._publish_hand_from_sliders()
    cam.passa(0.1)
    assert mao.pedidos[-1][1:] == (fechada, 15)


def test_a_mao_simulada_nao_espera_o_slider_de_velocidade(cam):
    _Mao(cam)
    _fecha_a_mao(cam, 0.1)
    d = cam.g._hand_pub.msgs[-1].points[0].time_from_start
    assert d.sec + d.nanosec * 1e-9 == pytest.approx(0.1)


def test_estop_abre_a_mao_e_a_camera_nao_fecha_de_novo(cam):
    mao = _Mao(cam)
    cam.g._cam_mirror_var.set(True)
    _fecha_a_mao(cam, 0.3)
    cam.g._estop()
    n = len(mao.pedidos)
    _fecha_a_mao(cam, 0.5)
    assert len(mao.pedidos) == n
