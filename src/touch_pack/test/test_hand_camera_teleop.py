"""Testes do touch_pack.hand_camera_teleop — o núcleo puro que lê a mão nos
landmarks: flexão 0–1 dos dedos e giro da palma. Não toca cv2/mediapipe.

A mão sintética é 3D, em pixels e nos eixos da imagem espelhada (x para a
direita, y para baixo, z para longe da câmera): palma plana de frente e dedos
que dobram para a câmera. `t=0` é o dedo estendido; `t=1`, o punho fechado.
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from touch_pack.hand_camera_teleop import (
    JOINTS, HandCameraTeleop, curls_from_landmarks, palm_angles_deg,
    _angle_deg, _lerp01,
)

_LONGOS = ('Index', 'Middle', 'Ring', 'Little')


def _gira(eixo, graus):
    x, y, z = np.asarray(eixo, float) / np.linalg.norm(eixo)
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    t = math.radians(graus)
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def _hand(t_long=0.0, t_thumb=0.0, opos=0.0, giro=0.0, esquerda=False):
    """Os 21 landmarks. `opos` leva o polegar de ao lado da palma (0) para
    cruzado na frente dela (1); `giro` vira o punho, em graus."""
    lm = np.zeros((21, 3))
    for base, x, y in ((5, -28, -125), (9, 0, -130), (13, 26, -122),
                       (17, 50, -108)):
        p, d = np.array([x, y, 0.0]), np.array([0.0, -1.0, 0.0])
        lm[base] = p
        for k, L in enumerate((46, 30, 24)):
            d = _gira((1, 0, 0), 75 * t_long) @ d      # para a câmera
            lm[base + k + 1] = p = p + L * d
    # Polegar: sai do lado do indicador e dá a volta no eixo dos dedos.
    R = _gira((0, 1, 0), -110 * opos)
    p, d = R @ np.array([-20.0, -25.0, 0.0]), R @ np.array([-0.6, -0.8, 0.0])
    lm[1] = p
    for k, L in enumerate((38, 32, 26)):
        lm[k + 2] = p = p + L * d
        d = _gira(R @ np.array([0.0, 0.0, 1.0]), 55 * t_thumb) @ d
    lm = lm @ _gira((0, 1, 0), giro).T
    if esquerda:
        lm = lm * (-1.0, 1.0, 1.0)
    return lm + (320.0, 400.0, 0.0)


def _mediapipe(lm):
    """O que o MediaPipe diz dessa mão: a profundidade encolhida, e o nó do
    indicador mais longe do que está (medido em fotos do FreiHAND)."""
    lm = lm * (1.0, 1.0, 0.45)
    lm[5, 2] += 0.07 * np.linalg.norm(lm[9, :2] - lm[0, :2])
    return lm


# ── helpers geométricos ───────────────────────────────────────────────

def test_angle_deg_straight_and_right():
    a = np.array([0.0, 1.0])
    b = np.array([0.0, 0.0])
    c = np.array([0.0, -1.0])
    assert _angle_deg(a, b, c) == pytest.approx(180.0, abs=1e-6)
    c2 = np.array([1.0, 0.0])
    assert _angle_deg(a, b, c2) == pytest.approx(90.0, abs=1e-6)


def test_lerp01_saturates():
    assert _lerp01(200, 178, 55) == 0.0
    assert _lerp01(20, 178, 55) == 1.0
    assert _lerp01(116.5, 178, 55) == pytest.approx(0.5, abs=0.02)


# ── mapeamento ───────────────────────────────────────────────────────

def test_returns_all_six_joints_in_unit_range():
    curls = curls_from_landmarks(_hand(0.3, 0.3))
    assert set(curls) == set(JOINTS)
    assert all(0.0 <= v <= 1.0 for v in curls.values())


def test_open_hand_curls_near_zero():
    curls = curls_from_landmarks(_hand(t_long=0.0, t_thumb=0.0))
    for j in ('Index', 'Middle', 'Ring', 'Little'):
        assert curls[j] < 0.15, (j, curls[j])


def test_fist_curls_near_one():
    curls = curls_from_landmarks(_hand(t_long=1.0, t_thumb=1.0))
    for j in ('Index', 'Middle', 'Ring', 'Little'):
        assert curls[j] > 0.8, (j, curls[j])


def test_curl_is_monotonic_in_bend():
    prev = -1.0
    for t in (0.0, 0.25, 0.5, 0.75, 1.0):
        c = curls_from_landmarks(_hand(t_long=t, t_thumb=t))['Middle']
        assert c >= prev - 1e-9, (t, c, prev)
        prev = c


def test_thumb_closes_when_bent():
    open_c = curls_from_landmarks(_hand(t_thumb=0.0))['Thumb']
    closed_c = curls_from_landmarks(_hand(t_thumb=1.0))['Thumb']
    assert closed_c > open_c + 0.2


def test_rotate_e_o_polegar_indo_para_a_frente_da_palma():
    lido = [curls_from_landmarks(_hand(opos=o))['Rotate']
            for o in (0.0, 0.25, 0.5, 0.75, 1.0)]
    assert lido[0] == 0.0 and lido[-1] == 1.0
    assert lido == sorted(lido)


@pytest.mark.parametrize('esquerda', [False, True], ids=['direita', 'esquerda'])
@pytest.mark.parametrize('t', [0.0, 0.5, 1.0])
def test_girar_o_punho_nao_mexe_os_dedos(t, esquerda):
    """No plano da imagem, um punho fechado ia de 0,96 a 0,02 só de virar."""
    de_frente = curls_from_landmarks(_hand(t, t, t, 0.0, esquerda))
    for giro in (-80, -40, 40, 80, 150):
        lido = curls_from_landmarks(_hand(t, t, t, giro, esquerda))
        assert lido == pytest.approx(de_frente, abs=1e-6), giro


# ── para onde a mão aponta → joint4 a joint6 ─────────────────────────

@pytest.mark.parametrize('esquerda', [False, True], ids=['direita', 'esquerda'])
@pytest.mark.parametrize('t', [0.0, 1.0], ids=['aberta', 'fechada'])
def test_inclinacao_da_mao(t, esquerda):
    def lido(R):
        m = _hand(t, t, t, 30.0, esquerda) @ R.T
        return np.array(palm_angles_deg(_mediapipe(m)))

    zero = lido(np.eye(3))
    assert zero[:2] == pytest.approx([0.0, 0.0], abs=0.1)
    for g in (-60, -45, -10, 10, 45, 60):
        # Imagem: +z afasta da câmera; girar em x traz os dedos (−y) para ela.
        assert lido(_gira((1, 0, 0), g)) - zero == pytest.approx(
            [g, 0.0, 0.0], abs=1.0)
        # Para o lado é só no plano da imagem: sem erro de profundidade.
        assert lido(_gira((0, 0, 1), g)) - zero == pytest.approx(
            [0.0, g, 0.0], abs=1e-6)


# ── giro da palma → joint6 ───────────────────────────────────────────

@pytest.mark.parametrize('esquerda', [False, True], ids=['direita', 'esquerda'])
def test_giro_no_sentido_de_joint6(esquerda):
    """Positivo é o lado direito da mão vindo para a câmera: o anti-horário
    visto de cima, e joint6 gira assim com os dedos para cima."""
    def lido(g):
        return palm_angles_deg(
            _mediapipe(_hand(0.2, 0.2, 0.2, g, esquerda)))[2]

    v = _hand(giro=20.0, esquerda=esquerda)
    lado_direito = max(v[5], v[17], key=lambda p: p[0])
    sinal = 1.0 if lado_direito[2] < 0 else -1.0
    for g in (-160, -90, -70, -20, 20, 70, 90, 160):
        d = (lido(g) - lido(0) + 180.0) % 360.0 - 180.0
        assert d == pytest.approx(sinal * g, abs=1.0)


# ── o que sai para a GUI ─────────────────────────────────────────────

def test_mao_parada_nao_manda_nada_e_so_o_dedo_que_mexeu_muda():
    saiu = []
    cam = HandCameraTeleop(saiu.append)
    base = dict.fromkeys(JOINTS, 0.5)
    cam._maybe_emit(base)
    for ruido in (0.01, -0.015, 0.019):
        cam._maybe_emit({k: 0.5 + ruido for k in JOINTS})
    assert saiu == [base]
    cam._maybe_emit({**{k: 0.51 for k in JOINTS}, 'Index': 0.6})
    assert saiu[1:] == [{**base, 'Index': 0.6}]


def test_a_palma_some_junto_com_a_mao():
    """É por `palm` que o braço sabe que a câmera perdeu a mão."""
    def quadro(pts):
        lm = None if pts is None else [SimpleNamespace(landmark=[
            SimpleNamespace(x=x / 640, y=y / 480, z=z / 640)
            for x, y, z in pts])]
        return SimpleNamespace(
            multi_hand_landmarks=lm, multi_handedness=[SimpleNamespace(
                classification=[SimpleNamespace(label='Left')])])

    fila = [quadro(_hand(giro=30.0)), quadro(None)]
    lidos = []
    cam = HandCameraTeleop(lambda _c: None, show_window=False)
    img = np.zeros((480, 640, 3), np.uint8)
    cam._cv2 = SimpleNamespace(flip=lambda f, _c: f, cvtColor=lambda f, _c: f,
                               COLOR_BGR2RGB=0)

    def le():
        lidos.append(cam.palm)
        if not fila:
            cam._stop.set()
        return True, img.copy()

    cam._cap = SimpleNamespace(read=le, release=lambda: None)
    cam._hands = SimpleNamespace(close=lambda: None, process=lambda _f: (
        fila.pop(0) if fila else quadro(None)))
    cam._loop()
    assert cam.error is None
    antes, vendo, perdeu = lidos
    assert antes is None and perdeu is None
    x, y, *angulos, direita, _t = vendo
    centro = _hand(giro=30.0)[[0, 5, 9, 13, 17]].mean(axis=0)
    assert (x, y) == pytest.approx(((centro[0] - 320) / 480,
                                    (240 - centro[1]) / 480))
    assert angulos == pytest.approx(palm_angles_deg(_hand(giro=30.0)))
    assert direita == -1.0
