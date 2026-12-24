"""O braço pela câmera: só anda depois de pego, e nunca para fora da caixa.

A entrada é o que a câmera diz da mão, inclusive o que ela diz errado: mão que
some, que salta de lugar, que treme. O que se confere é o movimento da mão do
robô, não as juntas.
"""
import math

import numpy as np
import pytest

from touch_pack.camera_arm import (
    CURSO, HAND_GAP_M, JOINT_DEG_S, MAX_ERR_M, RANGES_CM, SPEED_M_S,
    CameraArm, hand_gap_m,
)
from touch_pack.kinematics import T_HAND_ATTACH, forward_kinematics

# A Home da mão, de dedos para cima.
HOME = np.radians([94.14, 5.9, -121.83, 25.92, -91.01, 14.5])
DT = 1.0 / 30.0


def _T(q):
    return forward_kinematics(q, T_end=T_HAND_ATTACH)


class _Braco:
    def __init__(self, faixa_cm=5, q0=HOME, **k):
        self.a = CameraArm(q0, T_HAND_ATTACH, faixa_cm / 100.0, **k)
        self.qs = [self.a.q]

    def mao(self, x=0.0, y=0.0, giro=0.0, s=1.0, frente=0.0, lado=0.0):
        for _ in range(round(s / DT)):
            self.a.update((x, y, frente, lado, giro), DT)
            self.qs.append(self.a.q)
        return self

    def sem_mao(self, s):
        for _ in range(round(s / DT)):
            self.a.update(None, DT)
            self.qs.append(self.a.q)
        return self

    def pega(self, giro=0.0):
        self.mao(0.0, 0.0, giro, 1.1)
        assert self.a.following
        return self

    def andou(self):
        """Deslocamento da mão do robô desde o início: (direita, cima), mm."""
        p0, p = _T(self.qs[0])[:3, 3], _T(self.a.q)[:3, 3]
        dx, dy, dz = (p - p0) * 1e3
        return np.array([math.copysign(math.hypot(dx, dy),
                                       dx * p0[1] - dy * p0[0]), dz])


# ── 1. Só anda depois de pego ─────────────────────────────────────────

def test_nada_se_move_ate_a_palma_esperar_no_circulo():
    b = _Braco().mao(0.8, 0.8, s=3.0)                      # fora do círculo
    b.mao(0.0, 0.0, s=0.9).mao(0.8, 0.0, s=2.0)            # passou por ele
    assert not b.a.following
    assert all((q == b.qs[0]).all() for q in b.qs)


@pytest.mark.parametrize('giro', [0.0, 178.0, -95.0])
def test_pegar_nao_da_tranco(giro):
    """O giro lido é qualquer um (muda 180° da mão direita para a esquerda)."""
    b = _Braco().pega(giro).mao(0.0, 0.0, giro, 2.0)
    assert np.degrees(b.a.q - HOME) == pytest.approx(np.zeros(6), abs=0.01)


# ── 2. Vai para onde a mão foi ────────────────────────────────────────

@pytest.mark.parametrize('faixa', [3, 5, 10])
def test_lados_e_altura(faixa):
    folga = 0.35 * faixa                               # PLAY, em mm
    b = _Braco(faixa).pega().mao(0.5, 0.0, s=1.0).mao(0.9, 0.0, s=4.0)
    assert b.andou() == pytest.approx([faixa * 9, 0.0], abs=folga)
    b.mao(0.6, 0.4, s=3.0).mao(0.2, 0.6, s=4.0)
    assert b.andou() == pytest.approx([faixa * 2, faixa * 6], abs=folga)
    assert _T(b.a.q)[:3, :3] == pytest.approx(_T(HOME)[:3, :3], abs=2e-3), \
        'a mão do robô inclinou'


def test_trocar_os_lados_so_troca_os_lados():
    b = _Braco(swap=True).pega().mao(0.4, 0.4, s=1.0).mao(0.8, 0.8, s=4.0)
    assert b.andou() == pytest.approx([-40.0, 40.0], abs=1.6)


def test_girar_o_punho_gira_joint6():
    b = _Braco().pega(170.0)
    for g in range(170, 212, 2):                    # passa por ±180 no caminho
        b.mao(0.0, 0.0, (g + 180) % 360 - 180, s=0.1)
    b.mao(0.0, 0.0, -150.0, s=3.0)
    d = np.degrees(b.a.q - HOME)
    assert d == pytest.approx([0, 0, 0, 0, 0, 40.0], abs=4.1)   # folga: 4°


@pytest.mark.parametrize('swap', [False, True], ids=['atrás', 'de frente'])
@pytest.mark.parametrize('q0,dedos,frente', [
    ([94, 6, -122, 26, -90, 14], (0, 0, 1), (1, 0, 0)),
    ([94, -20, -110, -50, -90, 14], (1, 0, 0), (0, 0, -1)),
    ([90, 20, -145.53, 35.53, 90, 0], (0, 0, -1), (-1, 0, 0)),
], ids=['em pé', 'deitada', 'para baixo'])
def test_a_mao_do_robo_aponta_para_onde_a_do_operador_apontou(
        q0, dedos, frente, swap):
    q0, sinal = np.radians(q0), -1.0 if swap else 1.0
    # A direita é para onde a mão do robô anda quando a do operador vai para
    # lá. Os vetores do teste: (longe da base, direita, cima).
    d = _T(_Braco(q0=q0).pega().mao(0.5, s=2.0).a.q)[:3, 3] - _T(q0)[:3, 3]
    d /= np.linalg.norm(d)
    eixos = np.array([[-d[1], d[0], 0], d, [0, 0, 1]])
    x, y = _T(q0)[:2, 3] / np.hypot(*_T(q0)[:2, 3])
    assert d @ [y, -x, 0] > 0.8 and eixos[0] @ [x, y, 0] > 0.8
    assert eixos @ _T(q0)[:3, 2] == pytest.approx(dedos, abs=0.01)
    s, c = math.sin(math.radians(26.0)), math.cos(math.radians(26.0))
    for mao, para in ((dict(frente=30.0), frente), (dict(lado=30.0), (0, 1, 0))):
        b = _Braco(q0=q0, swap=swap).pega().mao(**mao, s=4.0)
        # 30° menos a folga, nem um grau para outro lado.
        assert eixos @ _T(b.a.q)[:3, 2] == pytest.approx(
            c * np.array(dedos) + sinal * s * np.array(para), abs=0.01), mao
        assert _T(b.a.q)[:3, 3] == pytest.approx(_T(q0)[:3, 3], abs=1e-4), \
            'a palma saiu do lugar'


def _tombou(q):
    """Quantos graus os dedos do robô saíram de onde apontavam na Home."""
    return math.degrees(math.acos(min(1.0, _T(HOME)[:3, 2] @ _T(q)[:3, 2])))


def test_a_mao_nao_precisa_estar_em_pe_para_pegar():
    b = _Braco()
    b.mao(frente=20.0, lado=-15.0, giro=170.0, s=2.0)
    assert b.a.following and (b.a.q == HOME).all()
    b.mao(frente=20.0, lado=5.0, giro=170.0, s=3.0)
    assert _tombou(b.a.q) == pytest.approx(16.0, abs=0.1)       # folga: 4°


def test_faixa_zero_so_vira_a_mao():
    b = _Braco(0).pega()
    for x in np.linspace(0, 0.9, 20):
        b.mao(x, x, x * 40, s=0.1, frente=x * 20, lado=x * 30)
    b.mao(0.9, 0.9, 36.0, s=3.0, frente=18.0, lado=27.0)
    assert b.a.x == pytest.approx([0, 0, 14.0, 23.0, 32.0], abs=0.01)
    assert _tombou(b.a.q) == pytest.approx(math.hypot(14, 23), abs=0.1)
    p = np.array([_T(q)[:3, 3] for q in b.qs])
    assert np.ptp(p, axis=0).max() < 2e-4


# ── 3. Limites ────────────────────────────────────────────────────────

@pytest.mark.parametrize('faixa', [3, 5, 10])
def test_nunca_sai_da_caixa_nem_passa_da_velocidade(faixa):
    b = _Braco(faixa).pega()
    rng = np.random.default_rng(faixa)
    p = np.zeros(5)
    maximo = np.array([2, 2, 80, 80, 150])
    for _ in range(100):                            # mão solta pelo vídeo todo
        p = np.clip(p + rng.uniform(-1, 1, 5) * [0.5, 0.5, 38, 38, 38],
                    -maximo, maximo)
        x, y, frente, lado, giro = p
        b.mao(x, y, giro, rng.uniform(0.03, 0.4), frente, lado)
    assert b.a.following
    T0 = _T(HOME)[:3, 3]
    d = np.array([_T(q)[:3, 3] - T0 for q in b.qs])
    assert np.linalg.norm(d[:, :2], axis=1).max() < faixa / 100 + MAX_ERR_M
    assert abs(d[:, 2]).max() < faixa / 100 + MAX_ERR_M
    v = np.linalg.norm(np.diff(d, axis=0), axis=1) / DT
    # Os dois eixos juntos, mais o que o IK erra de um passo para o outro.
    assert v.max() < SPEED_M_S * math.sqrt(2) + MAX_ERR_M / DT
    dq = np.degrees(np.diff(b.qs, axis=0)) / DT
    assert abs(dq).max() <= JOINT_DEG_S + 1e-6
    # Sem tranco: as juntas mudam de velocidade aos poucos. Parada seca, só no
    # fim do alcance, e raras vezes.
    muda = abs(np.diff(dq, axis=0)).max(axis=1)
    assert np.percentile(muda, 99.5) < 12.0
    assert muda.max() <= JOINT_DEG_S + 1e-6


def test_a_inclinacao_para_em_45():
    b = _Braco().pega()
    for g in range(0, 81, 4):
        b.mao(frente=-g, lado=g, giro=1.5 * g, s=0.1)
    b.mao(frente=-80.0, lado=80.0, giro=120.0, s=6.0)
    assert b.a.x == pytest.approx([0, 0, -45, 45, 90], abs=0.01)
    assert _tombou(b.a.q) == pytest.approx(math.hypot(45, 45), abs=0.1)
    for g in range(80, -1, -4):
        b.mao(frente=-g, lado=g, giro=120.0, s=0.1)
    b.mao(frente=0.0, lado=0.0, giro=120.0, s=5.0)
    assert _tombou(b.a.q) < 6.0, 'não voltou com a mão'


@pytest.mark.parametrize('q0', [
    [94, 6, -122, 26, -120, 14], [94, 6, -122, 26, -91, 170],
    [90, 20, -145.53, 35.53, 90, 0], [94, 10, -122, 26, -40, 14],
], ids=['joint5', 'joint6', 'para baixo', 'punho quase alinhado'])
def test_no_fim_do_alcance_para_e_volta(q0):
    """A inclinação não é conferida antes de ligar: o braço para onde não dá,
    sem sair da caixa nem do curso das juntas, e volta quando a mão volta."""
    b = _Braco(3, q0=np.radians(q0)).pega()
    assert b.a.problem() == ''
    parou = False
    p0 = _T(b.qs[0])[:3, 3]
    for frente, lado in ((45, 0), (0, 0), (-45, 0), (0, 0), (0, 45), (0, 0),
                         (0, -45), (0, 0)):
        for k in range(12):
            de = b.a._antes[2:4]
            b.mao(0.0, 0.0, 0.0, s=0.1, frente=de[0] + (frente - de[0]) / 3,
                  lado=de[1] + (lado - de[1]) / 3)
            parou |= b.a.stuck
        b.mao(0.0, 0.0, 0.0, s=2.5, frente=frente, lado=lado)
        if not (frente or lado):
            assert abs(b.a.x[2:4]).max() < 4.1, 'não voltou'
    assert parou
    q = np.array(b.qs)
    assert (np.abs(q) <= CURSO + 1e-9).all()
    assert np.degrees(np.abs(np.diff(q, axis=0))).max() <= JOINT_DEG_S * DT + 1e-6
    d = np.array([_T(v)[:3, 3] - p0 for v in q])
    assert np.linalg.norm(d, axis=1).max() < MAX_ERR_M


@pytest.mark.parametrize('q,toca', [
    # Folga entre as malhas do URDF, com os dedos abertos, a meio e fechados.
    ([115, -38, -159, 12, 125, -18], True),         # dedos na base
    ([103, -29, -157, 148, -87, 187], True),        # dedos no braço
    ([108, -58, -112, -105, 113, -34], True),       # dedos no antebraço
    ([125, -1, -160, -112, 104, -3], True),         # punho no braço
    ([65, -60, -134, -161, -45, 138], True),        # punho no antebraço
    ([94, 6, -122, 26, -91, 14], False),
    ([90, 20, -146, 36, 90, 0], False),
    ([94, -20, -110, -50, -90, 14], False),
])
def test_a_folga_da_mao_ao_robo(q, toca):
    folga = hand_gap_m(np.radians(q))
    assert folga < 0.0 if toca else folga > 0.06


@pytest.mark.parametrize('q0,frente,lado', [
    ([90, 6, -151, 70, -106, 0], -45, 0), ([90, 31, -146, 6, 68, 0], 0, 45),
    ([90, -4, -89, -129, -99, 0], 0, 45),
], ids=['antebraço', 'braço', 'punho'])
def test_a_mao_para_antes_de_encostar_no_robo(q0, frente, lado):
    """Pelas malhas do URDF, estas inclinações inteiras a fariam encostar."""
    b = _Braco(3, q0=np.radians(q0)).pega()
    assert b.a.problem() == ''
    for k in np.r_[np.linspace(0, 1, 15), [1] * 25]:
        b.mao(frente=k * frente, lado=k * lado, s=0.1)
    assert 5.0 < abs(b.a.x[2:4]).max() < 40.0
    assert min(hand_gap_m(q) for q in b.qs) > HAND_GAP_M - 1e-3
    for k in np.r_[np.linspace(1, 0, 15), [0] * 25]:
        b.mao(frente=k * frente, lado=k * lado, s=0.1)
    assert abs(b.a.x[2:4]).max() < 4.1, 'não voltou'


def test_junta_ja_fora_do_curso_e_recusada():
    """A cinemática corta joint5 em 135°: a 150° o braço saltaria ao pegar."""
    q0 = HOME.copy()
    q0[4] = math.radians(150.0)
    assert 'joint5 is past its ±135° limit' in _Braco(0, q0=q0).a.problem()


@pytest.mark.parametrize('faixa', RANGES_CM)
def test_a_caixa_cabe_na_home(faixa):
    assert _Braco(faixa).a.problem() == ''


@pytest.mark.parametrize('q0,motivo', [
    ([90, 80, -8, -72, -90, 0], 'does not reach'),          # esticado
    ([90, -20, -150, 170, -90, 0], 'does not reach'),       # sobre a base
    ([94, 6, -122, 26, -5, 14], 'joint4 would turn'),       # punho alinhado
    ([94, 20, -150, 85, -90, 14], 'within 3 cm of the arm'),
], ids=['esticado', 'sobre a base', 'punho alinhado', 'mão no antebraço'])
def test_onde_a_caixa_nao_cabe(q0, motivo):
    assert motivo in _Braco(5, q0=np.radians(q0)).a.problem()


# ── 4. Quando a câmera erra ───────────────────────────────────────────

def test_mao_perdida_para_o_braco_e_pede_o_circulo_de_novo():
    b = _Braco().pega().mao(0.45, 0.0, s=0.4)
    b.sem_mao(0.7)
    parou = b.a.q
    assert not b.a.following
    b.sem_mao(1.0).mao(-0.9, -0.9, s=3.0)              # voltou longe do círculo
    assert (b.a.q == parou).all()
    b.mao(*b.a.x[:2], s=1.5)
    assert b.a.following


def test_piscar_nao_solta():
    b = _Braco().pega().mao(0.4, 0.0, s=1.0)
    b.sem_mao(0.2).mao(0.4, 0.0, s=2.0)
    assert b.a.following and b.andou()[0] == pytest.approx(20.0, abs=1.6)


@pytest.mark.parametrize('salto', [
    dict(x=1.4), dict(giro=120.0), dict(lado=80.0), dict(frente=-70.0),
], ids=['outra mão', 'palma virada', 'mão deitada', 'mão tombada'])
def test_leitura_que_salta_nao_leva_o_braco(salto):
    b = _Braco().pega().mao(**salto, s=0.5)
    assert not b.a.following
    b.mao(**salto, s=3.0)
    assert np.degrees(b.a.q - HOME) == pytest.approx(np.zeros(6), abs=0.01)


def test_mao_parada_braco_parado():
    """Com o tremor medido na leitura do MediaPipe: 0,6 px e 1°."""
    b = _Braco().pega().mao(0.4, 0.3, 0.0, s=3.0)
    rng = np.random.default_rng(0)
    for _ in range(600):
        b.a.update(rng.normal([0.4, 0.3, 0, 0, 0], [0.006] * 2 + [1.0] * 3), DT)
        b.qs.append(b.a.q)
    p = np.array([_T(q)[:3, 3] for q in b.qs[-300:]]) * 1e3
    assert np.ptp(p, axis=0).max() < 0.2
