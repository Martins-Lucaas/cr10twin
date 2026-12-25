"""O braço pela câmera: só anda depois de pego, e nunca para fora da caixa.

A entrada é o que a câmera diz da mão, inclusive o que ela diz errado: mão que
some, que salta de lugar, que treme. O que se confere é o movimento da mão do
robô, não as juntas.
"""
import math

import numpy as np
import pytest

from touch_pack.camera_arm import (
    CURSO, HAND_GAP_M, MAX_ERR_M, RANGES_CM, REAL, SIM, CameraArm, hand_gap_m,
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

    def mao(self, x=0.0, y=0.0, giro=0.0, s=1.0, frente=0.0, lado=0.0,
            qual=1.0):
        """`qual`: a mão que o MediaPipe diz ver, 1 a direita e −1 a esquerda."""
        for _ in range(round(s / DT)):
            self.a.update((x, y, frente, lado, giro, qual), DT)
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

    def juntas(self, n=0):
        """Quanto cada junta saiu da Home, em graus, do passo `n` em diante."""
        return np.degrees(np.array(self.qs[n:]) - self.qs[0])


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
    # 30° menos a folga, nem um grau para outro lado.
    b = _Braco(q0=q0, swap=swap).pega().mao(frente=30.0, s=4.0)
    assert eixos @ _T(b.a.q)[:3, 2] == pytest.approx(
        c * np.array(dedos) + sinal * s * np.array(frente), abs=0.01)
    assert _T(b.a.q)[:3, 3] == pytest.approx(_T(q0)[:3, 3], abs=1e-4), \
        'a palma saiu do lugar'
    s, c = math.sin(math.radians(28.5)), math.cos(math.radians(28.5))
    b = _Braco(q0=q0, swap=swap).pega()
    b.mao(lado=15.0, s=0.1).mao(lado=30.0, s=4.0)
    assert eixos @ _T(b.a.q)[:3, 2] == pytest.approx(
        c * np.array(dedos) + sinal * s * np.array([0, 1, 0]), abs=0.01)
    assert abs(b.juntas()[-1]) == pytest.approx([0, 0, 0, 0, 28.5, 0], abs=0.1)


def _tombou(q):
    """Quantos graus os dedos do robô saíram de onde apontavam na Home."""
    return math.degrees(math.acos(min(1.0, _T(HOME)[:3, 2] @ _T(q)[:3, 2])))


def test_a_mao_nao_precisa_estar_em_pe_para_pegar():
    b = _Braco()
    b.mao(frente=20.0, lado=-15.0, giro=170.0, s=2.0)
    assert b.a.following and (b.a.q == HOME).all()
    b.mao(frente=20.0, lado=5.0, giro=170.0, s=3.0)
    assert _tombou(b.a.q) == pytest.approx(18.5, abs=0.1)      # folga: 1,5°


def test_faixa_zero_so_vira_a_mao():
    b = _Braco(0).pega()
    for x in np.linspace(0, 0.9, 20):
        b.mao(x, x, s=0.1, frente=x * 20)
    b.mao(0.9, 0.9, s=3.0, frente=18.0)
    assert b.a.x == pytest.approx([0, 0, 14.0, 0, 0], abs=0.01)
    p = np.array([_T(q)[:3, 3] for q in b.qs])
    assert np.ptp(p, axis=0).max() < 2e-4


# ── 2b. Acenar e girar: o punho do robô acompanha o do operador ───────

def _acena(b, hz, s=3.0, estraga=False):
    """A mão balança 25° para cada lado, e a palma vai junto. `estraga`: o que
    o MediaPipe faz com mãos reais borradas pelo aceno."""
    for k in range(round(s / DT)):
        onda = math.sin(2 * math.pi * hz * k * DT)
        v = dict(x=0.3 * onda, lado=25.0 * onda, s=DT)
        if estraga:
            if k % 11 in (6, 7, 8):
                b.sem_mao(DT)                            # perde a mão
                continue
            v.update(giro=20.0 * onda, frente=10.0 * onda)
            if k % 17 in (0, 1, 2):     # a palma vira dorso, e no fim sozinha
                v.update(giro=170.0, qual=1.0 if k % 17 == 2 else -1.0)
        b.mao(**v)
    return b


@pytest.mark.parametrize('hz,minimo', [(1.0, 42.0), (1.5, 34.0), (2.0, 20.0)])
def test_acenar_mexe_joint5(hz, minimo):
    b = _acena(_Braco(0).pega(), hz)
    dq = np.ptp(b.juntas(-60), axis=0)
    assert dq[4] > minimo, 'de 50°'
    assert np.delete(dq, 4).max() < 0.1


@pytest.mark.parametrize('hz', [1.0, 1.5, 2.0])
def test_acenar_com_a_leitura_ruim(hz):
    """A câmera perde a mão a cada volta e inventa giro: o braço nem solta nem
    vira a mão do robô ao contrário."""
    b = _acena(_Braco().pega(), hz, estraga=True)
    assert b.a.following
    assert np.ptp(b.juntas(-60)[:, 4]) > 18.0
    assert np.ptp(b.juntas()[:, [3, 5]], axis=0).max() < 20.0


@pytest.mark.parametrize('giro', [60.0, -60.0, 160.0, -170.0])
def test_a_mao_do_robo_gira_junto(giro):
    """A 120°/s; −170° é da palma ao dorso."""
    b = _Braco().pega()
    for g in np.arange(4.0, abs(giro) + 1, 4.0):
        b.mao(giro=math.copysign(g, giro), s=DT)
    b.mao(giro=giro, s=0.6)
    assert b.juntas()[-1] == pytest.approx([0, 0, 0, 0, 0, giro], abs=4.1)


@pytest.mark.parametrize('qual', [1.0, -1.0], ids=['direita', 'esquerda'])
def test_mao_trocada_na_leitura_nao_gira_o_braco(qual):
    """De perfil, a palma vira dorso na leitura, e quase sempre o MediaPipe
    troca junto a mão direita pela esquerda."""
    b = _Braco()
    b.mao(qual=qual, s=1.1)
    b.mao(giro=180.0, frente=30.0, qual=-qual, s=0.5)
    assert b.a.following and abs(b.juntas()).max() < 0.01
    b.mao(giro=40.0, qual=qual, s=1.0)
    assert b.juntas()[-1] == pytest.approx([0, 0, 0, 0, 0, 36.0], abs=0.1)


def test_girar_a_mao_nao_inclina_o_braco():
    """Com a mão de perfil a leitura para a frente anda até 40° sem a mão
    tombar. De palma para a câmera, ela vale."""
    b = _Braco().pega()
    for k in range(1, 23):
        b.mao(giro=4.0 * k, frente=-1.3 * k, s=DT)
    b.mao(giro=88.0, frente=-28.0, s=2.0)
    assert abs(b.juntas()[:, :5]).max() < 0.01
    for k in range(22, -1, -1):
        b.mao(giro=4.0 * k, frente=-28.0, s=DT)
    b.mao(frente=-28.0, s=2.0)
    assert b.a.x[2:] == pytest.approx([-24.0, 0, 0], abs=4.1)


# ── 3. Limites ────────────────────────────────────────────────────────

def _solta(b, maximo, seed, n=100):
    """A mão solta pelo vídeo todo, sem saltar."""
    rng = np.random.default_rng(seed)
    p, passo = np.zeros(5), np.array([0.5, 0.5, 38, 20, 38])
    for _ in range(n):
        p = np.clip(p + rng.uniform(-1, 1, 5) * passo, -np.array(maximo),
                    maximo)
        x, y, frente, lado, giro = p
        b.mao(x, y, giro, rng.uniform(0.03, 0.4), frente, lado)
    assert b.a.following
    return b


@pytest.mark.parametrize('faixa', [3, 5, 10])
def test_nunca_sai_da_caixa_nem_passa_da_velocidade(faixa):
    """Sem tombar a mão para o lado, que leva a palma junto."""
    b = _solta(_Braco(faixa).pega(), [2, 2, 80, 0, 150], faixa)
    T0 = _T(HOME)[:3, 3]
    d = np.array([_T(q)[:3, 3] - T0 for q in b.qs])
    assert np.linalg.norm(d[:, :2], axis=1).max() < faixa / 100 + MAX_ERR_M
    assert abs(d[:, 2]).max() < faixa / 100 + MAX_ERR_M
    v = np.linalg.norm(np.diff(d, axis=0), axis=1) / DT
    # Também na diagonal; a sobra é o que o IK erra de um passo para o outro.
    assert v.max() < SIM[0] + 0.1 * MAX_ERR_M / DT


@pytest.mark.parametrize('driver,teto', [(None, SIM), (object(), REAL)],
                         ids=['simulador', 'CR10'])
def test_nenhuma_junta_passa_do_teto(driver, teto):
    b = _solta(_Braco(driver=driver).pega(), [2, 2, 80, 80, 150], 0)
    dq = np.diff(b.juntas(), axis=0) / DT
    assert (abs(dq).max(axis=0) <= np.array(teto[1]) + 1e-6).all()
    assert abs(dq[:, 4:]).max() > 0.8 * teto[1][4], 'a mão mal se mexeu'
    # Sem tranco: joint1 a joint3 mudam de velocidade aos poucos, e o punho
    # leva um décimo de segundo. Parada seca, só no fim do alcance.
    muda = abs(np.diff(dq, axis=0))
    assert np.percentile(muda[:, :3].max(axis=1), 99.5) < 0.2 * teto[1][0]
    assert np.percentile(muda[:, 4:].max(axis=1), 99.5) < 0.4 * teto[1][5]


def test_a_inclinacao_para_em_45_e_o_giro_nas_costas_da_mao():
    b = _Braco().pega()
    for g in range(0, 81, 4):
        b.mao(frente=-g, lado=g, giro=(180 - 3 * g) % 360 - 180, s=0.1)
    b.mao(frente=-80.0, lado=80.0, giro=120.0, s=6.0)
    assert b.a.x == pytest.approx([0, 0, -45, 45, -180], abs=0.01)
    assert _tombou(b.a.q) == pytest.approx(60.0, abs=0.5)    # 45° e mais 45°
    for g in range(80, -1, -4):
        b.mao(frente=-g, lado=g, giro=(180 - 3 * g) % 360 - 180, s=0.1)
    b.mao(s=5.0)
    assert _tombou(b.a.q) < 6.0, 'não voltou com a mão'


def test_no_cr10_o_giro_para_em_90():
    b = _Braco(driver=object()).pega()
    for g in range(0, 171, 10):
        b.mao(giro=-g, s=0.2)
    assert b.juntas()[-1] == pytest.approx([0, 0, 0, 0, 0, -90.0], abs=0.1)


@pytest.mark.parametrize('q0', [
    [94, 6, -122, 26, -120, 14], [94, 6, -122, 26, -91, 170],
    [90, 20, -145.53, 35.53, 90, 0], [94, 10, -122, 26, -40, 14],
], ids=['joint5', 'joint6', 'para baixo', 'punho quase alinhado'])
def test_no_fim_do_alcance_para_e_volta(q0):
    """Inclinar e girar não são conferidos antes de ligar: o braço para onde
    não dá, sem sair da caixa nem do curso das juntas, e volta com a mão."""
    b = _Braco(3, q0=np.radians(q0)).pega()
    assert b.a.problem() == ''
    parou, n = False, []
    p0 = _T(b.qs[0])[:3, 3]
    for alvo in ((45, 0, 0), (0, 0, 0), (-45, 0, 0), (0, 0, 0), (0, 45, 0),
                 (0, 0, 0), (0, -45, 0), (0, 0, 0), (0, 0, 45), (0, 0, 0)):
        n.append(len(b.qs))
        de = b.a._antes[2:].copy()
        for k in np.r_[np.linspace(0, 1, 12), [1] * 25]:
            frente, lado, giro = de + k * (alvo - de)
            b.mao(0.0, 0.0, giro, 0.1, frente, lado)
            parou |= b.a.stuck
        if not any(alvo):
            assert abs(b.a.x[2:]).max() < 4.1, 'não voltou'
    assert parou
    q = np.array(b.qs)
    assert (np.abs(q) <= CURSO + 1e-9).all()
    assert (np.degrees(np.abs(np.diff(q, axis=0))) / DT
            <= np.array(SIM[1]) + 1e-6).all()
    # Para a frente a palma não sai do lugar; para o lado, só joint5 dobra.
    d = np.array([_T(v)[:3, 3] - p0 for v in q[:n[4]]])
    assert np.linalg.norm(d, axis=1).max() < MAX_ERR_M
    assert np.ptp(b.juntas(n[5])[:, :4], axis=0).max() < 0.1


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
    ([90, 6, -151, 70, -106, 0], -45, 0), ([90, -51, -133, -62, 51, 0], 0, -45),
    ([90, 19, -100, -144, 82, 0], 0, -45),
], ids=['antebraço', 'braço', 'punho'])
def test_a_mao_para_antes_de_encostar_no_robo(q0, frente, lado):
    """Pelas malhas do URDF, estas inclinações inteiras a fariam encostar."""
    b = _Braco(3, q0=np.radians(q0)).pega()
    assert b.a.problem() == ''
    for k in np.r_[np.linspace(0, 1, 15), [1] * 25]:
        b.mao(frente=k * frente, lado=k * lado, s=0.1)
    assert 4.0 < abs(b.a.x[2:4]).max() < 40.0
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
    b.mao(*b.a.x[:2], s=1.8)
    assert b.a.following


def test_piscar_nao_solta():
    """Num aceno rápido a câmera perde a mão por até meio segundo, e ela volta
    do outro lado."""
    b = _Braco().pega().mao(-0.6, 0.0, s=1.0, lado=-25.0)
    b.sem_mao(0.5).mao(0.4, 0.0, s=2.0)
    assert b.a.following and b.andou()[0] == pytest.approx(20.0, abs=9.0)


@pytest.mark.parametrize('salto', [
    dict(x=1.4), dict(y=-1.4), dict(lado=80.0),
], ids=['outra mão', 'mais abaixo', 'mão deitada'])
def test_leitura_que_salta_nao_leva_o_braco(salto):
    b = _Braco().pega().mao(**salto, s=0.7)
    assert not b.a.following
    b.mao(**salto, s=3.0)
    assert np.degrees(b.a.q - HOME) == pytest.approx(np.zeros(6), abs=0.01)


def test_mao_parada_braco_parado():
    """Com o tremor medido na leitura de mãos reais paradas: 0,6 px, 1,3° para
    a frente e no giro e 0,4° para o lado."""
    b = _Braco().pega().mao(0.4, 0.3, 0.0, s=3.0)
    rng = np.random.default_rng(0)
    for _ in range(600):
        x, y, frente, lado, giro = rng.normal(
            [0.4, 0.3, 0, 0, 0], [0.006, 0.006, 1.3, 0.4, 1.3])
        b.mao(x, y, giro, DT, frente, lado)
    assert np.ptp(b.juntas(-300), axis=0).max() < 0.2
