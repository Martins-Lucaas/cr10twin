"""O plano de cada pega, sem simulador: nada encosta no objeto antes de fechar, os
dedos certos o encontram ao fechar, e nada toca a célula em nenhum trecho."""

import numpy as np
import pytest

from grasp_ml_pack import grasp_strategy as S
from grasp_ml_pack.collision import BIN_BBOX, PICK_OBJ_BBOX, clearance
from grasp_ml_pack.hand_colliders import hand_boxes, hand_points

OBJETOS = ('frasco', 'tubo', 'ampola')
LUGARES = [(0.75, 0.0), (0.65, -0.08), (0.65, 0.08), (0.85, -0.08), (0.85, 0.08)]
DEDOS = {'indicador', 'medio', 'anelar', 'minimo'}
todos = pytest.mark.parametrize('obj', OBJETOS)


def centro(obj, xy=(0.75, 0.0)):
    return np.array([*xy, PICK_OBJ_BBOX[obj][2]])


def pega(plano):
    """Juntas na hora de fechar."""
    return (plano.engage or plano.descend)[-1]


def penetracao(q, obj, pos, mao):
    """Distância do objeto (cilindro em pé) a cada caixa da mão; < 0 = dentro."""
    R, p = S.hand_pose(q)
    a = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    _, _, _, d, _, h = PICK_OBJ_BBOX[obj]
    P = np.array([[d / 2 * f * np.cos(t), d / 2 * f * np.sin(t), z]
                  for t in a for f in (0.5, 1.0) for z in np.linspace(-h / 2, h / 2, 25)])
    P = (P + pos - p) @ R
    out = {}
    for nome, T, s in hand_boxes(mao):
        d = np.abs((P - T[:3, 3]) @ T[:3, :3]) - s / 2
        out[nome] = (np.linalg.norm(np.maximum(d, 0), axis=1)
                     + np.minimum(d.max(1), 0)).min()
    return out


def fechando(grip):
    """A mão em cada instante do fechamento."""
    de = grip.open_hand
    for ate in grip.close:
        for u in np.linspace(0, 1, 11):
            yield {j: de[j] + u * (ate[j] - de[j]) for j in de}
        de = ate


def test_cada_objeto_tem_a_sua_pega():
    assert {o: S.GRIPS[o].name for o in OBJETOS} == {
        'frasco': 'palm_grip', 'tubo': 'claw_grip', 'ampola': 'fingertip_grip'}
    eixos = {o: S.hand_pose(pega(S.plan_pick(o, centro(o))))[0] for o in OBJETOS}
    # Colunas de R: lado do polegar, dedos, frente da palma.
    assert eixos['frasco'][2, 2] < -0.99                    # palma sobre o frasco
    assert eixos['tubo'][2, 0] > 0.99                       # polegar por cima do punho
    assert -0.6 < eixos['ampola'][2, 1] < -0.4 and eixos['ampola'][2, 2] < -0.8


@todos
@pytest.mark.parametrize('xy', LUGARES)
def test_nada_encosta_antes_de_fechar(obj, xy):
    pos, aberta = centro(obj, xy), S.GRIPS[obj].open_hand
    plano = S.plan_pick(obj, pos)
    caminho = [plano.above, *plano.descend, *plano.engage]
    for q in caminho:
        nome, d = min(penetracao(q, obj, pos, aberta).items(), key=lambda t: t[1])
        assert d > 0.002, (nome, d)
        folga, quem = clearance(q, hand_points(aberta))
        assert folga > 0.005, quem          # 7 mm da esteira, de propósito
    for a, b in zip(caminho, caminho[1:]):
        assert np.abs(b - a).max() < 0.35   # contínuo: nenhum salto de ramo


@todos
def test_fecham_no_objeto_so_os_dedos_da_pega(obj):
    q, pos = pega(S.plan_pick(obj, centro(obj))), centro(obj)
    toca = set()
    for mao in fechando(S.GRIPS[obj]):
        toca |= {n.split('_')[0] for n, d in penetracao(q, obj, pos, mao).items() if d < 0}
        assert clearance(q, hand_points(mao))[0] > 0.005    # nem fechando toca a esteira
    if obj == 'ampola':
        assert toca == {'polegar', 'indicador'}
    else:
        assert len(toca & DEDOS) >= 3 and 'polegar' in toca, toca


@todos
def test_a_subida_e_vertical(obj):
    pos = centro(obj)
    plano = S.plan_pick(obj, pos)
    R0, p0 = S.hand_pose(pega(plano))
    for q in plano.lift:
        R, p = S.hand_pose(q)
        assert np.abs(R - R0).max() < 2e-3 and np.abs(p[:2] - p0[:2]).max() < 1e-3
    assert p[2] - p0[2] == pytest.approx(S.LIFT, abs=1e-3)
    assert R0.T @ (pos - p0) == pytest.approx(S.GRIPS[obj].grasp, abs=1e-3)


@todos
def test_o_ciclo_todo_tem_caminho_livre(obj):
    grip, plano = S.GRIPS[obj], S.plan_pick(obj, centro(obj))
    aberta = hand_points(grip.open_hand)
    cheia = np.vstack([hand_points(grip.close[-1]), S.held_points(obj)])
    caixa = S.place_pose(obj)
    for de, ate, mao in ((S.HOME_Q, plano.above, aberta), (plano.lift[-1], caixa, cheia),
                         (caixa, S.HOME_Q, aberta)):
        for q in S.route(de, ate, mao):
            assert clearance(q, mao)[0] > S.MIN_CLEARANCE - 0.003
    # O objeto fica sobre o centro da caixa dele, e nada desce além da borda.
    cx, cy, cz, _, _, sz = BIN_BBOX[S.OBJ_BIN[obj]]
    R, p = S.hand_pose(caixa)
    assert (R @ grip.grasp + p)[:2] == pytest.approx((cx, cy), abs=1e-3)
    for mao in (cheia, *map(hand_points, fechando(grip))):
        assert S.hand_bottom(caixa, mao) > cz + sz / 2 + 0.015


def test_a_home_antiga_atravessava_a_parede():
    aberta = hand_points(S.GRIPS['frasco'].open_hand)
    folga, quem = clearance(np.radians([0, 0, 90, -90, -90, 0]), aberta)
    assert folga < -0.02 and 'wall_left' in quem
    assert clearance(S.HOME_Q, aberta)[0] > 0.15


@todos
def test_a_descida_extra_nao_encosta_em_nada(obj):
    aberta = S.GRIPS[obj].open_hand
    normal, muita = (pega(S.plan_pick(obj, centro(obj), e)) for e in (0.0, 0.05))
    desceu = S.hand_pose(normal)[1][2] - S.hand_pose(muita)[1][2]
    assert desceu == pytest.approx(S.GRIPS[obj].spare, abs=1e-4)
    assert clearance(muita, hand_points(aberta))[0] > 0.0015
    assert min(penetracao(muita, obj, centro(obj), aberta).values()) > 0.0015


def test_pega_impossivel_diz_por_que():
    with pytest.raises(RuntimeError, match='alcan'):
        S.plan_pick('tubo', (2.5, 0.0, 0.866))
    aberta = hand_points(S.GRIPS['tubo'].open_hand)
    na_esteira = pega(S.plan_pick('tubo', centro('tubo'))) + np.radians([0, -8, 0, 0, 0, 0])
    assert clearance(na_esteira, aberta)[0] < 0
    with pytest.raises(RuntimeError, match='sem caminho livre'):
        S.route(S.HOME_Q, na_esteira, aberta)


def test_a_mao_sobe_antes_de_girar_perto_da_esteira():
    aberta = hand_points(S.GRIPS['frasco'].open_hand)
    q = pega(S.plan_pick('frasco', centro('frasco')))
    assert S.over_belt(q) and not S.over_belt(S.HOME_Q)
    subida = S.rise(q)
    alturas = [S.hand_bottom(x, aberta) for x in [q, *subida]]
    assert np.all(np.diff(alturas) > 0)
    assert alturas[-1] - alturas[0] == pytest.approx(S.LIFT, abs=2e-3)
