"""O plano da pega, sem simulador: nada encosta no objeto antes de fechar, os
dedos o encontram ao fechar, e braço e mão não tocam a célula em nenhum trecho."""

import numpy as np
import pytest

from grasp_ml_pack import grasp_strategy as S
from grasp_ml_pack.collision import BIN_BBOX, PICK_OBJ_BBOX, clearance
from grasp_ml_pack.hand_colliders import hand_boxes, hand_points

OBJETOS = ('frasco', 'tubo', 'ampola')
RAIO = {'frasco': 0.025, 'tubo': 0.012, 'ampola': 0.005}
LUGARES = [(0.75, 0.0), (0.71, -0.04), (0.71, 0.04), (0.79, -0.04), (0.79, 0.04)]
ABERTA = hand_points(S.OPEN_HAND)
todos = pytest.mark.parametrize('obj', OBJETOS)


def centro(obj, xy=(0.75, 0.0)):
    return np.array([*xy, PICK_OBJ_BBOX[obj][2]])


def penetracao(q, obj, pos, mao):
    """Distância do objeto (cilindro em pé) a cada caixa da mão; < 0 = dentro."""
    R, p = S.hand_pose(q)
    a = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    h = PICK_OBJ_BBOX[obj][5]
    P = np.array([[RAIO[obj] * f * np.cos(t), RAIO[obj] * f * np.sin(t), z]
                  for t in a for f in (0.5, 1.0) for z in np.linspace(-h / 2, h / 2, 25)])
    P = (P + pos - p) @ R
    out = {}
    for nome, T, s in hand_boxes(mao):
        d = np.abs((P - T[:3, 3]) @ T[:3, :3]) - s / 2
        out[nome] = (np.linalg.norm(np.maximum(d, 0), axis=1)
                     + np.minimum(d.max(1), 0)).min()
    return out


@todos
@pytest.mark.parametrize('xy', LUGARES)
def test_so_fecha_quem_deve_tocar(obj, xy):
    pos = centro(obj, xy)
    plano = S.plan_pick(obj, pos)
    caminho = [plano.above, *plano.descend, *plano.engage]
    for q in caminho:
        nome, d = min(penetracao(q, obj, pos, S.OPEN_HAND).items(), key=lambda t: t[1])
        assert d > 0.001, (nome, d)
        folga, quem = clearance(q, ABERTA)
        assert folga > 0.005, quem          # 8 mm da esteira, de propósito
    for a, b in zip(caminho, caminho[1:]):
        assert np.abs(b - a).max() < 0.35   # contínuo: nenhum salto de ramo

    # Fechando, dedos e polegar chegam ao objeto (o contato os para ali).
    toca = set()
    for u in np.linspace(0, 1, 21):
        mao = {j: S.OPEN_HAND[j] + u * (S.CLOSED_HAND[j] - S.OPEN_HAND[j])
               for j in S.OPEN_HAND}
        toca |= {n.split('_')[0] for n, d in
                 penetracao(plano.engage[-1], obj, pos, mao).items() if d < 0}
    assert len(toca & {'indicador', 'medio', 'anelar', 'minimo'}) >= 2, toca


@todos
def test_a_subida_e_vertical(obj):
    pos = centro(obj)
    plano = S.plan_pick(obj, pos)
    R0, p0 = S.hand_pose(plano.engage[-1])
    for q in plano.lift:
        R, p = S.hand_pose(q)
        assert np.abs(R - R0).max() < 2e-3 and np.abs(p[:2] - p0[:2]).max() < 1e-3
    assert p[2] - p0[2] == pytest.approx(S.LIFT, abs=1e-3)
    assert S.in_hand(q, pos) == pytest.approx(S.GRASP[obj], abs=1e-3)


@todos
def test_o_ciclo_todo_tem_caminho_livre(obj):
    plano = S.plan_pick(obj, centro(obj))
    caixa = S.place_pose(obj)
    for de, ate in ((S.HOME_Q, plano.above), (plano.lift[-1], caixa), (caixa, S.HOME_Q)):
        for q in S.route(de, ate):
            assert clearance(q, ABERTA)[0] > S.MIN_CLEARANCE - 0.003
    # O objeto fica sobre o centro da caixa dele, com a mão acima da borda.
    cx, cy, cz, _, _, sz = BIN_BBOX[S.OBJ_BIN[obj]]
    assert S.in_hand(caixa, (cx, cy, 0.0)) == pytest.approx(S.GRASP[obj], abs=1e-3)
    assert S.hand_bottom(caixa) > cz + sz / 2 + 0.015


def test_a_home_antiga_atravessava_a_parede():
    folga, quem = clearance(np.radians([0, 0, 90, -90, -90, 0]), ABERTA)
    assert folga < -0.02 and 'wall_left' in quem
    assert clearance(S.HOME_Q, ABERTA)[0] > 0.15


def test_a_descida_extra_nao_encosta_na_esteira():
    for extra in (0.006, 0.05):
        q = S.plan_pick('ampola', centro('ampola'), extra).engage[-1]
        assert 0.0015 < S.hand_bottom(q) - S.BELT_TOP_Z < 0.004


def test_pega_impossivel_diz_por_que():
    with pytest.raises(RuntimeError, match='alcan'):
        S.plan_pick('tubo', (2.5, 0.0, 0.866))
    na_esteira = S.plan_pick('tubo', centro('tubo')).engage[-1] + np.radians(
        [0, -8, 0, 0, 0, 0])
    assert clearance(na_esteira, ABERTA)[0] < 0
    with pytest.raises(RuntimeError, match='sem caminho livre'):
        S.route(S.HOME_Q, na_esteira)


def test_a_mao_sobe_antes_de_girar_perto_da_esteira():
    q = S.plan_pick('frasco', centro('frasco')).engage[-1]
    assert S.over_belt(q) and not S.over_belt(S.HOME_Q)
    subida = S.rise(q)
    alturas = [S.hand_bottom(x) for x in [q, *subida]]
    assert np.all(np.diff(alturas) > 0)
    assert alturas[-1] - alturas[0] == pytest.approx(S.LIFT, abs=2e-3)
