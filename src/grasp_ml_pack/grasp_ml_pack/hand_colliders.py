"""
hand_colliders.py — caixas de colisão da mão COVVI, ajustadas às malhas.

Fonte única das caixas: o Gazebo da célula (conveyor_cell.launch.py), o plano
da pega (grasp_strategy.py) e o simulador da busca (ml/hand_model.py) usam
estas, para o que é planejado ser o que a física vê.

Por que não a colisão que vem no URDF da mão: ali a "palma" era uma caixa de
85×92×45 mm pendurada em `lisa`, que na mão real é uma tampa de 27×9×33 mm que
gira com o Rotate. A caixa enchia a cavidade onde o objeto entra e varria o
objeto quando o polegar opunha; as falanges passavam 7–12 mm da malha. Aqui a
diferença para as malhas é de 2–4 mm (test/test_hand_colliders.py confere).
"""

from __future__ import annotations

import re

import numpy as np

from .kinematics import _FINGER_CHAINS, _T_from12, _axis_rot, _make_T

# (nome, elo, centro m, tamanho m, rpy) no frame do próprio elo. Todo elo da
# mão tem, em repouso, o mesmo frame de hand_base_link: +x polegar, +y dedos,
# +z frente da palma.
HAND_BOXES: tuple = (
    ('palma_calcanhar', 'hand_base_link', (0.0, .0120, .0015), (.0520, .0240, .0420), (0., 0., 0.)),
    ('palma_ressalto',  'hand_base_link', (0.0, .0223, .0048), (.0160, .0125, .0300), (-.499, 0., 0.)),
    ('palma_placa',     'hand_base_link', (.0080, .0594, -.0159), (.0520, .0748, .0220), (-.148, 0., 0.)),
    ('palma_ulnar',     'hand_base_link', (-.0285, .0577, -.0054), (.0210, .0665, .0220), (-.121, 0., 0.)),
    ('chassi_base',     'thumb_chassis',  (.0352, .0169, .0107), (.0346, .0263, .0218), (0., 0., 0.)),
    ('chassi_ponta',    'thumb_chassis',  (.0334, .0405, .0142), (.0329, .0209, .0198), (0., 0., 0.)),
    ('polegar_barra',   'thumb_link',     (.0422, .0370, .0130), (.0198, .0340, .0205), (-.001, -1.372, -.721)),
    ('polegar_barra2',  'thumb_link',     (.0612, .0483, .0116), (.0160, .0080, .0145), (-.001, -1.372, -.721)),
    ('polegar_prox',    'thumb_proximal', (.0684, .0421, .0096), (.0212, .0671, .0146), (.004, -1.372, -.721)),
    ('polegar_dist',    'thumb_distal',   (.0981, .0744, .0094), (.0209, .0363, .0186), (.004, -1.372, -.721)),
    ('indicador_prox',  'index_proximal', (.0235, .1024, -.0170), (.0130, .0428, .0168), (.248, .100, -.053)),
    ('indicador_dist',  'index_distal',   (.0262, .1375, -.0082), (.0158, .0426, .0138), (.536, .100, -.053)),
    ('medio_prox',      'middle_proximal', (.0031, .1076, -.0177), (.0130, .0470, .0163), (.236, .134, 0.)),
    ('medio_dist',      'middle_distal',  (.0044, .1444, -.0077), (.0166, .0423, .0152), (.576, .134, 0.)),
    ('anelar_prox',     'ring_proximal',  (-.0169, .1064, -.0130), (.0130, .0447, .0166), (.249, .134, .035)),
    ('anelar_dist',     'ring_distal',    (-.0169, .1422, -.0040), (.0156, .0420, .0139), (.563, .134, .035)),
    ('minimo_prox',     'little_proximal', (-.0343, .0921, -.0070), (.0127, .0362, .0160), (.289, .178, .106)),
    ('minimo_dist',     'little_distal',  (-.0357, .1187, .0008), (.0161, .0325, .0135), (.630, .178, .106)),
)

GRIP_LINKS = frozenset(b[1] for b in HAND_BOXES)

# elo → (dedo, nº de juntas da cadeia que o movem)
LINK_CHAIN: dict[str, tuple] = {'thumb_chassis': ('Thumb', 1),
                                'thumb_proximal': ('Thumb', 2),
                                'thumb_distal': ('Thumb', 3)}
for _f in ('index', 'middle', 'ring', 'little'):
    LINK_CHAIN[f'{_f}_proximal'] = (_f.capitalize(), 1)
    LINK_CHAIN[f'{_f}_distal'] = (_f.capitalize(), 2)

# thumb_link é a barra paralela à falange do polegar: junta própria no chassi,
# fora de _FINGER_CHAINS (que só leva até as pontas).
_THUMB_BAR = ((.03708, .02585, .01235), (.148668, -.130526, .980235), .767995)


def apply_hand_colliders(hand_urdf: str) -> str:
    """Troca toda <collision> do URDF da mão pelas caixas de HAND_BOXES.

    O nome começa por `<elo>_collision`: é por ele que o Gazebo acha a quem
    aplicar o mu, o kp e o kd de <gazebo reference="elo"> depois de fundir as
    juntas fixas. Com outro nome ele os ignora calado (contato rígido, a mão
    treme e o objeto anda dentro dela)."""
    hand_urdf = re.sub(r'<collision\b.*?</collision>', '', hand_urdf, flags=re.DOTALL)
    for link in GRIP_LINKS:
        xml = ''.join(
            f'<collision name="{link}_collision_{n}"><origin xyz="{c[0]} {c[1]} {c[2]}" '
            f'rpy="{r[0]} {r[1]} {r[2]}"/><geometry><box '
            f'size="{s[0]} {s[1]} {s[2]}"/></geometry></collision>'
            for n, lk, c, s, r in HAND_BOXES if lk == link)
        hand_urdf, n = re.subn(
            rf'(<link\s+name="{link}"\s*>.*?)(</link>)',
            lambda m: m.group(1) + xml + m.group(2),
            hand_urdf, count=1, flags=re.DOTALL)
        if n != 1:
            raise RuntimeError(f'elo {link!r} não encontrado no URDF da mão')
    return hand_urdf


def _chain(finger: str, k: int, drivers: dict) -> np.ndarray:
    T = np.eye(4)
    for M, axis, mult, off, drv in _FINGER_CHAINS[finger]['steps'][:k]:
        T = T @ _T_from12(M) @ _axis_rot(axis, mult * float(drivers.get(drv, 0.0)) + off)
    return T


def _link_pose(link: str, drivers: dict) -> np.ndarray:
    """Pose do elo em hand_base_link para os drivers dados (rad)."""
    if link == 'hand_base_link':
        return np.eye(4)
    if link == 'thumb_link':
        p, axis, mult = _THUMB_BAR
        T = np.eye(4); T[:3, 3] = p
        R = _axis_rot(axis, mult * float(drivers.get('Thumb', 0.0)))
        return _link_pose('thumb_chassis', drivers) @ T @ R @ np.linalg.inv(T)
    finger, k = LINK_CHAIN[link]
    return _chain(finger, k, drivers) @ np.linalg.inv(_chain(finger, k, {}))


def hand_boxes(drivers: dict) -> list[tuple]:
    """[(nome, T 4×4 da caixa em hand_base_link, tamanho (3,))] com a mão em
    `drivers` ({'Thumb','Index','Middle','Ring','Little','Rotate'} em rad)."""
    return [(n, _link_pose(link, drivers) @ _make_T(c, r), np.array(s))
            for n, link, c, s, r in HAND_BOXES]


def hand_points(drivers: dict, n: int = 4) -> np.ndarray:
    """Pontos (N,3) nas caixas da mão, em hand_base_link (malha n×n×n)."""
    u = np.linspace(-0.5, 0.5, n)
    grid = np.stack(np.meshgrid(u, u, u, indexing='ij'), -1).reshape(-1, 3)
    return np.vstack([(grid * s) @ T[:3, :3].T + T[:3, 3]
                      for _, T, s in hand_boxes(drivers)])
