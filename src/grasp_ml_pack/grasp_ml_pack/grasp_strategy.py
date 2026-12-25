"""
grasp_strategy.py — como a célula pega frasco, tubo e ampola.

Uma pega só serve aos três, com o objeto entrando pela BOCA da mão:

    palma na vertical, polegar para BAIXO e já em oposição (Rotate = 1), dedos
    12° abaixo da horizontal, apontados para fora da base do robô.

    1. desce na vertical com o objeto na boca da mão, entre polegar e dedos;
    2. anda de lado até o objeto ficar junto da palma;
    3. fecha os cinco dedos (cada falange para no objeto, com força limitada);
    4. sobe.

Nada encosta no objeto antes do passo 3, e a mão nunca toca a esteira. Como os
dedos apontam sempre para fora da base, estação, caixas e HOME são a MESMA
postura do braço com a junta 1 girada: não há troca de ramo no caminho.

Os números vieram de ensaios no Gazebo (doc/estrategia_de_pega.md). Só numpy;
quem move o robô é o grasp_executor.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .collision import (BIN_BBOX, PICK_OBJ_BBOX, ROBOT_BASE_Z, WORLD_OBSTACLES,
                        clearance)
from .hand_colliders import hand_boxes, hand_points
from .kinematics import HAND_LIMITS, HAND_LOWER, fk_links, ik_flange

# Mão (rad do driver)
OPEN_HAND = {**HAND_LOWER, 'Rotate': 1.0}
CLOSED_HAND = dict(HAND_LIMITS)

# Postura do braço na pega: cotovelo para cima, mão à frente. HOME é ela com a
# junta 1 girada para o lado livre: fora da imagem da câmera, a 19 cm de tudo.
GRASP_POSTURE = np.radians([-31.0, 10.0, -97.0, -106.0, -60.0, -83.0])
HOME_DEG = (-150.0, 10.0, -97.0, -106.0, -60.0, -83.0)
HOME_Q = np.radians(HOME_DEG)

_BELT = WORLD_OBSTACLES['belt_surface']
BELT_TOP_Z = _BELT[2] + _BELT[5] / 2

FINGER_SLOPE = math.radians(12.0)   # punho mais alto que os dedos
BELT_CLEARANCE = 0.008              # mão ↔ apoio do objeto, em toda a pega
LIFT = 0.17                         # subida acima da pega (e altura de entrada)
BIN_CLEARANCE = 0.020               # mão ↔ borda da caixa ao soltar
MIN_CLEARANCE = 0.015               # braço e mão ↔ mundo fora da pega

# Onde o eixo do objeto cruza o plano x = 0 da mão: (y dedos, z palma), m.
MOUTH = {'frasco': (.121, .059), 'tubo': (.110, .048), 'ampola': (.105, .042)}
GRASP = {'frasco': (.087, .030), 'tubo': (.080, .018), 'ampola': (.066, .009)}

OBJ_BIN = {'frasco': 'box1', 'tubo': 'box2', 'ampola': 'box3'}

_T_FLANGE_HAND = np.array([[1.0, 0.0, 0.0, 0.0],      # acoplador + Rx(90°)
                           [0.0, 0.0, -1.0, 0.0],
                           [0.0, 1.0, 0.0, 0.05546],
                           [0.0, 0.0, 0.0, 1.0]])


def hand_rotation(azimuth: float) -> np.ndarray:
    """Orientação da mão na pega, com os dedos para `azimuth` (mundo).
    Colunas: x lado do polegar, y dedos, z frente da palma."""
    c, s = math.cos(FINGER_SLOPE), math.sin(FINGER_SLOPE)
    out = np.array([math.cos(azimuth), math.sin(azimuth), 0.0])
    down = np.array([0.0, 0.0, -1.0])
    x, y = c * down - s * out, c * out + s * down
    return np.column_stack([x, y, np.cross(x, y)])


def _hand_drop() -> float:
    """Quanto a mão desce abaixo da própria origem, abrindo ou fechando (m)."""
    up = hand_rotation(0.0)[2]                      # z do mundo no frame da mão
    low = 0.0
    for f in np.linspace(0.0, 1.0, 6):
        drv = {j: OPEN_HAND[j] + f * (CLOSED_HAND[j] - OPEN_HAND[j]) for j in OPEN_HAND}
        for _, T, size in hand_boxes(drv):
            low = min(low, up @ T[:3, 3] - np.abs(up @ T[:3, :3]) @ size / 2)
    return -low


HAND_DROP = _hand_drop()
_OPEN_PTS = hand_points(OPEN_HAND)


def hand_pose(q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(R, p) de hand_base_link no mundo."""
    T = fk_links(q)[0, 5] @ _T_FLANGE_HAND
    return T[:3, :3], T[:3, 3] + [0.0, 0.0, ROBOT_BASE_Z]


def _hand_world(q: np.ndarray) -> np.ndarray:
    R, p = hand_pose(q)
    return _OPEN_PTS @ R.T + p


def hand_bottom(q: np.ndarray) -> float:
    """Altura do ponto mais baixo da mão aberta (mundo, m)."""
    return float(_hand_world(q)[:, 2].min())


def over_belt(q: np.ndarray) -> bool:
    """A mão está sobre a esteira (ou encostada nela de lado)?"""
    P = _hand_world(q)
    cx, cy, _, sx, sy, _ = _BELT
    return bool(P[:, 0].max() > cx - sx / 2 and P[:, 0].min() < cx + sx / 2
                and P[:, 1].max() > cy - sy / 2 and P[:, 1].min() < cy + sy / 2)


def in_hand(q: np.ndarray, obj_pos: np.ndarray) -> np.ndarray:
    """(y, z) em que o eixo VERTICAL do objeto cruza o plano x = 0 da mão."""
    R, p = hand_pose(q)
    v = R.T @ (np.asarray(obj_pos, float) - p)
    up = R[2]
    return (v - up * v[0] / up[0])[1:]


def _flange(azimuth: float, xy, yz, bottom_z: float) -> tuple[np.ndarray, np.ndarray]:
    """Flange (base do robô) que põe o eixo vertical em `xy` no ponto `yz` da
    mão, com o ponto mais baixo da mão em `bottom_z`."""
    R = hand_rotation(azimuth)
    p = -(R @ np.array([0.0, *yz]))
    p[:2] += xy
    p[2] = bottom_z + HAND_DROP
    Rf = R @ _T_FLANGE_HAND[:3, :3].T
    return Rf, p - Rf @ _T_FLANGE_HAND[:3, 3] - [0.0, 0.0, ROBOT_BASE_Z]


def _solve(pose, what: str) -> np.ndarray:
    """Ramo da IK mais perto da postura da pega (junta 1 livre)."""
    sols = ik_flange(*pose)
    if not sols:
        raise RuntimeError(f'{what}: fora do alcance do braço')
    q = min(sols, key=lambda s: np.abs(s[1:] - GRASP_POSTURE[1:]).max())
    if np.abs(q[1:] - GRASP_POSTURE[1:]).max() > math.radians(60.0):
        raise RuntimeError(f'{what}: só alcançável com outra postura do braço')
    return q


def _line(q: np.ndarray, poses, what: str) -> list[np.ndarray]:
    """Juntas ao longo de poses vizinhas, contínuas a partir de `q`."""
    out = []
    for R, p in poses:
        sol = ik_flange(R, p, q)
        if not sol or np.abs(sol[0] - q).max() > 0.5:
            raise RuntimeError(f'{what}: a reta não tem solução contínua')
        q = sol[0]
        out.append(q)
    return out


@dataclass(frozen=True)
class PickPlan:
    """Caminho de juntas da pega; cada lista começa DEPOIS do ponto anterior."""
    above: np.ndarray       # mão aberta, acima da entrada
    descend: list           # até o objeto estar na boca da mão
    engage: list            # de lado, até a palma
    lift: list              # para cima, com o objeto


def plan_pick(obj: str, obj_pos, extra_descent: float = 0.0) -> PickPlan:
    """Pega do objeto em pé com o centro em `obj_pos` (mundo).
    `extra_descent` baixa (+) ou sobe (−) a mão, sem passar de 2 mm do apoio."""
    x, y, z = (float(v) for v in obj_pos)
    az = math.atan2(y, x)
    gap = max(0.002, BELT_CLEARANCE - extra_descent)
    bottom = z - PICK_OBJ_BBOX[obj][5] / 2 + gap
    what = f'pega de {obj} em ({x:.3f}, {y:.3f})'

    def at(yz, dz=0.0):
        return _flange(az, (x, y), yz, bottom + dz)

    mouth, grasp = np.array(MOUTH[obj]), np.array(GRASP[obj])
    q_mouth = _solve(at(mouth), what)
    up = np.linspace(0.0, LIFT, 11)
    rise = _line(q_mouth, [at(mouth, dz) for dz in up[1:]], what)
    engage = _line(q_mouth, [at(mouth + u * (grasp - mouth))
                             for u in np.linspace(0.0, 1.0, 9)[1:]], what)
    lift = _line(engage[-1], [at(grasp, dz) for dz in up[1:]], what)
    # Na pega a mão chega a `gap` da esteira de propósito; nada pode passar disso.
    for q in (q_mouth, engage[-1]):
        d, who = clearance(q, _OPEN_PTS)
        if d < gap - 0.002:
            raise RuntimeError(f'{what}: {who} a {d * 1000:.0f} mm')
    return PickPlan(above=rise[-1], descend=rise[-2::-1] + [q_mouth],
                    engage=engage, lift=lift)


def place_pose(obj: str) -> np.ndarray:
    """Mão logo acima da borda da caixa do objeto, com ele no centro dela."""
    cx, cy, cz, _, _, sz = BIN_BBOX[OBJ_BIN[obj]]
    return _solve(_flange(math.atan2(cy, cx), (cx, cy), GRASP[obj],
                          cz + sz / 2 + BIN_CLEARANCE), f'caixa de {obj}')


def route(q_from: np.ndarray, q_to: np.ndarray) -> list[np.ndarray]:
    """Caminho em juntas sem encostar em nada: direto; senão, ajeita a postura
    e depois gira a base; senão, o contrário. RuntimeError se nenhum serve."""
    q_from, q_to = np.asarray(q_from, float), np.asarray(q_to, float)
    turn_last = np.r_[q_from[0], q_to[1:]]
    turn_first = np.r_[q_to[0], q_from[1:]]
    worst = ''
    for via in ([], [turn_last], [turn_first]):
        pts = [q_from]
        for q in (*via, q_to):
            n = max(1, math.ceil(np.abs(q - pts[-1]).max() / math.radians(5.0)))
            pts += [pts[-1] + (q - pts[-1]) * u for u in np.linspace(0, 1, n + 1)[1:]]
        d = [clearance(q, _OPEN_PTS) for q in pts]
        # Quem já parte perto de algo só não pode chegar mais perto.
        limit = min(MIN_CLEARANCE, d[0][0]) - 0.002
        low = min(d)
        if low[0] >= limit:
            return pts[1:]
        worst = f'{low[1]} a {low[0] * 1000:.0f} mm'
    raise RuntimeError(f'sem caminho livre ({worst}). Leve o braço para um '
                       f'lugar aberto pelo painel e tente de novo.')


def rise(q: np.ndarray, height: float = LIFT) -> list[np.ndarray]:
    """Sobe a mão na vertical, sem girar, até `height` (ou até onde alcança)."""
    T = fk_links(q)[0, 5]
    out: list[np.ndarray] = []
    for dz in np.linspace(0.0, height, 11)[1:]:
        sol = ik_flange(T[:3, :3], T[:3, 3] + [0.0, 0.0, dz], out[-1] if out else q)
        if not sol or np.abs(sol[0] - (out[-1] if out else q)).max() > 0.5:
            break
        out.append(sol[0])
    return out
