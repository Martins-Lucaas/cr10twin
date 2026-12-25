"""
grasp_strategy.py — como a célula pega frasco, tubo e ampola.

Cada objeto tem a sua pega. As três seguram só por contato e atrito:

    frasco  palm_grip       palma para baixo: a mão desce por cima, com o frasco
                            sob a palma, e os cinco dedos fecham em volta dele.
    tubo    claw_grip       palma na vertical e polegar para cima: a mão desce ao
                            lado do tubo, encosta a palma, fecha o punho e põe o
                            polegar por cima.
    ampola  fingertip_grip  palma para baixo e dedos inclinados: a ponta do
                            polegar e a polpa do indicador se fecham na ampola;
                            os outros dedos ficam abertos.

Nada encosta no objeto antes de fechar, e a mão nunca toca a esteira. Os dedos
apontam sempre para fora da base do robô: as três pegas, as caixas e a HOME são
a MESMA postura do braço com as juntas 1 e 6 giradas, sem troca de ramo no
caminho.

Os números vieram de ensaios no Gazebo (doc/estrategia_de_pega.md). Só numpy;
quem move o robô é o grasp_executor.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .collision import (BIN_BBOX, PICK_OBJ_BBOX, ROBOT_BASE_Z, WORLD_OBSTACLES,
                        clearance)
from .hand_colliders import hand_points
from .kinematics import HAND_LIMITS, HAND_LOWER, fk_links, ik_flange

# Postura do braço com o polegar para BAIXO, cotovelo para cima e mão à frente;
# cada pega gira a junta 6 a partir dela. HOME é ela com a junta 1 girada para o
# lado livre: fora da imagem da câmera, a 19 cm de tudo.
GRASP_POSTURE = np.radians([-31.0, 10.0, -97.0, -106.0, -60.0, -83.0])
HOME_DEG = (-150.0, 10.0, -97.0, -106.0, -60.0, -83.0)
HOME_Q = np.radians(HOME_DEG)

_BELT = WORLD_OBSTACLES['belt_surface']
BELT_TOP_Z = _BELT[2] + _BELT[5] / 2

LIFT = 0.17                         # subida acima da pega (e altura de entrada)
BIN_CLEARANCE = 0.020               # mão e objeto ↔ borda da caixa ao soltar
MIN_CLEARANCE = 0.015               # braço e mão ↔ mundo fora da pega


@dataclass(frozen=True)
class Grip:
    """A pega de um objeto. Dedos em rad do driver; `mouth` e `grasp` são o
    centro do objeto em hand_base_link (m; +x polegar, +y dedos, +z palma) no fim
    da descida e na hora de fechar."""
    name: str
    roll: float         # mão em torno dos dedos (°): 0 palma para baixo, -90 polegar para cima
    slope: float        # dedos abaixo da horizontal (°)
    open_hand: dict
    close: tuple        # passos do fechamento, em ordem
    mouth: tuple
    grasp: tuple
    spare: float        # quanto ainda pode descer sem tocar em nada (m)

    @property
    def down(self) -> np.ndarray:
        """A vertical, para baixo, em hand_base_link."""
        r, s = math.radians(self.roll), math.radians(self.slope)
        return np.array([math.sin(r) * math.cos(s), math.sin(s),
                         math.cos(r) * math.cos(s)])


_FIST = {**HAND_LIMITS, 'Thumb': HAND_LOWER['Thumb'], 'Rotate': 0.0}

GRIPS = {
    'frasco': Grip(
        'palm_grip', roll=0.0, slope=5.0,
        open_hand={**HAND_LOWER, 'Thumb': 0.22, 'Rotate': 0.8},
        close=({**HAND_LIMITS, 'Rotate': 0.9},),
        mouth=(-.004, .077, .056), grasp=(-.004, .077, .056), spare=.002),
    'tubo': Grip(
        'claw_grip', roll=-90.0, slope=0.0,
        open_hand=dict(HAND_LOWER),
        close=(_FIST, {**_FIST, 'Thumb': 0.9, 'Rotate': 0.4}),
        mouth=(.007, .077, .088), grasp=(.007, .077, .018), spare=.005),
    'ampola': Grip(
        'fingertip_grip', roll=0.0, slope=31.0,
        open_hand={**HAND_LOWER, 'Thumb': 0.46, 'Index': 0.18, 'Rotate': 0.9},
        close=({**HAND_LOWER, 'Thumb': 0.76, 'Index': 0.50, 'Rotate': 0.9},),
        mouth=(.0275, .128, .050), grasp=(.0275, .128, .050), spare=.006),
}

OBJ_BIN = {'frasco': 'box1', 'tubo': 'box2', 'ampola': 'box3'}

_T_FLANGE_HAND = np.array([[1.0, 0.0, 0.0, 0.0],      # acoplador + Rx(90°)
                           [0.0, 0.0, -1.0, 0.0],
                           [0.0, 1.0, 0.0, 0.05546],
                           [0.0, 0.0, 0.0, 1.0]])


def held_points(obj: str) -> np.ndarray:
    """Superfície do objeto preso na mão, em hand_base_link."""
    _, _, _, width, _, height = PICK_OBJ_BBOX[obj]
    down = GRIPS[obj].down
    side = np.cross(down, [0.0, 1.0, 0.0])
    side /= np.linalg.norm(side)
    a = np.linspace(0.0, 2 * np.pi, 16, endpoint=False)[:, None]
    ring = width / 2 * (np.cos(a) * side + np.sin(a) * np.cross(down, side))
    return np.vstack([GRIPS[obj].grasp + ring + z * down
                      for z in np.linspace(-height / 2, height / 2, 9)])


_OPEN_PTS = {obj: hand_points(g.open_hand) for obj, g in GRIPS.items()}
_ANY_PTS = np.vstack([*_OPEN_PTS.values()])


def hand_rotation(azimuth: float, grip: Grip) -> np.ndarray:
    """Orientação da mão em `grip`, com os dedos para `azimuth` (mundo).
    Colunas: x lado do polegar, y dedos, z frente da palma."""
    down = grip.down
    ahead = np.array([0.0, 1.0, 0.0]) - down * down[1]
    ahead /= np.linalg.norm(ahead)
    c, s = math.cos(azimuth), math.sin(azimuth)
    world = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return world @ np.stack([ahead, np.cross(ahead, down), -down])


def hand_pose(q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(R, p) de hand_base_link no mundo."""
    T = fk_links(q)[0, 5] @ _T_FLANGE_HAND
    return T[:3, :3], T[:3, 3] + [0.0, 0.0, ROBOT_BASE_Z]


def hand_bottom(q: np.ndarray, pts: np.ndarray) -> float:
    """Altura do mais baixo dos pontos `pts` da mão (mundo, m)."""
    R, p = hand_pose(q)
    return float((pts @ R[2]).min() + p[2])


def over_belt(q: np.ndarray, pts: np.ndarray = _ANY_PTS) -> bool:
    """A mão está sobre a esteira (ou encostada nela de lado)?"""
    R, p = hand_pose(q)
    P = pts @ R.T + p
    cx, cy, _, sx, sy, _ = _BELT
    return bool(P[:, 0].max() > cx - sx / 2 and P[:, 0].min() < cx + sx / 2
                and P[:, 1].max() > cy - sy / 2 and P[:, 1].min() < cy + sy / 2)


def _flange(azimuth: float, grip: Grip, centre, pos) -> tuple[np.ndarray, np.ndarray]:
    """Flange (base do robô) que põe em `pos` (mundo) o ponto `centre` da mão."""
    R = hand_rotation(azimuth, grip)
    p = np.asarray(pos, float) - R @ centre
    Rf = R @ _T_FLANGE_HAND[:3, :3].T
    return Rf, p - Rf @ _T_FLANGE_HAND[:3, 3] - [0.0, 0.0, ROBOT_BASE_Z]


def _solve(pose, grip: Grip, what: str) -> np.ndarray:
    """Ramo da IK mais perto da postura da pega (junta 1 livre)."""
    sols = ik_flange(*pose)
    if not sols:
        raise RuntimeError(f'{what}: fora do alcance do braço')
    ref = GRASP_POSTURE[1:] + [0.0, 0.0, 0.0, 0.0, math.radians(90.0 - grip.roll)]
    q = min(sols, key=lambda s: np.abs(s[1:] - ref).max())
    if np.abs(q[1:] - ref).max() > math.radians(60.0):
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
    descend: list           # até o objeto estar entre os dedos (ou à frente da palma)
    engage: list            # de lado, até a palma; vazia se a pega vem só de cima
    lift: list              # para cima, com o objeto


def plan_pick(obj: str, obj_pos, extra_descent: float = 0.0) -> PickPlan:
    """Pega do objeto em pé com o centro em `obj_pos` (mundo).
    `extra_descent` baixa (+) ou sobe (−) a mão, até onde nada encosta."""
    grip, pos = GRIPS[obj], np.asarray(obj_pos, float)
    az = math.atan2(pos[1], pos[0])
    what = f'pega de {obj} em ({pos[0]:.3f}, {pos[1]:.3f})'
    lower = grip.down * min(extra_descent, grip.spare)
    mouth, grasp = grip.mouth - lower, grip.grasp - lower

    def at(centre, dz=0.0):
        return _flange(az, grip, centre, pos + [0.0, 0.0, dz])

    q_mouth = _solve(at(mouth), grip, what)
    up = np.linspace(0.0, LIFT, 11)[1:]
    rise = _line(q_mouth, [at(mouth, dz) for dz in up], what)
    engage = []
    if grip.mouth != grip.grasp:
        engage = _line(q_mouth, [at(mouth + u * (grasp - mouth))
                                 for u in np.linspace(0.0, 1.0, 9)[1:]], what)
    q_grasp = engage[-1] if engage else q_mouth
    lift = _line(q_grasp, [at(grasp, dz) for dz in up], what)
    for q in (q_mouth, q_grasp):
        d, who = clearance(q, _OPEN_PTS[obj])
        if d < 0.001:
            raise RuntimeError(f'{what}: {who} a {d * 1000:.0f} mm')
    return PickPlan(above=rise[-1], descend=rise[-2::-1] + [q_mouth],
                    engage=engage, lift=lift)


def place_pose(obj: str) -> np.ndarray:
    """Objeto no centro da caixa dele, com ele e a mão logo acima da borda."""
    grip = GRIPS[obj]
    cx, cy, cz, _, _, sz = BIN_BBOX[OBJ_BIN[obj]]
    pts = np.vstack([held_points(obj), _OPEN_PTS[obj],
                     *(hand_points(step) for step in grip.close)])
    drop = ((pts - grip.grasp) @ grip.down).max()       # abaixo do centro do objeto
    return _solve(_flange(math.atan2(cy, cx), grip, grip.grasp,
                          (cx, cy, cz + sz / 2 + BIN_CLEARANCE + drop)),
                  grip, f'caixa de {obj}')


def route(q_from: np.ndarray, q_to: np.ndarray, pts: np.ndarray) -> list[np.ndarray]:
    """Caminho em juntas sem encostar em nada, com a mão (e o que ela leva) em
    `pts`: direto; senão, ajeita a postura e depois gira a base; senão, o
    contrário. RuntimeError se nenhum serve."""
    q_from, q_to = np.asarray(q_from, float), np.asarray(q_to, float)
    turn_last = np.r_[q_from[0], q_to[1:]]
    turn_first = np.r_[q_to[0], q_from[1:]]
    worst = ''
    for via in ([], [turn_last], [turn_first]):
        path = [q_from]
        for q in (*via, q_to):
            n = max(1, math.ceil(np.abs(q - path[-1]).max() / math.radians(5.0)))
            path += [path[-1] + (q - path[-1]) * u for u in np.linspace(0, 1, n + 1)[1:]]
        d = [clearance(q, pts) for q in path]
        # Quem já parte perto de algo só não pode chegar mais perto.
        limit = min(MIN_CLEARANCE, d[0][0]) - 0.002
        low = min(d)
        if low[0] >= limit:
            return path[1:]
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
