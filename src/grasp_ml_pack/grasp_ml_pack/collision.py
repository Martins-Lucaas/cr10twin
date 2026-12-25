"""
collision.py — geometria de colisão compartilhada (mundo + links).

Centraliza:
  • WORLD_OBSTACLES — bbox de cada obstáculo estático (esteira, caixas,
    paredes, câmera, prateleira, pedestal).
  • LINK_STL_BOUNDS — bbox dos STLs dos links do CR10 em frame local.
  • PICK_OBJ_BBOX  — bbox dos objetos picáveis (frasco/tubo/ampola).
  • BIN_BBOX       — bbox externo das caixas de entrega.
  • `clearance`: menor distância de braço, acoplador E MÃO a tudo isso.

Reutilizado por `grasp_strategy.py`, `grasp_executor.py`, `object_detector.py`
e `manual_control_node.py`. Não tem dependências ROS.
"""

from __future__ import annotations

import numpy as np

from .kinematics import fk_links

# Altura do base_link do robô no world frame.
ROBOT_BASE_Z: float = 0.405


# Bounding boxes dos links STL (frame local, m)
LINK_STL_BOUNDS: dict[str, tuple] = {
    'base_link': (-0.139, +0.093, -0.093, +0.093,  0.000, +0.093),
    'Link1':     (-0.077, +0.077, -0.102, +0.077, -0.097, +0.109),
    'Link2':     (-0.669, +0.077, -0.077, +0.077, +0.102, +0.302),
    'Link3':     (-0.614, +0.061, -0.061, +0.061, -0.023, +0.124),
    'Link4':     (-0.046, +0.046, -0.068, +0.089, -0.067, +0.046),
    'Link5':     (-0.046, +0.046, -0.101, +0.067, -0.057, +0.046),
    'Link6':     (-0.045, +0.045, -0.055, +0.045, -0.042,  0.000),
}


# Objetos picáveis (world frame, cx cy cz sx sy sz)
PICK_OBJ_BBOX: dict[str, tuple] = {
    'frasco': (0.75, 0.00, 0.851, 0.050, 0.050, 0.090),
    'tubo':   (0.75, 0.00, 0.866, 0.030, 0.030, 0.120),
    'ampola': (0.75, 0.00, 0.844, 0.015, 0.015, 0.075),
}


# Caixas de entrega (world frame)
BIN_BBOX: dict[str, tuple] = {
    'box1': (-0.05, 0.65, 0.603, 0.270, 0.260, 0.205),
    'box2': ( 0.25, 0.65, 0.603, 0.270, 0.260, 0.205),
    'box3': ( 0.55, 0.65, 0.603, 0.270, 0.260, 0.205),
}


# Obstáculos estáticos (world frame, AABB)
WORLD_OBSTACLES: dict[str, tuple] = {
    'robot_pedestal':  ( 0.00,  0.00, 0.1875, 0.180, 0.180, 0.375),
    'belt_frame':      ( 0.95,  0.00, 0.400,  0.800, 0.360, 0.800),
    'belt_surface':    ( 0.95,  0.00, 0.803,  0.780, 0.340, 0.006),
    'belt_leg_front':  ( 0.65,  0.00, 0.200,  0.050, 0.300, 0.400),
    'belt_leg_back':   ( 1.25,  0.00, 0.200,  0.050, 0.300, 0.400),
    'camera_column':   ( 1.45,  0.00, 0.900,  0.040, 0.040, 1.800),
    'camera_arm':      ( 1.35,  0.00, 1.750,  0.200, 0.030, 0.030),
    'sort_shelf_body': ( 0.25,  0.65, 0.240,  0.860, 0.300, 0.480),
    'sort_shelf_top':  ( 0.25,  0.65, 0.493,  0.860, 0.300, 0.014),
    'wall_back':       ( 0.50, -0.90, 1.250,  3.000, 0.080, 2.500),
    'wall_left':       (-0.90,  0.30, 1.250,  0.080, 2.800, 2.500),
}


# Folga em metros (braço + acoplador + mão)
_SOLIDS = {**WORLD_OBSTACLES, **BIN_BBOX, 'camera': (1.25, 0.0, 1.70, 0.12, 0.12, 0.12)}
_grid = np.stack(np.meshgrid(np.linspace(0, 1, 7), np.linspace(0, 1, 4),
                             np.linspace(0, 1, 4), indexing='ij'), -1).reshape(-1, 3)
_LINK_POINTS = []
for _i in range(1, 7):
    _b = np.array(LINK_STL_BOUNDS[f'Link{_i}']).reshape(3, 2)
    _LINK_POINTS.append(_b[:, 0] + _grid * (_b[:, 1] - _b[:, 0]))
_COUPLER_POINTS = np.array(
    [[0.0375 * np.cos(a), 0.0375 * np.sin(a), z]
     for a in np.linspace(0, 2 * np.pi, 12, endpoint=False)
     for z in (0.0, 0.0277, 0.0555)])


def clearance(q: np.ndarray, hand_pts: np.ndarray) -> tuple[float, str]:
    """Menor distância (m) do robô ao mundo na configuração `q`, e entre quem.

    `hand_pts`: pontos da mão em hand_base_link (hand_colliders.hand_points).
    Negativa = dentro do obstáculo. `belt_frame` conta: no Gazebo é só visual,
    na bancada é a esteira.
    """
    links = fk_links(q)[0]
    T6 = links[5]
    # flange → hand_base_link: acoplador de 55,46 mm e Rx(90°)
    hand = np.column_stack([hand_pts[:, 0], -hand_pts[:, 2], hand_pts[:, 1] + 0.05546])
    bodies = [(f'Link{i + 1}', p, links[i]) for i, p in enumerate(_LINK_POINTS)]
    bodies += [('acoplador', _COUPLER_POINTS, T6), ('mão', hand, T6)]
    best = (np.inf, '')
    for body, pts, T in bodies:
        P = pts @ T[:3, :3].T + T[:3, 3] + [0.0, 0.0, ROBOT_BASE_Z]
        for name, box in _SOLIDS.items():
            if name == 'robot_pedestal' and body in ('Link1', 'Link2'):
                continue        # vizinhos por montagem
            d = np.abs(P - box[:3]) - np.array(box[3:]) / 2
            dist = (np.linalg.norm(np.maximum(d, 0), axis=1)
                    + np.minimum(d.max(1), 0)).min()
            if dist < best[0]:
                best = (float(dist), f'{body} × {name}')
    return best
