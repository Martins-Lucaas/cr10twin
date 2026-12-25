"""
hand_model.py — mão COVVI em LOTE (torch): caixas de colisão reais por falange.

Usa as mesmas cadeias URDF de `kinematics._FINGER_CHAINS` (já validadas) e as
caixas de `hand_colliders`, as mesmas do Gazebo. Tudo no frame hand_base_link
(+y = dedos, +z = frente da palma / sentido de aproximação).

Ordem dos drivers: Thumb, Index, Middle, Ring, Little, Rotate.
"""
from __future__ import annotations

import numpy as np
import torch

from ..hand_colliders import _THUMB_BAR, GRIP_LINKS, HAND_BOXES, LINK_CHAIN
from ..kinematics import _FINGER_CHAINS, HAND_LOWER, _make_T

DRIVERS = ('Thumb', 'Index', 'Middle', 'Ring', 'Little', 'Rotate')
FINGERS = ('Thumb', 'Index', 'Middle', 'Ring', 'Little')
LOWER = torch.tensor([HAND_LOWER[d] for d in DRIVERS], dtype=torch.float32)
UPPER = torch.ones(6)


def _T12(m) -> torch.Tensor:
    T = torch.eye(4, dtype=torch.float64)
    T[:3, :3] = torch.tensor(m[:9], dtype=torch.float64).reshape(3, 3)
    T[:3, 3] = torch.tensor(m[9:], dtype=torch.float64)
    return T


def _rot(axis: torch.Tensor, theta: torch.Tensor) -> torch.Tensor:
    """Rodrigues em lote: axis (3,), theta (B,) → (B,4,4)."""
    k = axis / (axis.norm() + 1e-12)
    K = torch.tensor([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]],
                     dtype=theta.dtype, device=theta.device)
    c = torch.cos(theta)[:, None, None]
    s = torch.sin(theta)[:, None, None]
    R = torch.eye(3, dtype=theta.dtype, device=theta.device) + s * K + (1 - c) * (K @ K)
    T = torch.eye(4, dtype=theta.dtype, device=theta.device).repeat(theta.shape[0], 1, 1)
    T[:, :3, :3] = R
    return T


class HandModel:
    def __init__(self, device: torch.device | str = 'cpu'):
        self.dev = torch.device(device)
        self.dt = torch.float32
        self.chains = {}
        for f in FINGERS:
            ch = _FINGER_CHAINS[f]
            steps = []
            for (M, axis, mult, off, drv) in ch['steps']:
                steps.append((_T12(M).to(self.dev, self.dt),
                              torch.tensor(axis, dtype=self.dt, device=self.dev),
                              float(mult), float(off), DRIVERS.index(drv)))
            self.chains[f] = steps
        # T_k(0) para cada dedo/k
        self._T0 = {}
        z = torch.zeros(1, 6, dtype=self.dt, device=self.dev)
        for f in FINGERS:
            for k in range(1, len(self.chains[f]) + 1):
                self._T0[(f, k)] = torch.linalg.inv(self._chain(f, k, z)[0])
        self.half = torch.tensor([b[3] for b in HAND_BOXES],
                                 dtype=self.dt, device=self.dev) / 2
        self.T0_box = torch.tensor(np.stack([_make_T(b[2], b[4]) for b in HAND_BOXES]),
                                   dtype=self.dt, device=self.dev)
        self.palm = [i for i, b in enumerate(HAND_BOXES) if b[1] == 'hand_base_link']
        # Caixas que se movem ao fechar cada dedo (o chassi do polegar só gira
        # com o Rotate).
        self.finger_boxes = {f: [i for i, b in enumerate(HAND_BOXES)
                                 if b[1].startswith(f.lower())
                                 and b[1] != 'thumb_chassis'] for f in FINGERS}
        # 27 pontos por caixa (centro, 8 cantos, 6 faces, 12 arestas) — em coords unitárias
        u = []
        for sx in (-1, 0, 1):
            for sy in (-1, 0, 1):
                for sz in (-1, 0, 1):
                    u.append((sx, sy, sz))
        self.unit = torch.tensor(u, dtype=self.dt, device=self.dev)      # (27,3)

    def _chain(self, f: str, k: int, drv: torch.Tensor) -> torch.Tensor:
        T = torch.eye(4, dtype=self.dt, device=drv.device).repeat(drv.shape[0], 1, 1)
        for (M, axis, mult, off, di) in self.chains[f][:k]:
            q = mult * drv[:, di] + off
            T = T @ M.to(drv.device) @ _rot(axis.to(drv.device), q)
        return T

    def _link(self, link: str, drv: torch.Tensor) -> torch.Tensor:
        """Pose do elo (B,4,4), como hand_colliders._link_pose."""
        if link == 'hand_base_link':
            return torch.eye(4, dtype=self.dt, device=drv.device).expand(len(drv), 4, 4)
        if link == 'thumb_link':
            p, axis, mult = _THUMB_BAR
            T = torch.eye(4, dtype=self.dt, device=drv.device)
            T[:3, 3] = torch.tensor(p, dtype=self.dt)
            R = _rot(torch.tensor(axis, dtype=self.dt, device=drv.device), mult * drv[:, 0])
            return self._link('thumb_chassis', drv) @ T @ R @ torch.linalg.inv(T)
        f, k = LINK_CHAIN[link]
        return self._chain(f, k, drv) @ self._T0[(f, k)].to(drv.device)

    def box_poses(self, drv: torch.Tensor):
        """drv (B,6) → centros (B,NB,3), rotações (B,NB,3,3)."""
        links = {link: self._link(link, drv) for link in GRIP_LINKS}
        T = torch.stack([links[b[1]] for b in HAND_BOXES], 1) @ self.T0_box.to(drv.device)
        return T[..., :3, 3], T[..., :3, :3]

    def box_points(self, C, R):
        """Pontos de superfície/vol. de cada caixa: (B,NB,27,3)."""
        loc = self.unit[None, None] * self.half[None, :, None, :]       # (1,NB,27,3)
        return torch.einsum('bnij,bnpj->bnpi', R, loc.expand(C.shape[0], -1, -1, -1)) + C[:, :, None, :]

    def tips(self, drv: torch.Tensor) -> dict:
        """Pontas reais (mesma FK de kinematics.hand_fk) — usado nos testes."""
        out = {}
        for f in FINGERS:
            ch = _FINGER_CHAINS[f]
            T = self._chain(f, len(ch['steps']), drv) @ _T12(ch['post']).to(self.dev, self.dt)
            tip = torch.tensor(ch['tip'], dtype=self.dt, device=self.dev)
            out[f] = T[:, :3, :3] @ tip + T[:, :3, 3]
        return out
