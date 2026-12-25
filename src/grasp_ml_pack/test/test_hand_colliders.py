"""As caixas de colisão da mão são a mão: cobrem as malhas, sem sobrar, e chegam
ao Gazebo com o atrito e a rigidez pedidos."""

import importlib.util
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from grasp_ml_pack.hand_colliders import GRIP_LINKS, HAND_BOXES
from grasp_ml_pack.kinematics import _make_T

PACOTE = Path(__file__).resolve().parents[1]
MALHAS = PACOTE.parent / 'hand_pack' / 'urdf' / 'linear_meshes'
pytestmark = pytest.mark.skipif(not MALHAS.is_dir(), reason='sem as malhas da mão')
# Em repouso todo elo da mão tem o frame de hand_base_link: as caixas se somam.
TODAS = [(c, s, r) for _, _, c, s, r in HAND_BOXES]


def malha(elo, n=3000):
    """Pontos sobre a malha do elo (m)."""
    rng = np.random.default_rng(0)
    nome = {'hand_base_link': 'base_link'}.get(elo, elo)
    b = (MALHAS / f'right_{nome}.STL').read_bytes()
    k, = struct.unpack('<I', b[80:84])
    T = np.frombuffer(b[84:84 + 50 * k], dtype=np.dtype(
        [('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))['v'] * 1e-3
    area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
    T = T[rng.choice(k, n, p=area / area.sum())]
    w = rng.dirichlet((1, 1, 1), n)
    return np.einsum('ij,ijk->ik', w, T)


def distancia(P, caixas):
    """Dos pontos à união das caixas; negativa = dentro."""
    d = []
    for c, s, r in caixas:
        M = _make_T(c, r)
        q = np.abs((P - M[:3, 3]) @ M[:3, :3]) - np.array(s) / 2
        d.append(np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0))
    return np.min(d, 0)


def superficie(caixas, n=600):
    rng = np.random.default_rng(1)
    out = []
    for c, s, r in caixas:
        p, eixo = (rng.random((n, 3)) - 0.5) * s, rng.integers(3, size=n)
        p[np.arange(n), eixo] = np.sign(p[np.arange(n), eixo]) * np.array(s)[eixo] / 2
        M = _make_T(c, r)
        out.append(p @ M[:3, :3].T + M[:3, 3])
    P = np.vstack(out)
    return P[distancia(P, caixas) > -1e-4]


@pytest.mark.parametrize('elo', sorted(GRIP_LINKS))
def test_as_caixas_sao_a_mao(elo):
    P = malha(elo)
    assert np.percentile(distancia(P, TODAS), 99) < 0.004       # nada fica de fora
    S = superficie([(c, s, r) for _, k, c, s, r in HAND_BOXES if k == elo])
    folga = np.linalg.norm(S[:, None] - P[None], axis=2).min(1)
    assert np.median(folga) < 0.0045        # e não sobra (as antigas: 7–39 mm)


@pytest.mark.skipif(not shutil.which('gz'), reason='sem Gazebo')
def test_o_contato_chega_ao_gazebo(tmp_path):
    spec = importlib.util.spec_from_file_location(
        'cell_launch', PACOTE / 'launch' / 'conveyor_cell.launch.py')
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    try:
        urdf, _ = launch._build_robot_urdf()
    except LookupError as exc:              # pacote não compilado
        pytest.skip(str(exc))
    arq = tmp_path / 'cel.urdf'
    arq.write_text(urdf)
    sdf = subprocess.run(['gz', 'sdf', '-p', str(arq)], capture_output=True,
                         text=True, timeout=60).stdout
    vistas = set()
    for col in ET.fromstring(sdf[sdf.index('<sdf'):]).iter('collision'):
        nome = max((n for n, elo, *_ in HAND_BOXES
                    if f'{elo}_collision_{n}' in col.get('name')), key=len, default=None)
        if nome is None:
            continue
        vistas.add(nome)
        ode = {k: col.findtext(f'surface/{k}') for k in
               ('friction/ode/mu', 'contact/ode/kp', 'contact/ode/kd')}
        assert [float(v or 0) for v in ode.values()] == [2.5, 5e4, 500.0], (nome, ode)
    assert vistas == {n for n, *_ in HAND_BOXES}
