"""A mão vestida tem de ser a de cad/mao_covvi_tatil, sem a eletrônica
tátil: mesmas peças, no mesmo lugar, com a mão aberta e fechada."""
import os
import re
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from ament_index_python.packages import get_package_share_directory
from touch_pack import urdf_scene as us
from hand_pack.hand_shell import FOLDS, RIGID_PARTS, dress_hand

_CAD_SDF = os.path.join(
    os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'cad',
    'mao_covvi_tatil', 'modelo', 'mao_covvi_tatil', 'model.sdf')
_ELETRONICA = re.compile(
    r'(central|led|no|fita|laco|cobre|sensor|eletrodos|espumas?|reforcos)(_|$)')
_CAD_TO_URDF = np.array([[-1., 0, 0], [0, 0, 1], [0, 1, 0]])
# Motor do CAD → (driver do URDF, junta do URDF com o mesmo ângulo do motor).
_MOTORES = {
    'oposicao_polegar': ('Rotate', '_thumb_chassis_j01'),
    'flexao_polegar': ('Thumb', '_thumb_proximal_j01'),
    'flexao_indicador': ('Index', '_index_proximal_j01'),
    'flexao_medio': ('Middle', '_middle_proximal_j01'),
    'flexao_anelar': ('Ring', '_ring_proximal_j01'),
    'flexao_mindinho': ('Little', '_little_proximal_j01'),
}


@pytest.fixture(scope='module')
def robot():
    path = os.path.join(get_package_share_directory('hand_pack'), 'urdf',
                        'linear_covvi_hand_gazebo.urdf')
    with open(path, encoding='utf-8') as f:
        return ET.fromstring(dress_hand(f.read()))


def test_so_a_mao_vestida_e_visivel(robot):
    malhas = {os.path.basename(m.get('filename'))[:-4]
              for m in robot.findall('link/visual/geometry/mesh')}
    assert malhas == set(RIGID_PARTS) | set(FOLDS)
    assert not [m for m in malhas if _ELETRONICA.match(m)]
    for m in robot.findall('link/visual/geometry/mesh'):
        assert os.path.isfile(m.get('filename').replace('file://', ''))


def test_dobras_seguem_a_falange(robot):
    """No Gazebo (falange) e no RViz (motor) o gomo tem de girar o mesmo."""
    mimic = {j.get('name'): j.find('mimic') for j in robot.findall('joint')}
    ctrl = {j.get('name'): j for j in robot.findall('ros2_control/joint')}
    for dobra in FOLDS:
        nome = f'capa_{dobra}_j'
        par = {p.get('name'): p.text for p in ctrl[nome].findall('param')}
        falange = mimic[par['mimic']]
        assert falange.get('joint') == mimic[nome].get('joint')
        assert float(mimic[nome].get('multiplier')) == pytest.approx(
            float(par['multiplier']) * float(falange.get('multiplier')))


def test_dobras_fixas_nao_criam_juntas(robot):
    """A célula de pega por contato não pode ganhar corpos na física."""
    path = os.path.join(get_package_share_directory('hand_pack'), 'urdf',
                        'linear_covvi_hand_gazebo.urdf')
    with open(path, encoding='utf-8') as f:
        cru = f.read()
    fixa = ET.fromstring(dress_hand(cru, moving_folds=False))

    def moveis(r):
        return [j.get('name') for j in r.findall('joint')
                if j.get('type') != 'fixed']
    assert moveis(fixa) == moveis(ET.fromstring(cru))
    assert len(fixa.findall('link/visual')) == len(robot.findall('link/visual'))
    links = {e.get('name') for e in fixa.findall('link')}
    assert {j.find('parent').get('link') for j in fixa.findall('joint')} <= links


def _poses_cad(q):
    """FK do SDF: {link: T} no referencial do CAD (elos na origem, mão aberta)."""
    model = ET.parse(_CAD_SDF).getroot().find('model')
    out = {'base': np.eye(4)}
    for j in model.findall('joint'):
        if j.get('type') != 'revolute' or j.findtext('child').startswith('laco'):
            continue
        mim = j.find('axis/mimic')
        ang = (q[j.get('name')] if mim is None else
               q[mim.get('joint')] * float(mim.findtext('multiplier')))
        p = np.array([float(v) for v in j.findtext('pose').split()[:3]])
        T = np.eye(4)
        eixo = np.array([float(v) for v in j.findtext('axis/xyz').split()])
        T[:3, :3] = us.axis_angle_to_matrix(eixo, ang)
        T[:3, 3] = p - T[:3, :3] @ p
        out[j.findtext('child')] = out[j.findtext('parent')] @ T
    pecas = {}
    for elo in model.findall('link'):
        for v in elo.findall('visual'):
            if elo.get('name') in out:
                pecas[v.get('name')] = out[elo.get('name')]
    return pecas


@pytest.mark.skipif(not os.path.isfile(_CAD_SDF), reason='sem a pasta cad/')
@pytest.mark.parametrize('fecho', [0.0, 0.5, 1.0])
def test_posicao_bate_com_o_cad(robot, fecho):
    cena = us.parse_urdf(ET.tostring(robot, encoding='unicode'),
                         triangle_budget=None)
    mult = {j.get('name'): float(j.find('mimic').get('multiplier'))
            for j in robot.findall('joint') if j.find('mimic') is not None}
    q_urdf = {drv: fecho for drv, _ in _MOTORES.values()}
    q_cad = {m: fecho * mult[junta] for m, (_, junta) in _MOTORES.items()}
    T_urdf = cena.link_transforms(q_urdf, frame='base_link')
    T_cad = _poses_cad(q_cad)

    tris = {p.link: p.tris for p in cena.parts}
    assert {n for n in T_cad if not _ELETRONICA.match(n)} == \
        set(RIGID_PARTS) | set(FOLDS)
    for peca in [*RIGID_PARTS, *FOLDS]:
        link = f'capa_{peca}'
        pts = tris[link].reshape(-1, 3)[::97]
        real = pts @ T_urdf[link][:3, :3].T + T_urdf[link][:3, 3]
        mesh = robot.find(f"link[@name='{link}']/visual/geometry/mesh")
        cad = us.load_stl(mesh.get('filename')[7:]).reshape(-1, 3)[::97] / 1e3
        cad = cad @ T_cad[peca][:3, :3].T + T_cad[peca][:3, 3]
        assert np.abs(real - cad @ _CAD_TO_URDF.T).max() < 5e-5, peca
