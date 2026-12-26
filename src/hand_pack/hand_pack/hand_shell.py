"""Corpo visual da mão COVVI vestida (capa, dobras e proteções) para o Gazebo.

As malhas são as de cad/mao_covvi_tatil, sem a eletrônica tátil (central, nós,
fitas, sensores). Aquele modelo é SDF do gz-sim; aqui só o corpo é aproveitado,
sobre as juntas que o URDF da mão já tem: os eixos e as razões são os mesmos do
CAD, então controle, colisão e tcp_link não mudam.

Cada peça é um link próprio porque o Gazebo Classic ignora a cor do <visual> do
URDF: só vale a do <gazebo reference>, que é por link.
"""
from __future__ import annotations

import os
import re
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

# CAD (+Z dedos, +Y palma, −X polegar) → URDF da mão (+Y dedos, +Z palma,
# +X polegar): (x, y, z) → (−x, z, y).
_CAD_RPY = '1.570796327 0 3.141592654'

_FINGERS = {'thumb': 'polegar', 'index': 'indicador', 'middle': 'medio',
            'ring': 'anelar', 'little': 'mindinho'}

_RUBBER = '0.165 0.169 0.176'
_FOLD = '0.118 0.122 0.129'
_NYLON = '0.231 0.231 0.227'
_HINGE = '0.184 0.188 0.192'

# Base da mão: `base_link` com a mão sozinha, `hand_base_link` no CR10.
_BASE = ''

# Peças rígidas: malha → (link do URDF que a carrega, cor).
RIGID_PARTS: dict[str, tuple[str, str]] = {
    'base': (_BASE, _RUBBER),
    'chapa': (_BASE, _NYLON),
    'tela': (_BASE, '0.027 0.031 0.039'),
    'tela_icones': (_BASE, '0.835 0.859 0.886'),
    'botao': (_BASE, '0.161 0.161 0.165'),
    'parafusos': (_BASE, '0.078 0.078 0.078'),
    'malha': (_BASE, '0.090 0.094 0.102'),
    'colar': (_BASE, '0.106 0.110 0.118'),
    'acoplamento': (_BASE, '0.290 0.294 0.302'),
    'esferas': (_BASE, '0.831 0.839 0.847'),
    'bossa_lateral': (_BASE, '0.122 0.125 0.133'),
    'botao_lateral': (_BASE, '0.184 0.188 0.200'),
    'polegar_base': ('thumb_chassis', _RUBBER),
}
for _en, _pt in _FINGERS.items():
    RIGID_PARTS[f'{_pt}_proximal'] = (
        f'{_en}_proximal', _RUBBER if _en == 'thumb' else _NYLON)
    RIGID_PARTS[f'junta_{_pt}'] = (f'{_en}_proximal', _HINGE)
    RIGID_PARTS[f'{_pt}_distal'] = (f'{_en}_distal', _NYLON)

# Dobras da borracha: malha → (junta do URDF que ela acompanha, fração do
# ângulo). É o gomo girando só uma parte que imita a capa esticando.
FOLDS: dict[str, tuple[str, float]] = {}
for _k in range(6):
    FOLDS[f'membrana_{_k}'] = ('_thumb_chassis', 1 - (_k + 0.5) / 6)
for _k in range(4):
    FOLDS[f'prega_{_k}'] = ('_thumb_proximal', 1 - (_k + 0.5) / 4)
    for _en, _pt in _FINGERS.items():
        FOLDS[f'anel_{_pt}_{_k}'] = (f'_{_en}_distal', (_k + 0.5) / 4)
        if _en != 'thumb':
            FOLDS[f'dobra_{_pt}_{_k}'] = (f'_{_en}_proximal', (_k + 0.5) / 4)


def _link(mesh: str, color: str, mesh_dir: str, xyz: str = '0 0 0',
          inertial: str = '') -> str:
    path = os.path.join(mesh_dir, f'{mesh}.stl')
    return (
        f'\n  <link name="capa_{mesh}">{inertial}<visual>'
        f'<origin xyz="{xyz}" rpy="{_CAD_RPY}"/><geometry>'
        f'<mesh filename="file://{path}" scale="0.001 0.001 0.001"/></geometry>'
        f'<material name="capa_{mesh}_mat"><color rgba="{color} 1"/></material>'
        f'</visual></link>'
        f'\n  <gazebo reference="capa_{mesh}"><visual><material>'
        f'<ambient>{color} 1</ambient><diffuse>{color} 1</diffuse>'
        f'<specular>0.1 0.1 0.1 1</specular></material></visual></gazebo>')


def dress_hand(urdf: str, moving_folds: bool = True) -> str:
    """Troca os <visual> do mecanismo pelo corpo vestido da prótese.

    Aceita o <robot> inteiro ou só o miolo. `moving_folds=False` prende cada
    gomo ao elo mais próximo, sem junta nova: é o que serve à mão em effort
    (grasp_ml_pack), onde o `mimic` do gazebo_ros2_control não comanda nada, os
    gomos ficariam soltos e 46 juntas a mais derrubariam o passo de 1 ms.
    """
    mesh_dir = os.path.join(
        get_package_share_directory('hand_pack'), 'meshes', 'mao_covvi')
    no_decl = re.sub(r'<\?xml[^>]*\?>', '', urdf)
    # Só <joint> com pai: os do <ros2_control> têm os mesmos nomes.
    joints = {j.get('name'): j for j in
              ET.fromstring(f'<r>{no_decl}</r>').iter('joint')
              if j.find('parent') is not None}
    base = joints['_index_proximal_j_input_joint'].find('parent').get('link')
    urdf = re.sub(r'<visual\b[^>]*>.*?</visual>', '', urdf, flags=re.DOTALL)
    # Sobram vazios os <gazebo reference> que só davam cor ao mecanismo.
    urdf = re.sub(r'<gazebo reference="[^"]+">\s*</gazebo>', '', urdf)

    rigid = dict(RIGID_PARTS)
    if not moving_folds:
        for mesh, (follows, fraction) in FOLDS.items():
            before = joints[f'{follows}_j_input_joint'].find('parent')
            rigid[mesh] = (before.get('link') if fraction < 0.5
                           else follows[1:], _FOLD)

    body = ''
    for mesh, (parent, color) in rigid.items():
        body += _link(mesh, color, mesh_dir)
        body += (f'\n  <joint name="capa_{mesh}_j" type="fixed">'
                 f'<parent link="{parent or base}"/>'
                 f'<child link="capa_{mesh}"/></joint>')

    control = ''
    for mesh, (follows, fraction) in (FOLDS if moving_folds else {}).items():
        fixed, moving = joints[f'{follows}_j_input_joint'], joints[f'{follows}_j01']
        parent = fixed.find('parent').get('link')
        xyz = fixed.find('origin').get('xyz')
        axis = moving.find('axis').get('xyz')
        driver = moving.find('mimic').get('joint')
        mult = fraction * float(moving.find('mimic').get('multiplier'))
        back = ' '.join(f'{-float(v):.9f}' for v in xyz.split())
        body += _link(
            mesh, _FOLD, mesh_dir, back,
            '<inertial><mass value="0.001"/><inertia ixx="1e-9" ixy="0" '
            'ixz="0" iyy="1e-9" iyz="0" izz="1e-9"/></inertial>')
        body += (
            f'\n  <joint name="capa_{mesh}_j" type="revolute">'
            f'<parent link="{parent}"/><child link="capa_{mesh}"/>'
            f'<origin xyz="{xyz}" rpy="0 0 0"/><axis xyz="{axis}"/>'
            f'<limit lower="0" upper="2" effort="1.0" velocity="10"/>'
            f'<mimic joint="{driver}" multiplier="{mult:.8f}"/></joint>'
            # Com peso, o gomo (1 g) cai entre dois comandos do controlador.
            f'\n  <gazebo reference="capa_{mesh}"><gravity>false</gravity>'
            f'</gazebo>')
        # `mimic` aqui faz o próprio gazebo_ros2_control mover o gomo: ele não
        # entra no hand_position_controller nem no MIMIC_LIST. Segue a falange.
        control += (
            f'\n        <joint name="capa_{mesh}_j">'
            f'<command_interface name="position"/>'
            f'<state_interface name="position"/>'
            f'<param name="mimic">{follows}_j01</param>'
            f'<param name="multiplier">{fraction:.8f}</param></joint>')
    return urdf.replace('</ros2_control>',
                        control + '\n    </ros2_control>' + body)
