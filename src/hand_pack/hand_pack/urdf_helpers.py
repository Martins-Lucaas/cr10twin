"""Helpers de pós-processamento do URDF da mão COVVI."""

from __future__ import annotations

import re
from typing import Dict

from hand_pack.hand_shell import dress_hand
from touch_pack.constants import (
    HAND_DRIVER_LOWER_RAD, HAND_DRIVER_UPPER_RAD)


# Limites factíveis das juntas, baseados no manual técnico da COVVI Hand
# (CV-000918-TC Rev. — ~57° de driver dão 102° na ponta do Thumb e 163° na do
# Index, pelo wrap de power-grip da cadeia mimic).
#
# Com `enable_inter_finger_self_collision` ativo (skin + palm em
# self_collide=true), a falange distal NÃO atravessa a palma mesmo no cap.
#
# Os VALORES moram em touch_pack.constants: o clamp aplicado aqui no URDF e a
# conversão que alimenta o Gazebo (`hand_deg_to_driver_rad`) precisam ser o
# mesmo número. Enquanto foram dois, o URDF ceifava em 1,0 rad enquanto a GUI
# mandava até 1,57 — a mão simulada perdia 30% da excursão dos dedos.
HAND_DRIVER_LIMITS: Dict[str, float] = dict(HAND_DRIVER_UPPER_RAD)
HAND_DRIVER_LOWER: Dict[str, float] = dict(HAND_DRIVER_LOWER_RAD)


def clamp_hand_joint_limits(urdf_body: str) -> str:
    """Ajusta ``lower``/``upper`` dos drivers e propaga para os mimics."""
    joint_re = re.compile(r'<joint\b[^>]*?\bname="([^"]+)"[^>]*?>.*?</joint>',
                          re.DOTALL)
    mimic_re = re.compile(
        r'<mimic\s+joint="([^"]+)"\s+multiplier="([-\deE.+]+)"'
        r'(?:\s+offset="[-\deE.+]+")?\s*/>')
    limit_lower_re = re.compile(r'(<limit\b[^/]*?\blower=")([-\deE.+]+)(")')
    limit_upper_re = re.compile(r'(<limit\b[^/]*?\bupper=")([-\deE.+]+)(")')

    def _patch_joint(match: re.Match) -> str:
        jxml = match.group(0)
        jname = match.group(1)

        new_lower: float | None = None
        new_upper: float | None = None
        if jname in HAND_DRIVER_LIMITS:
            new_lower = HAND_DRIVER_LOWER[jname]
            new_upper = HAND_DRIVER_LIMITS[jname]
        else:
            m = mimic_re.search(jxml)
            if m is not None:
                driver = m.group(1)
                mult = float(m.group(2))
                if driver in HAND_DRIVER_LIMITS:
                    a = mult * HAND_DRIVER_LOWER[driver]
                    b = mult * HAND_DRIVER_LIMITS[driver]
                    new_lower, new_upper = (a, b) if a <= b else (b, a)

        if new_upper is None:
            return jxml

        jxml = limit_lower_re.sub(
            lambda lm: f'{lm.group(1)}{new_lower:.8f}{lm.group(3)}',
            jxml, count=1)
        jxml = limit_upper_re.sub(
            lambda lm: f'{lm.group(1)}{new_upper:.8f}{lm.group(3)}',
            jxml, count=1)
        return jxml

    return joint_re.sub(_patch_joint, urdf_body)


# 2) Inércia "fantasma" dos eixos virtuais — pequena & estável
def fix_virtual_link_inertia(urdf_body: str) -> str:
    phantom = (
        r'<inertial>\s*'
        r'<mass value="1"\s*/>\s*'
        r'<inertia ixx="1\.0" ixy="0\.0" ixz="0\.0" iyy="1\.0" iyz="0\.0" izz="1\.0"\s*/>\s*'
        r'</inertial>'
    )
    minimal = (
        '<inertial>'
        '<mass value="0.001"/>'
        '<inertia ixx="1e-9" ixy="0.0" ixz="0.0" iyy="1e-9" iyz="0.0" izz="1e-9"/>'
        '</inertial>'
    )
    return re.sub(phantom, minimal, urdf_body, flags=re.DOTALL)


# 3) Dinâmica das juntas — preensão por contato físico
def stabilize_hand_joints(urdf_body: str) -> str:
    """Patcha damping/friction/effort das revolute joints."""
    def _patch(m: re.Match) -> str:
        jxml = m.group(0)
        if 'type="revolute"' not in jxml:
            return jxml
        is_mimic = '<mimic' in jxml
        damp, fric = (30.0, 10.0) if is_mimic else (5.0, 1.0)
        dyn_tag = f'<dynamics damping="{damp}" friction="{fric}"/>'
        if '<dynamics' in jxml:
            jxml = re.sub(r'<dynamics[^/]*/>', dyn_tag, jxml)
        else:
            jxml = jxml.replace('</joint>',
                                f'      {dyn_tag}\n    </joint>')
        if not is_mimic:
            jxml = re.sub(r'effort="[\d.]+"', 'effort="8.0"', jxml)
        return jxml
    return re.sub(r'<joint\b[^>]*>.*?</joint>', _patch, urdf_body, flags=re.DOTALL)


# 4) Camada de "pele" macia — análoga à luva de silicone IP44 da COVVI
def inject_skin_layer(urdf_body: str, inflate_m: float = 0.002) -> str:
    """Adiciona <collision name="skin"> ao redor de cada falange + palma.

    Args:
        urdf_body: corpo do URDF (sem a tag <robot> externa, ou com — não
            importa: as substituições são por padrão regex local).
        inflate_m: espessura por face da "pele", em metros. Default 2 mm
            (a COVVI publica luva IP44 com perfil similar). Valores típicos:
            0.002 (pacote padrão), 0.003 (envelope mais conservador,
            agravam auto-colisão), 0.001 (pele mínima, cantos ainda
            visíveis ao objeto).
    """
    finger_link_pat = re.compile(
        r'(<link\s+name="(?:thumb|index|middle|ring|little)_(?:proximal|distal)"[^>]*>'
        r'.*?</link>)',
        re.DOTALL)
    box_coll_pat = re.compile(
        r'(<collision>\s*<geometry>\s*<box\s+size="([^"]+)"\s*/>\s*</geometry>'
        r'\s*<origin\s+xyz="([^"]+)"\s+rpy="([^"]+)"\s*/>\s*</collision>)',
        re.DOTALL)

    def _patch_finger_link(m: re.Match) -> str:
        link_xml = m.group(0)
        if '<collision name="skin"' in link_xml:
            return link_xml  # idempotência

        def _patch_collision(cm: re.Match) -> str:
            original = cm.group(1)
            sizes = [float(s) for s in cm.group(2).split()]
            xyz = cm.group(3)
            rpy = cm.group(4)
            inflated = ' '.join(
                f'{s + 2 * inflate_m:.5f}' for s in sizes)
            skin = (
                f'\n        <collision name="skin">'
                f'<geometry><box size="{inflated}"/></geometry>'
                f'<origin xyz="{xyz}" rpy="{rpy}"/>'
                f'</collision>'
            )
            return original + skin

        return box_coll_pat.sub(_patch_collision, link_xml, count=1)

    urdf_body = finger_link_pat.sub(_patch_finger_link, urdf_body)

    # Palma (link 'lisa') — colisão de malha + box-skin aproximado.
    if '<collision name="palm_skin"' not in urdf_body:
        palm_skin = (
            '\n        <collision name="palm_skin">'
            '<geometry><box size="0.085 0.092 0.045"/></geometry>'
            '<origin xyz="0 0.046 0" rpy="0 0 0"/>'
            '</collision>'
        )
        urdf_body = re.sub(
            r'(<link\s+name="lisa">.*?<collision>\s*<geometry>\s*<mesh\b[^>]*?/>'
            r'\s*</geometry>\s*<origin\b[^>]*?/>\s*</collision>)',
            lambda m: m.group(1) + palm_skin,
            urdf_body, count=1, flags=re.DOTALL)

    return urdf_body


# Habilitar colisão ENTRE dedos diferentes: por default, links que
# compartilham junta no URDF não geram contatos entre si (ODE/Gazebo
# suprimem pares "estruturalmente conectados").

FINGER_PHALANGE_LINKS: tuple = tuple(
    f'{f}_{s}'
    for f in ('thumb', 'index', 'middle', 'ring', 'little')
    for s in ('proximal', 'distal')
)
PALM_LINK = 'lisa'

INTER_FINGER_COLLISION_LINKS: tuple = FINGER_PHALANGE_LINKS + (PALM_LINK,)


def enable_inter_finger_self_collision(urdf_body: str) -> str:
    """Ativa ``<self_collide>true</self_collide>`` nas falanges e palma."""
    parts: list[str] = []
    for link in INTER_FINGER_COLLISION_LINKS:
        # Remove qualquer tag self_collide existente (true ou false)
        # para este link.
        pattern = re.compile(
            rf'<gazebo\s+reference="{re.escape(link)}"\s*>'
            rf'\s*<self_collide>\s*(?:true|false)\s*</self_collide>'
            rf'\s*</gazebo>',
            re.DOTALL)
        urdf_body = pattern.sub('', urdf_body)
        parts.append(
            f'    <gazebo reference="{link}">'
            f'<self_collide>true</self_collide>'
            f'</gazebo>')

    block = '\n' + '\n'.join(parts) + '\n'
    if '</robot>' in urdf_body:
        return urdf_body.replace('</robot>', block + '</robot>', 1)
    return urdf_body + block


def apply_all(urdf_body: str, *,
              skin_inflate_m: float = 0.002) -> str:
    """Aplica a pipeline padrão de pós-processamento na ordem correta."""
    # Primeiro: as dobras da capa precisam do amortecimento das outras juntas.
    urdf_body = dress_hand(urdf_body)
    urdf_body = fix_virtual_link_inertia(urdf_body)
    urdf_body = clamp_hand_joint_limits(urdf_body)
    urdf_body = stabilize_hand_joints(urdf_body)
    urdf_body = inject_skin_layer(urdf_body, inflate_m=skin_inflate_m)
    urdf_body = enable_inter_finger_self_collision(urdf_body)
    return urdf_body
