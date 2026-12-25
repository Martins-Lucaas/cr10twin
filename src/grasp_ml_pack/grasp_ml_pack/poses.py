"""
poses.py — o que os botões do painel manual mandam: juntas e limites, poses
prontas do braço e formas prontas da mão.

A pega de frasco, tubo e ampola não está aqui: está em grasp_strategy.py.
"""

from __future__ import annotations


ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6')
HAND_JOINTS = ('Thumb', 'Index', 'Middle', 'Ring', 'Little', 'Rotate')

ARM_LIMITS_DEG = {
    'joint1': (-180, 180), 'joint2': (-260,  80),
    'joint3': (-135, 135), 'joint4': (-260,  80),
    'joint5': (-135, 135), 'joint6': (-360, 360),
}

# Poses-base do braço (graus). A HOME é a de grasp_strategy: o painel a pede ao
# executor, que sobe a mão antes e escolhe um caminho livre.
ARM_PRESETS_BASE = {
    'Vertical':  {'joint1':   0, 'joint2':   0, 'joint3':   0,
                  'joint4': -90, 'joint5': -90, 'joint6':   0},
    'Estendido': {'joint1':   0, 'joint2':   0, 'joint3': -90,
                  'joint4':   0, 'joint5':   0, 'joint6':   0},
}

# Formas da mão: 0 = aberto, 200 = fechado; Rotate 200 = polegar em oposição.
HAND_GRIPS = {
    'Palm Grip (frasco)':      {'Thumb': 138, 'Index':  94, 'Middle': 169,
                                 'Ring':  134, 'Little': 118, 'Rotate':  80},
    'Claw Grip (tubo)':        {'Thumb': 178, 'Index': 200, 'Middle': 200,
                                 'Ring':  200, 'Little': 200, 'Rotate':  40},
    'Fingertip Grip (ampola)': {'Thumb': 135, 'Index': 109, 'Middle':   0,
                                 'Ring':    0, 'Little':   0, 'Rotate': 146},
}

HAND_EXTRA_POSES = {
    'Punho':         {'Thumb': 200, 'Index': 200, 'Middle': 200,
                      'Ring':  200, 'Little': 200, 'Rotate':  60},
    'Apontar':       {'Thumb': 170, 'Index':   0, 'Middle': 195,
                      'Ring':  195, 'Little': 185, 'Rotate':  55},
    'Paz (V)':       {'Thumb': 180, 'Index':   0, 'Middle':   0,
                      'Ring':  195, 'Little': 195, 'Rotate':  60},
    'Joinha':        {'Thumb':   0, 'Index': 195, 'Middle': 195,
                      'Ring':  195, 'Little': 195, 'Rotate':   0},
    'Rock':          {'Thumb':  40, 'Index':   0, 'Middle': 200,
                      'Ring':  200, 'Little':   0, 'Rotate':  30},
    'Pistola':       {'Thumb':   0, 'Index':   0, 'Middle': 195,
                      'Ring':  195, 'Little': 185, 'Rotate':  95},
    'Gancho':        {'Thumb':   0, 'Index': 140, 'Middle': 140,
                      'Ring':  140, 'Little': 130, 'Rotate':   0},
    'Concha':        {'Thumb': 110, 'Index': 120, 'Middle': 120,
                      'Ring':  115, 'Little': 110, 'Rotate':  80},
    'Garra Aberta':  {'Thumb':  70, 'Index':  80, 'Middle':  80,
                      'Ring':   75, 'Little':  70, 'Rotate':  90},
    'Contar 3':      {'Thumb': 180, 'Index':   0, 'Middle':   0,
                      'Ring':    0, 'Little': 195, 'Rotate':  50},
}
