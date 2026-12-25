"""O detector em imagens desenhadas com a câmera do conveyor_cell.world: cada
objeto é achado onde está, e as caixas de entrega, das mesmas cores, não contam."""

import math
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('cv_bridge')
cv2 = pytest.importorskip('cv2')

from grasp_ml_pack import object_detector as od         # noqa: E402
from grasp_ml_pack.collision import BIN_BBOX, PICK_OBJ_BBOX     # noqa: E402

MUNDO = (Path(__file__).resolve().parents[1] / 'worlds' / 'conveyor_cell.world').read_text()
RAIO = {'frasco': 0.025, 'tubo': 0.012, 'ampola': 0.005}
# <diffuse> de conveyor_controller e das caixas, em BGR
COR = {'frasco': (13, 140, 230), 'tubo': (242, 89, 26), 'ampola': (51, 242, 26)}
COR_CAIXA = {'box1': (30, 30, 200), 'box2': (40, 190, 30), 'box3': (210, 70, 25)}


def camera():
    """(posição, R mundo←óptico, foco px) lidos do mundo do Gazebo."""
    cel = MUNDO[:MUNDO.index('<link name="camera_link">')]
    x, y, z, _, pitch, yaw = map(float, re.findall(r'<pose>([^<]*)</pose>', cel)[-1].split())
    cp, sp, cy, sy = math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    frente = np.array([cy * cp, sy * cp, -sp])
    direita = np.array([sy, -cy, 0.0])
    fov = float(re.search(r'<horizontal_fov>([^<]*)<', MUNDO).group(1))
    return (np.array([x, y, z]),
            np.column_stack([direita, np.cross(frente, direita), frente]),
            424.0 / math.tan(fov / 2))


FINO = 4        # a cena é desenhada 4× maior e reduzida: borda de câmera, sem serrilhado


def desenha(img, pontos, cor):
    p, R, f = camera()
    c = (np.asarray(pontos) - p) @ R
    px = np.column_stack([424 + f * c[:, 0] / c[:, 2], 240 + f * c[:, 1] / c[:, 2]])
    px = (px * FINO - 0.5).round().astype(np.int32)     # o pixel i cobre de i a i+1
    cv2.fillConvexPoly(img, cv2.convexHull(px), cor)


def cena(obj=None, xy=(0.75, 0.0)):
    img = np.full((480 * FINO, 848 * FINO, 3), 90, np.uint8)
    for nome, (cx, cy, cz, sx, sy, sz) in BIN_BBOX.items():
        desenha(img, [(cx + a * sx / 2, cy + b * sy / 2, cz + c * sz / 2)
                      for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)], COR_CAIXA[nome])
    if obj:
        h, z = PICK_OBJ_BBOX[obj][5], PICK_OBJ_BBOX[obj][2]
        desenha(img, [(xy[0] + RAIO[obj] * math.cos(t), xy[1] + RAIO[obj] * math.sin(t), z + s * h / 2)
                      for t in np.linspace(0, 2 * math.pi, 40) for s in (-1, 1)], COR[obj])
    return cv2.resize(img, (848, 480), interpolation=cv2.INTER_AREA)


def detecta(img):
    no = SimpleNamespace(_make_detection=od.ObjectDetectorNode._make_detection)
    out = []
    for d in od.ObjectDetectorNode._detect_hsv(no, img):
        h = d.results[0]
        out.append((h.hypothesis.class_id, h.pose.pose.position.x, h.pose.pose.position.y))
    return out


@pytest.mark.parametrize('obj', list(COR))
@pytest.mark.parametrize('xy', [(0.75, 0.0), (0.70, -0.05), (0.80, 0.05), (0.75, 0.05),
                                (0.62, -0.10), (0.62, 0.10), (0.88, -0.10), (0.88, 0.10)])
def test_acha_o_objeto_no_lugar(obj, xy):
    (classe, x, y), = detecta(cena(obj, xy))
    assert classe == obj
    assert math.hypot(x - xy[0], y - xy[1]) < 0.004     # 1 px na correia = 2 mm


def test_esteira_vazia_nao_tem_objeto():
    assert detecta(cena()) == []
