"""Teleoperação da mão COVVI por visão computacional.

Captura a webcam USB local (OpenCV), rastreia UMA mão do usuário
(MediaPipe Hands) e traduz a pose dos dedos em **flexão normalizada
0–1 por junta** — as 6 juntas primárias que a GUI já conhece:

    Thumb  Index  Middle  Ring  Little  Rotate

`0.0` = dedo estendido (mão aberta), `1.0` = dedo totalmente fechado.
`Rotate` é a oposição do polegar (rotador COVVI): `0.0` polegar ao lado
do indicador, `1.0` polegar cruzado sobre a palma.

O consumidor (palpation_gui) converte 0–1 → graus com o seu próprio
`HAND_LIMITS_DEG` e injeta nos `hand_sliders`, reaproveitando todo o
caminho existente (escala ECI, speed_factor, debounce, mirror do sim).

Para o braço (camera_arm.py) fica em `palm` onde a palma está na imagem e para
onde ela aponta. Este módulo só mede: quem limita e move é a GUI.

Projeto: sem ROS, sem Tk. `cv2` e `mediapipe` são importados só em
`start()` — o módulo importa limpo em máquina sem eles, e a GUI degrada
para uma mensagem de erro. Ver `HandCameraTeleop.start`.

O loop de captura roda numa thread daemon própria. Ela NÃO abre janela
OpenCV (`imshow` fora da main thread trava no Linux): anota cada quadro e
o publica em `get_latest_frame()`, que a GUI Tk desenha no seu loop `after`.
"""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Callable

import numpy as np

from .imu_math import exp_rotvec, rot_z

# Nomes das juntas na MESMA ordem/rotulagem que touch_pack.constants.HAND_JOINTS.
JOINTS = ('Thumb', 'Index', 'Middle', 'Ring', 'Little', 'Rotate')

# ── Parâmetros de mapeamento (calibráveis) ────────────────────────────
# Ângulos em graus, medidos em 3D (x, y e a profundidade relativa do
# MediaPipe). No plano da imagem, girar o punho de lado mudava a leitura dos
# dedos sem eles se mexerem: um punho fechado ia de 0,96 a 0,02. Os pares
# (aberto, fechado) saíram de uma mão virtual de ângulos conhecidos e foram
# conferidos em fotos reais.
_BEND_OPEN_DEG, _BEND_CLOSED_DEG = 30.0, 160.0     # MCP + PIP + DIP somados
# Polegar: metade dobra (MCP + IP), metade distância da ponta ao MCP do médio,
# em comprimentos da palma.
_THUMB_BEND_OPEN_DEG, _THUMB_BEND_CLOSED_DEG = 30.0, 95.0
_THUMB_DIST_OPEN, _THUMB_DIST_CLOSED = 0.95, 0.35
# Rotate = oposição: ângulo do polegar em volta do eixo dos dedos. 0° é ao
# lado da palma, 90° é à frente dela, e mais que isso é cruzado sobre ela.
_ROTATE_OPEN_DEG, _ROTATE_CLOSED_DEG = 25.0, 100.0
# O MediaPipe encolhe a profundidade: em fotos com as juntas medidas
# (FreiHAND) ela sai 0,45 da real, e o nó do indicador, 0,07 palma mais longe
# do que está. Sem corrigir, 30° de giro com a palma de frente eram lidos como
# 7° a 22°. Os ângulos dos dedos, acima, foram calibrados sem esta correção.
_DEPTH_GAIN, _INDEX_DEPTH = 2.2, 0.07

# ── Filtro One-Euro da saída ─────────────────────────────────────────
# `min_cutoff` baixo segura o tremor da mão parada; `beta` alto solta o filtro
# quando o dedo anda. Os dois valem para sinais de 0 a 1.
_OE_MIN_CUTOFF = 1.0
_OE_BETA = 1.0
_OE_D_CUTOFF = 1.0
# Um dedo só manda valor novo se mudou mais que isto (1,8° da mão): mão
# parada, robô parado.
_EMIT_DEADBAND = 0.02
# Quadros consecutivos COM mão antes de começar a comandar — barra o
# "chute" de uma detecção espúria de 1 quadro.
_MIN_TRACK_FRAMES = 2
# Quadros seguidos sem leitura antes de abortar o loop com erro.
_MAX_READ_FAILS = 30

# Índices dos 21 landmarks do MediaPipe Hands.
_WRIST = 0
_THUMB_CMC, _THUMB_MCP, _THUMB_IP, _THUMB_TIP = 1, 2, 3, 4
_FINGER_LM = {
    #        MCP  PIP  DIP  TIP
    'Index':  (5,  6,  7,  8),
    'Middle': (9, 10, 11, 12),
    'Ring':  (13, 14, 15, 16),
    'Little': (17, 18, 19, 20),
}
_INDEX_MCP, _MIDDLE_MCP, _PINKY_MCP = 5, 9, 17
_PALM = (_WRIST, 5, 9, 13, 17)


class CameraUnavailable(RuntimeError):
    """A câmera USB não pôde ser aberta / não entregou o primeiro quadro."""


def _angle_deg(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    """Ângulo ABC (no vértice B), em graus."""
    v1, v2 = a - b, c - b
    n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if n1 < 1e-6 or n2 < 1e-6:
        return 180.0
    cosv = float(np.dot(v1, v2) / (n1 * n2))
    return float(np.degrees(np.arccos(max(-1.0, min(1.0, cosv)))))


def _lerp01(x: float, x_open: float, x_closed: float) -> float:
    """Normaliza x na reta [x_open → 0, x_closed → 1], saturando em 0..1."""
    if x_open == x_closed:
        return 0.0
    return max(0.0, min(1.0, (x_open - x) / (x_open - x_closed)))


class _OneEuro:
    """Filtro One-Euro escalar (Casiez et al. 2012): pouco lag no movimento,
    pouco jitter parado. `dt` real por amostra — o loop passa o intervalo
    medido entre quadros."""

    def __init__(self, x0: float, *, min_cutoff: float, beta: float,
                 d_cutoff: float) -> None:
        self._min_cutoff = min_cutoff
        self._beta = beta
        self._d_cutoff = d_cutoff
        self._x_prev = x0
        self._dx_prev = 0.0

    @staticmethod
    def _alpha(cutoff: float, dt: float) -> float:
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x: float, dt: float) -> float:
        if dt <= 0.0:
            dt = 1e-2
        dx = (x - self._x_prev) / dt
        a_d = self._alpha(self._d_cutoff, dt)
        dx_hat = a_d * dx + (1.0 - a_d) * self._dx_prev
        cutoff = self._min_cutoff + self._beta * abs(dx_hat)
        a = self._alpha(cutoff, dt)
        x_hat = a * x + (1.0 - a) * self._x_prev
        self._x_prev, self._dx_prev = x_hat, dx_hat
        return x_hat


def _bend_deg(pts: np.ndarray, chain: tuple[int, ...]) -> float:
    """Dobra total de uma cadeia de landmarks (0° = reta)."""
    return sum(180.0 - _angle_deg(pts[a], pts[b], pts[c])
               for a, b, c in zip(chain, chain[1:], chain[2:]))


def _palm_axes(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Eixos unitários da palma: dos dedos, do lado do indicador, e a normal."""
    dedos = pts[_MIDDLE_MCP] - pts[_WRIST]
    dedos = dedos / (np.linalg.norm(dedos) or 1.0)
    lado = pts[_INDEX_MCP] - pts[_PINKY_MCP]
    lado = lado - dedos * (lado @ dedos)
    lado = lado / (np.linalg.norm(lado) or 1.0)
    return dedos, lado, np.cross(dedos, lado)


def curls_from_landmarks(pts: np.ndarray) -> dict[str, float]:
    """`pts`: array (21, 3) com os landmarks em pixels (x, y e profundidade).
    Devolve a flexão 0–1 de cada uma das 6 juntas primárias.

    Função PURA — testada sem cv2/mediapipe (ver test_hand_camera_teleop).
    """
    out = {name: _lerp01(_bend_deg(pts, (_WRIST, *chain)),
                         _BEND_OPEN_DEG, _BEND_CLOSED_DEG)
           for name, chain in _FINGER_LM.items()}

    palma = float(np.linalg.norm(pts[_MIDDLE_MCP] - pts[_WRIST])) or 1.0
    dist = float(np.linalg.norm(pts[_THUMB_TIP] - pts[_MIDDLE_MCP])) / palma
    dobra = _bend_deg(pts, (_THUMB_CMC, _THUMB_MCP, _THUMB_IP, _THUMB_TIP))
    out['Thumb'] = 0.5 * (
        _lerp01(dobra, _THUMB_BEND_OPEN_DEG, _THUMB_BEND_CLOSED_DEG)
        + _lerp01(dist, _THUMB_DIST_OPEN, _THUMB_DIST_CLOSED))

    _dedos, lado, frente = _palm_axes(pts)
    polegar = pts[_THUMB_IP] - pts[_THUMB_CMC]
    out['Rotate'] = _lerp01(
        math.degrees(math.atan2(abs(polegar @ frente), polegar @ lado)),
        _ROTATE_OPEN_DEG, _ROTATE_CLOSED_DEG)
    return out


def palm_angles_deg(pts: np.ndarray) -> tuple[float, float, float]:
    """Para onde a mão aponta, em graus: quanto os dedos tombam para a câmera,
    quanto tombam para a direita (0 e 0 = mão em pé), e o giro da palma em
    volta deles, pela regra da mão direita com o polegar dela na ponta dos
    dedos: o sentido de joint6.

    Para a direita é só o plano da imagem, e sai exato. Os outros dois dependem
    da profundidade: erram uns 10°, e muito mais com a mão borrada. Do giro só
    a DIFERENÇA entre duas leituras serve: o zero muda 180° da mão direita para
    a esquerda. Função PURA.
    """
    # Imagem espelhada → operador: direita dele, para a câmera, para cima.
    p = pts[:, [0, 2, 1]] * (1.0, -_DEPTH_GAIN, -1.0)
    p[_INDEX_MCP, 1] += _DEPTH_GAIN * _INDEX_DEPTH * float(
        np.linalg.norm(pts[_MIDDLE_MCP, :2] - pts[_WRIST, :2]))
    dedos, _lado, frente = _palm_axes(p)
    camera = np.array([0.0, 1.0, 0.0])
    return (math.degrees(math.asin(max(-1.0, min(1.0, dedos[1])))),
            math.degrees(math.atan2(dedos[0], dedos[2])),
            math.degrees(math.atan2(frente @ np.cross(dedos, camera),
                                    frente @ camera)))


class HandCameraTeleop:
    """Gerencia câmera + MediaPipe numa thread e emite flexão 0–1.

    Uso:
        cam = HandCameraTeleop(on_curl=cb, camera_index=0, logger=node.get_logger())
        cam.start()          # levanta CameraUnavailable se a câmera falhar
        ...
        cam.stop()           # idempotente; libera cap + fecha janela

    `on_curl` recebe `dict[str, float]` (chaves de JOINTS) e é chamado da
    thread da câmera — o consumidor marshaliza para a GUI.
    Se o loop morrer sozinho (câmera desconectada), `self.error` vira uma
    string e o consumidor deve chamar `stop()` no seu próximo poll.
    """

    def __init__(self, on_curl: Callable[[dict[str, float]], None], *,
                 camera_index: int = 0, logger=None,
                 show_window: bool = True) -> None:
        self._on_curl = on_curl
        self._camera_index = int(camera_index)
        self._log = logger
        self._show_window = show_window

        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._cap = None
        self._hands = None
        self._cv2 = None
        self._mp = None
        self._oe: dict[str, _OneEuro] | None = None
        self._last_emitted: dict[str, float] | None = None
        self._track_frames = 0
        self._last_ts: float | None = None
        self._latest_frame: np.ndarray | None = None
        self._frame_lock = threading.Lock()
        self.error: str | None = None
        # A palma: (x, y, *palm_angles_deg, mão, instante). x e y partem do
        # centro do vídeo, em alturas de imagem, para a direita e para cima. A
        # mão é 1 se o MediaPipe diz que é a direita, −1 se a esquerda.
        self.palm: tuple[float, ...] | None = None
        # O que desenhar sobre o vídeo quando o braço segue a mão (_draw_box).
        self.box: dict | None = None

    # ── ciclo de vida ────────────────────────────────────────────────
    def start(self) -> None:
        try:
            import cv2
            import mediapipe as mp
        except ImportError as exc:                       # pragma: no cover
            raise ImportError(
                'camera hand control needs opencv-python + mediapipe '
                f'({exc})') from exc
        self._cv2, self._mp = cv2, mp

        # CAP_V4L2 é o backend estável para webcam USB no Linux. Sem /dev/video
        # (Docker no Windows), TOUCH_CAMERA_URL aponta p/ um stream MJPEG do host.
        url = os.environ.get('TOUCH_CAMERA_URL')
        cap = (cv2.VideoCapture(url) if url
               else cv2.VideoCapture(self._camera_index, cv2.CAP_V4L2))
        if not cap.isOpened():
            cap.release()
            raise CameraUnavailable(
                f'cv2.VideoCapture({self._camera_index}) não abriu')
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        ok, _ = cap.read()
        if not ok:
            cap.release()
            raise CameraUnavailable(
                f'câmera {self._camera_index} abriu mas não entregou quadro')
        self._cap = cap

        self._hands = mp.solutions.hands.Hands(
            static_image_mode=False, max_num_hands=1, model_complexity=1,
            min_detection_confidence=0.6, min_tracking_confidence=0.5)

        self._stop.clear()
        self.error = None
        self._oe = None
        self._last_emitted = None
        self._track_frames = 0
        self._last_ts = None
        self._thread = threading.Thread(
            target=self._loop, name='hand-camera-teleop', daemon=True)
        self._thread.start()
        self._info(f'camera hand control ON (device {self._camera_index})')

    def stop(self) -> None:
        self._stop.set()
        t = self._thread
        self._thread = None
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=2.0)
        # Fallback: se a thread travou no join, ainda liberamos os recursos.
        self._release()
        self._info('camera hand control OFF')

    # ── loop da thread ──────────────────────────────────────────────
    def _loop(self) -> None:
        cv2 = self._cv2
        fails = 0
        try:
            while not self._stop.is_set():
                ok, frame = self._cap.read()
                if not ok:
                    fails += 1
                    if fails >= _MAX_READ_FAILS:
                        self.error = 'câmera parou de entregar quadros'
                        break
                    time.sleep(0.03)
                    continue
                fails = 0

                now = time.monotonic()
                dt = (now - self._last_ts) if self._last_ts is not None else (1.0 / 30.0)
                self._last_ts = now

                frame = cv2.flip(frame, 1)               # espelho (natural)
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                rgb.flags.writeable = False
                res = self._hands.process(rgb)

                curls: dict[str, float] | None = None
                if res.multi_hand_landmarks:
                    lm = res.multi_hand_landmarks[0]
                    h, w = frame.shape[:2]
                    pts = np.array(
                        [[p.x * w, p.y * h, p.z * w] for p in lm.landmark],
                        dtype=np.float64)
                    curls = self._smooth(curls_from_landmarks(pts), dt)
                    x, y = pts[_PALM, :2].mean(axis=0)
                    mao = res.multi_handedness[0].classification[0].label
                    self.palm = ((x - w / 2) / h, (h / 2 - y) / h,
                                 *palm_angles_deg(pts),
                                 1.0 if mao == 'Right' else -1.0, now)

                    self._track_frames += 1
                    if self._track_frames >= _MIN_TRACK_FRAMES:
                        self._maybe_emit(curls)
                    if self._show_window:
                        self._mp.solutions.drawing_utils.draw_landmarks(
                            frame, lm, self._mp.solutions.hands.HAND_CONNECTIONS)
                else:
                    # Mão perdida: NÃO comanda (segura a última pose) e zera os
                    # filtros para a re-aquisição entrar suave, sem tranco.
                    self._track_frames = 0
                    self._oe = None
                    self.palm = None

                if self._show_window:
                    self._draw_overlay(frame, curls)
                    self._draw_box(frame)
                    with self._frame_lock:
                        self._latest_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        except Exception as exc:                          # pragma: no cover
            self.error = f'{type(exc).__name__}: {exc}'
            self._warn(f'loop da câmera abortou: {self.error}')
        finally:
            self._release()

    # ── helpers ────────────────────────────────────────────────────
    def _smooth(self, curls: dict[str, float], dt: float) -> dict[str, float]:
        if self._oe is None:
            self._oe = {k: _OneEuro(v, min_cutoff=_OE_MIN_CUTOFF,
                                    beta=_OE_BETA, d_cutoff=_OE_D_CUTOFF)
                        for k, v in curls.items()}
            return dict(curls)
        return {k: max(0.0, min(1.0, self._oe[k](v, dt)))
                for k, v in curls.items()}

    def _maybe_emit(self, curls: dict[str, float]) -> None:
        prev = self._last_emitted
        if prev is not None:
            curls = {k: v if abs(v - prev[k]) > _EMIT_DEADBAND else prev[k]
                     for k, v in curls.items()}
            if curls == prev:
                return
        self._last_emitted = curls
        try:
            self._on_curl(dict(curls))
        except Exception as exc:                          # pragma: no cover
            self._warn(f'callback on_curl falhou: {exc}')

    def get_latest_frame(self) -> np.ndarray | None:
        """Último quadro anotado (RGB, HxWx3 uint8) ou None. Thread-safe —
        a GUI Tk chama isto no seu loop `after` para desenhar o vídeo."""
        with self._frame_lock:
            return None if self._latest_frame is None else self._latest_frame.copy()

    def _draw_overlay(self, frame, curls: dict[str, float] | None) -> None:
        cv2 = self._cv2
        y = 24
        cv2.putText(frame, 'no hand' if curls is None else 'tracking',
                    (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 0, 255) if curls is None else (0, 200, 0), 2)
        if curls is None:
            return
        for name in JOINTS:
            y += 26
            v = curls.get(name, 0.0)
            cv2.putText(frame, f'{name:<7}', (12, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.rectangle(frame, (76, y - 12), (176, y), (60, 60, 60), 1)
            cv2.rectangle(frame, (76, y - 12), (76 + int(100 * v), y),
                          (0, 180, 255), -1)

    def _draw_box(self, frame) -> None:
        """A caixa do braço: o círculo é onde ele está, e o ponto é a palma do
        operador. No canto, para onde a mão do robô aponta."""
        box = self.box
        if box is None:
            return
        cv2 = self._cv2
        h, w = frame.shape[:2]
        meia = box['half'] * h
        cor = (80, 200, 60) if box['following'] else (0, 170, 255)
        cv2.rectangle(frame, (int(w / 2 - meia), int(h / 2 - meia)),
                      (int(w / 2 + meia), int(h / 2 + meia)), cor, 2)
        c = (int(w / 2 + box['x'] * meia), int(h / 2 - box['y'] * meia))
        raio = int(box['pick'] * meia)
        cv2.circle(frame, c, raio, cor, 2)
        # O arco se fecha enquanto a palma espera em cima do círculo.
        cv2.ellipse(frame, c, (raio, raio), -90, 0, 360 * box['hold'], cor, 7)
        palm = self.palm
        if palm is not None:
            cv2.circle(frame, (int(w / 2 + palm[0] * h),
                               int(h / 2 - palm[1] * h)), 8, (255, 0, 255), -1)
        # A mão do robô vista como a do operador: direita, para a câmera, cima.
        frente, lado, giro = box['angles']
        mao = np.array([[-.3, 0, 0], [-.4, 0, 1], [.4, 0, 1], [.3, 0, 0]]) @ (
            exp_rotvec(np.radians([-frente, 0.0, 0.0]))
            @ exp_rotvec(np.radians([0.0, lado, 0.0])) @ rot_z(giro)).T
        # A ponta que vem para a câmera cresce, a que vai para trás encolhe.
        mao = mao[:, [0, 2]] * (1, -1) * (1.0 + 0.6 * mao[:, 1:2])
        mao = np.int32(mao * 70 + (90, h - 50))
        cv2.fillPoly(frame, [mao], cor)
        cv2.circle(frame, (90, h - 50), 12, cor, -1)
        cv2.putText(frame, 'robot hand', (48, h - 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    def _release(self) -> None:
        if self._hands is not None:
            try:
                self._hands.close()
            except Exception:
                pass
            self._hands = None
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None
        with self._frame_lock:
            self._latest_frame = None

    def _info(self, msg: str) -> None:
        if self._log is not None:
            self._log.info(f'[CAM-TELEOP] {msg}')

    def _warn(self, msg: str) -> None:
        if self._log is not None:
            self._log.warning(f'[CAM-TELEOP] {msg}')
