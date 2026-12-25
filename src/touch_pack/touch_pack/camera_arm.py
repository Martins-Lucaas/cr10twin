"""camera_arm.py — o braço acompanha a mão do operador dentro de uma caixa.

Sem ROS e sem Tk. Entra onde a palma está no vídeo e para onde ela aponta,
saem as seis juntas:

  * mão para os lados, para cima ou para baixo leva a mão do robô. A distância
    até a câmera fica de fora: o MediaPipe erra de 4 a 6 cm nela;
  * tombar a mão para o lado, como quem acena, dobra só joint5, e girá-la gira
    só joint6. São as juntas rápidas, e a palma do robô sai do lugar junto com
    o punho, 5 mm por grau, como a do operador;
  * tombar a mão para a frente ou para trás inclina a do robô em volta da
    própria palma, e quem se ajeita é o braço inteiro. Com joint4 sozinha a
    palma também sairia do lugar, e ao fechar os dedos a câmera vê a mão tombar
    uns 10° sem ela tombar: o robô se afastaria do objeto bem na hora de
    pegá-lo.

O que impede um engano da visão de virar um tranco no braço:

  * ele só anda depois de o operador pôr a palma sobre o círculo, que mostra
    onde o braço está na caixa, e esperar. Mão perdida ou leitura que salta
    para longe param o braço, e é preciso pegar o círculo de novo;
  * quando a leitura não presta para o giro e para a inclinação para a frente
    (mão balançando, ou direita lida como esquerda), os dois esperam;
  * a palma do robô não sai da caixa, conferida antes de ligar (`problem`), a
    não ser pelo que joint5 dobra, e nenhuma junta se afasta mais que
    TRAVEL_DEG de onde estava;
  * a mão para a HAND_GAP_M do próprio robô: com o braço dobrado, 45° para
    trás a levariam até o antebraço;
  * velocidade e aceleração têm teto, e a mão parada não o faz tremer.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Any

import numpy as np

from .constants import ARM_JOINTS
from .gui_constants import ARM_LIMITS_DEG
from .imu_math import exp_rotvec, rot_z, wrap180
from .kinematics import (
    JOINT_MAX, fk_partial, forward_kinematics, jacobian,
)
from .manip3d import ik_step, tcp_pose

RANGES_CM = (0, 3, 5, 10)        # 0 = a palma fica onde está e só vira
# Meia caixa, em alturas do vídeo: a mão inteira ainda cabe na imagem com a
# palma na borda.
BOX_HALF = 0.22
PICK = 0.25                      # raio do círculo, em meias caixas
PICK_S = 1.0                     # palma no círculo por este tempo: pegou
# Num aceno rápido o MediaPipe perde a mão por até meio segundo.
LOST_S = 0.6                     # sem leitura que valha por este tempo: soltou
# De uma leitura para a outra a mão anda no máximo isto, mais um tanto por
# segundo (lado e altura em meias caixas, tombo para o lado em graus). Acima,
# não é a mesma mão.
JUMP, JUMP_S = np.array([0.5, 0.5, 15.0]), np.array([20.0, 20.0, 400.0])
# Com a mão balançando, o MediaPipe inventa até 40° de giro e 20° para a
# frente. Passando disto entre um lado e o outro nas últimas SWING_N leituras
# (meio segundo), os dois esperam.
SWING_DEG, SWING_N = 20.0, 15

# Palma (m/s), joint1 a joint6 (°/s) e até onde a mão gira (°). Acenar 25° para
# cada lado uma vez por segundo pede 157°/s de joint5.
SIM = 0.15, (40.0, 40.0, 40.0, 150.0, 150.0, 150.0), 180.0
# No CR10 a palma não passa de uns 0,25 m/s, com gente por perto, e o giro para
# na metade para não enrolar o cabo da mão.
REAL = 0.08, (25.0, 25.0, 25.0, 50.0, 50.0, 90.0), 90.0
TILT_MAX_DEG = 45.0
# Para a palma (2), a frente, o lado e o giro: o tempo de parado à velocidade
# máxima (s), a pressa de chegar ao alvo (1/s) e a folga em volta da mão que
# não move o braço (meias caixas, graus).
RAMP_S = np.array([0.3, 0.3, 0.3, 0.1, 0.1])
GAIN = np.array([7.0, 7.0, 7.0, 15.0, 15.0])
PLAY = np.array([0.03, 0.03, 4.0, 1.5, 4.0])
# A folga para a frente cresce até isto com a mão de perfil para a câmera: a
# leitura anda até 40° só de a mão girar.
SIDE_PLAY_DEG = 26.0

MAX_SWING_DEG = 20.0             # por junta, em qualquer canto da caixa
MAX_ERR_M = 5e-4                 # mais que isto fora do lugar: não alcança
# O que cada junta pode se afastar da pose inicial. Na Home da mão a caixa de
# ±10 cm e a inclinação inteira cabem nisto; perto de um punho alinhado, onde
# inclinar pouco pediria meia volta de joint4 e joint6, o braço para antes.
TRAVEL_DEG = (40.0, 40.0, 40.0, 85.0, 60.0, 200.0)
# Curso de cada junta (simétrico): o da cinemática, que corta o que passar
# dele, e o dos sliders.
CURSO = np.minimum(JOINT_MAX, np.radians([ARM_LIMITS_DEG[j][1]
                                          for j in ARM_JOINTS]))
HAND_GAP_M = 0.03
# A base, o braço e o antebraço do CR10 como cilindros: a junta que os leva, as
# duas pontas do eixo no referencial dela e o raio (m, medidos nas malhas).
_ELOS = ((0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.20), 0.13),
         (2, (-0.607, 0.0, 0.20), (0.0, 0.0, 0.20), 0.12),
         (3, (-0.568, 0.0, 0.05), (0.0, 0.0, 0.05), 0.07))
# Pontos em volta da mão COVVI, com os dedos em qualquer posição, do polegar
# aberto e do punho do robô, a partir do flange.
_MAO = np.array([(x, y, z) for x in (-0.045, 0.0, 0.045)
                 for y in (-0.055, 0.035) for z in (0.06, 0.14, 0.225)]
                + [(0.12, y, 0.135) for y in (-0.03, 0.03)]
                + [(x, y, z) for x in (-0.035, 0.035)
                   for y in (-0.035, 0.035) for z in (-0.21, -0.11, 0.0)])
# No fim do alcance: tudo, senão só a posição, senão só a direção, senão nada.
_PARTES = np.array([[1, 1, 1, 1, 1], [1, 1, 0, 0, 0], [0, 0, 1, 1, 1],
                    [0, 0, 0, 0, 0]])


def hand_gap_m(q: np.ndarray) -> float:
    """Da mão (ou do punho) à base, ao braço ou ao antebraço do robô, em
    metros. Conta aproximada, que erra para menos quando a folga é pouca."""
    T = forward_kinematics(q, T_end=np.eye(4))
    mao = _MAO @ T[:3, :3].T + T[:3, 3]
    d = []
    for junta, a, b, raio in _ELOS:
        # Sem np.linalg.solve: com a GUI rodando, ele levava 30 ms aqui.
        T = fk_partial(q, junta)
        p = (mao - T[:3, 3]) @ T[:3, :3] - a
        eixo = np.subtract(b, a)
        t = np.clip(p @ eixo / (eixo @ eixo), 0.0, 1.0)
        d.append(np.linalg.norm(p - t[:, None] * eixo, axis=1).min() - raio)
    return min(d)


class CameraArm:
    """O braço nas mãos da câmera. `q` é a pose a mandar, em radianos."""

    def __init__(self, q0, T_end: np.ndarray, range_m: float,
                 swap: bool = False, driver: Any = None) -> None:
        self.q0 = np.clip(np.asarray(q0, dtype=float), -CURSO, CURSO)
        self._passou = np.degrees(np.abs(q0 - self.q0))
        self.q = self.q0.copy()
        self.driver = driver             # o CR10 que o segue; None = simulador
        self.real = False                # já pode ir por ServoJ
        self._T_end, self._range = T_end, range_m
        T = tcp_pose(self.q0, T_end)
        self._p0, self._R0 = T[:3, 3].copy(), T[:3, :3].copy()

        # Os eixos do punho, com joint5 a ±90°: perpendiculares entre si, seja
        # qual for a inclinação da mão agora.
        q = self.q0.copy()
        q[4] = math.copysign(math.pi / 2, q[4])
        j4, _j5, j6 = jacobian(q, T_end=T_end)[3:, 3:].T
        # Direita de quem olha da base para a mão do robô: o eixo de joint4.
        x, y = self._p0[:2]
        self._direita = j4 * np.copysign(1.0, j4 @ [y, -x, 0.0])
        if swap:
            self._direita = -self._direita
        # Girar em volta destes eixos leva os dedos para a frente (longe da
        # base; já deitados, para baixo) e para a direita.
        self._eixos = np.array([-self._direita, np.cross(j6, self._direita)])
        self._alavanca = self._p0 - fk_partial(self.q0, 4)[:3, 3]  # de joint5

        # Lado e altura em meias caixas (−1 a 1); inclinação para a frente e
        # para a direita, e giro, em graus.
        self.x = np.zeros(5)
        self._v = np.zeros(5)
        self._alvo = np.zeros(5)
        palma_m_s, juntas, giro_max = SIM if driver is None else REAL
        self._qmax = np.array(juntas)
        self._vmax = np.r_[[palma_m_s / max(range_m, 0.01)] * 2,
                           self._qmax[[0, 4, 5]]]
        self._lim = np.array([1.0 if range_m else 0.0] * 2
                             + [TILT_MAX_DEG] * 2 + [giro_max])
        vai = np.radians(TRAVEL_DEG)
        self._q_lim = (np.maximum(-CURSO, self.q0 - vai),
                       np.minimum(CURSO, self.q0 + vai))

        self.following = False
        self.hold = 0.0                  # 0 a 1: espera no círculo
        self.stuck = False               # o braço não alcança o que a mão pede
        # A última leitura, com o giro e a frente de quando prestaram.
        self._antes: np.ndarray | None = None
        self._base = np.zeros(3)         # dela para os ângulos de `x`
        self._sem_mao = self._cego = 0.0
        self._qual, self._balanca = 0.0, False
        self._vistos: deque = deque(maxlen=SWING_N)

        cantos = [self._ik(np.array([a, b, 0.0, 0.0, 0.0]), 60)
                  for a in (-1.0, 1.0) for b in (-1.0, 1.0)]
        self._erro = max(r.pos_err_m for r in cantos)
        self._perto = min(hand_gap_m(q) for q in
                          (self.q0, *(r.q for r in cantos)))
        voltas = np.degrees(np.abs([r.q - self.q0 for r in cantos]))[:, :5]
        self._volta = voltas.max(axis=0)

    def _ik(self, x, iters: int = 8):
        x = np.clip(x, -self._lim, self._lim)
        frente, lado = (exp_rotvec(math.radians(g) * e)
                        for g, e in zip(x[2:4], self._eixos))
        p = (self._p0 + self._range * (
                 self._direita * x[0] + np.array([0.0, 0.0, x[1]]))
             + frente @ (lado @ self._alavanca - self._alavanca))
        R = frente @ lado @ self._R0 @ rot_z(x[4])
        return ik_step(self.q, p, T_end=self._T_end, iters=iters,
                       tol_pos_m=5e-6, R_lock=R)

    def problem(self) -> str:
        """Por que a caixa não cabe em volta desta pose, ou ''."""
        j = int(self._passou.argmax())
        if self._passou[j] > 0.5:
            return (f'joint{j + 1} is past its '
                    f'±{math.degrees(CURSO[j]):.0f}° limit')
        j = int(self._volta.argmax())
        if self._volta[j] > MAX_SWING_DEG:
            return (f'at the edge of this range joint{j + 1} would turn '
                    f'{self._volta[j]:.0f}° (max {MAX_SWING_DEG:.0f}°)')
        if self._erro > MAX_ERR_M:
            return 'the arm does not reach the edge of this range from here'
        if self._perto < HAND_GAP_M:
            return ('in this range the hand would come within '
                    f'{HAND_GAP_M * 100:.0f} cm of the arm itself')
        return ''

    def update(self, hand: tuple | None, dt: float) -> None:
        """Um passo. `hand`: palma em meias caixas a partir do centro (direita,
        cima); em graus, a inclinação para a câmera, para a direita e o giro
        (palm_angles_deg); e 1 se é lida como mão direita, −1 se esquerda. None
        se a câmera não a vê."""
        if hand is None:
            self._cego += dt
        if hand is None or not self._le(np.array(hand[:5]), hand[5], dt):
            self._sem_mao += dt
            if self._sem_mao >= LOST_S:
                self.following, self.hold, self._antes = False, 0.0, None
        else:
            self._sem_mao = self._cego = 0.0
            if self.following:
                self._mira(np.r_[hand[:2], self._antes[2:] + self._base])
            elif math.hypot(hand[0] - self.x[0], hand[1] - self.x[1]) > PICK:
                self.hold = 0.0
            else:
                self.hold = min(1.0, self.hold + dt / PICK_S)
                if self.hold >= 1.0:
                    # Os ângulos partem de onde o braço está: nada salta ao
                    # pegar, e a mão do operador não precisa estar em pé.
                    self.following, self._alvo = True, self.x.copy()
                    self._base = self.x[2:] - self._antes[2:]
        self._anda(dt)

    def _le(self, hand: np.ndarray, qual: float, dt: float) -> bool:
        """Leva `_antes` até esta leitura. False se ela não pode ser da mesma
        mão."""
        if self._antes is None:
            self._antes, self._qual, self._balanca = hand, 0.0, False
            self._vistos.clear()
        d = hand - self._antes
        d[2:] = wrap180(d[2:])
        if (np.abs(d[[0, 1, 3]]) > JUMP + JUMP_S * (self._cego + dt)).any():
            return False
        if not self.following:
            self._qual += qual
        # Perto do perfil a palma vira dorso na leitura, e quase sempre a mão
        # direita vira esquerda junto. O que esperou vai de uma vez, depois.
        if self._balanca or qual * self._qual < 0:
            d[[2, 4]] = 0.0
        self._antes = self._antes + d
        self._vistos.append(self._antes[2:])
        vistos = np.array(self._vistos)
        balanca = np.ptp(vistos[:, 1]) > SWING_DEG
        if balanca and not self._balanca:
            # Desfaz o que o começo do balanço já inventou.
            self._antes[[2, 4]] = np.median(vistos, axis=0)[[0, 2]]
        self._balanca = balanca
        return True

    def _mira(self, mao: np.ndarray) -> None:
        folga = PLAY.copy()
        folga[2] += SIDE_PLAY_DEG * abs(math.sin(math.radians(self._antes[4])))
        self._alvo = np.clip(np.clip(self._alvo, mao - folga, mao + folga),
                             -self._lim, self._lim)

    def _anda(self, dt: float) -> None:
        """Vai ao alvo com velocidade e aceleração limitadas."""
        amax = self._vmax / RAMP_S
        e = self._alvo - self.x if self.following else np.zeros(5)
        v = np.sign(e) * np.minimum(
            self._vmax, np.minimum(GAIN * np.abs(e),
                                   np.sqrt(2.0 * amax * np.abs(e))))
        antes, self.stuck = self._v, False
        for parte in _PARTES:
            self._v = antes + np.clip(v * parte - antes, -amax * dt, amax * dt)
            if not self._v.any():
                return
            x = np.clip(self.x + self._v * dt, -self._lim, self._lim)
            r = self._ik(x)
            # Só segue para onde ainda dá para frear sem passar do alcance.
            freia = self._v * np.abs(self._v) / (2.0 * amax)
            if self._cabe(r) and (not parte.any()
                                  or self._cabe(self._ik(x + freia))):
                break
            self.stuck = True
        else:
            self._v = np.zeros(5)            # nem freando cabe: para já
            return
        # Nem a palma (na diagonal, os dois eixos somam) nem uma junta passa do
        # teto: o passo inteiro encolhe até caber.
        dq, dx = r.q - self.q, x - self.x
        k = min(1.0,
                dt / max(1e-9, (np.degrees(np.abs(dq)) / self._qmax).max()),
                self._vmax[0] * dt / max(1e-9, math.hypot(*dx[:2])))
        self.x, self.q = self.x + k * dx, self.q + k * dq

    def _cabe(self, r) -> bool:
        if not (r.pos_err_m < MAX_ERR_M and (r.q >= self._q_lim[0]).all()
                and (r.q <= self._q_lim[1]).all()):
            return False
        # Perto demais ainda pode se afastar.
        folga = hand_gap_m(r.q)
        return folga > HAND_GAP_M or folga > hand_gap_m(self.q)
