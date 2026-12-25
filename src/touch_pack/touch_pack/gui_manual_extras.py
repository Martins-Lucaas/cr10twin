"""gui_manual_extras.py — os controles do braço na aba Controle Manual.

1. **Jog cartesiano com passo fixo** (0,1 / 1 / 10 mm) no frame da FERRAMENTA
   ou da BASE. Os sliders movem juntas; para encostar uma ponteira num fantoma
   o gesto natural é "desce 0,1 mm no z da ferramenta", e isso não existia.

2. **Uma linha por junta**: − / slider / + / campo de ângulo. Cada gesto manda
   UM comando: o slider ao soltar, o campo no Enter.

3. **Os sliders mostram onde o braço está** (`_sliders_follow_arm`). É deles
   que o jog, o TCP ⊥ Table e o Save Home partem.

4. **Freios por junta** (`BrakeControl`). Quando o braço para em alarme com a
   ponta encostada, soltar o freio de uma junta é o que tira a ferramenta de lá
   sem energizar nada.

O jog reaproveita o caminho que já existe: escreve nos sliders e chama
`_publish_arm_from_sliders()`. Nada de rota nova para o braço real — quem
espelha é a mesma subscrição do JTC que já atende o arrasto 3D e a palpação.
Consequência assumida: no MIRROR o braço real anda por `MovJ` (junta), não por
`RelMovLTool` (linha reta do controlador). Para 0,1 mm a diferença não existe;
para 10 mm é um arco de alguns micrometros. Em troca, o jog funciona igual em
SIM_ONLY e o número de caminhos de comando continua sendo um.
"""
from __future__ import annotations

import logging
import math as _math
import time
import tkinter as tk
from tkinter import ttk
from typing import Any

import numpy as np

from .constants import ARM_JOINTS
from .gui_constants import ARM_LIMITS_DEG, MANIP_TRAJ_DURATION_S
from .ui_helpers import (
    BG, BORDER, BTN_NEUTRAL, DANGER, FONT_HEAD, FONT_LBL, FONT_MONO,
    FONT_SMALL, OK, PANEL, PRIMARY, PRIMARY_HV, TEXT, TEXT_MUTED, WARN,
    _shade, segmented,
)

try:
    from .manip3d import ik_step as _ik_step
except Exception:  # pragma: no cover — sem numpy/manip3d a GUI ainda abre
    _ik_step: Any = None

try:
    from .kinematics import forward_kinematics as _fk
except Exception:  # pragma: no cover
    _fk: Any = None

log = logging.getLogger('touch_pack.gui_manual_extras')

# Passos oferecidos (mm). 0,1 mm é a resolução que a palpação pede perto do
# contato; 10 mm é o reposicionamento grosso. Entre os dois não falta nada que
# justifique mais um botão.
JOG_STEPS_MM = (0.1, 1.0, 10.0)

# Iterações da IK diferencial por clique. O passo máximo por iteração do
# `ik_step` é 15 mm, então 8 fecham qualquer passo desta lista com folga.
JOG_IK_ITERS = 8

# Tolerância de parada da IK. A padrão do `ik_step` é 0,2 mm — feita para o
# arrasto contínuo, onde o quadro seguinte corrige o resto. Aqui ela arruinaria
# os dois extremos da lista de passos: o de 0,1 mm nasceria "já convergido" e
# não moveria NADA, e o de 10 mm pararia 0,25 mm curto. 5 µm fecha em 4
# iterações e fica uma ordem de grandeza abaixo da repetibilidade do CR10
# (±0,03 mm), que é o piso físico do que adianta perseguir.
JOG_IK_TOL_M = 5e-6


# Passos do − / + de cada junta (graus).
JOINT_STEPS_DEG = (0.1, 1.0, 5.0)

JOINT_NAMES = {
    'joint1': 'J1 base', 'joint2': 'J2 shoulder', 'joint3': 'J3 elbow',
    'joint4': 'J4 wrist 1', 'joint5': 'J5 wrist 2', 'joint6': 'J6 wrist 3',
}

# A partir daqui o slider está mentindo sobre o braço. 0,05° é ~1 mm na ponta
# com o braço esticado: muito acima do que o CR10 erra ao parar (±0,03 mm).
SLIDER_TOL_DEG = 0.05

# Comando dos sliders dado por encerrado: braço parado por este tempo sem ter
# chegado (Stop no controlador, MovJ recusado, alarme).
ARM_STILL_S = 1.5


class AngleEntry(tk.Entry):
    """Campo de ângulo que só vale com Enter; Esc ou sair dele desfaz.

    Ligado direto à variável da junta, cada tecla era um comando: digitar 100
    levava a junta a 1° e a 10° antes de ir a 100°.
    """

    def __init__(self, parent, var: tk.DoubleVar, on_enter) -> None:
        self._var, self._on_enter = var, on_enter
        self._txt, self._mostrado = tk.StringVar(), ''
        super().__init__(
            parent, textvariable=self._txt, width=8, font=FONT_MONO,
            justify='right', relief='flat', bd=0, bg=PANEL, fg=TEXT,
            highlightthickness=1, highlightbackground=BORDER,
            highlightcolor=PRIMARY)
        var.trace_add('write', lambda *_a: self._pendente() or self._mostra())
        self.bind('<KeyRelease>', lambda _e: self._pinta())
        self.bind('<Return>', self._enter)
        self.bind('<KP_Enter>', self._enter)
        self.bind('<Escape>', lambda _e: self._mostra())
        self.bind('<FocusOut>', lambda _e: self._mostra())
        self._mostra()

    def _pendente(self) -> bool:
        return self._txt.get() != self._mostrado

    def _pinta(self) -> None:
        self.config(bg='#fef3c7' if self._pendente() else PANEL)

    def _mostra(self) -> None:
        self._mostrado = f'{float(self._var.get()):.2f}'
        self._txt.set(self._mostrado)
        self._pinta()

    def _enter(self, _e) -> None:
        texto = self._txt.get().strip().replace(',', '.')
        self._mostra()
        self._on_enter(texto)
        self.selection_range(0, 'end')


class ManualExtrasMixin:
    """Jog cartesiano, juntas e freios do Controle Manual."""

    # Quem manda nos sliders agora (ver _sliders_follow_arm).
    _slider_held = False          # botão do mouse apertado num deles
    _sliders_follow = True        # mostram o braço, e não um alvo
    _arm_cmd_until = 0.0          # até quando vale o último comando deles
    _arm_q_prev = [0.0] * 6       # pose do braço no tick anterior
    _arm_target = ('', '')        # texto e cor de _refresh_arm_target

    # Sliders × braço
    def _manual_tick(self) -> None:
        """10 Hz com qualquer aba à vista: a IMU também parte dos sliders."""
        try:
            self._refresh_arm_target()
            q = self._arm_pose_deg()
            if q is not None:
                self._sliders_follow_arm(q)
                self._arm_q_prev = q
            if self._tab_visible(self._man_tab_frame):
                self._refresh_tcp_readout(q)
        finally:
            self.root.after(100, self._manual_tick)

    def _commanded_driver(self):
        """O driver do braço real, se os comandos chegam a ele. None = só o
        simulador se move."""
        if self._robot_mode == 'MIRROR' and self._robot_connected:
            return self._real_driver
        return None

    def _arm_pose_deg(self) -> list[float] | None:
        """Onde está o braço que os comandos movem. None = sem leitura fresca."""
        drv = self._commanded_driver()
        if drv is not None:
            drv.poll_feedback()
            medida = drv._pose_medida                 # nunca é zeros
            if medida is None or time.monotonic() - medida[1] > 1.0:
                return None
            q = medida[0]
        else:
            q = self._latest_joint_rad
        return None if q is None else [_math.degrees(float(v)) for v in q[:6]]

    def _sliders_follow_arm(self, q: list[float]) -> None:
        """Põe os sliders onde o braço está.

        Deixados na pose de antes de um Stop ou de um movimento salvo, 1 mm
        de jog levava o braço inteiro de volta a ela (26° e 30° na célula
        simulada).

        Até o braço cumprir um comando dos próprios sliders eles mostram o
        ALVO: é sobre ele que cliques seguidos de jog se somam.
        """
        if self._slider_held or self._drag_enabled:
            return
        agora = time.monotonic()
        # O arrasto 3D e a IMU escrevem o alvo deles nos sliders. Sem espelhar,
        # esse alvo não é do braço real, e ao soltar os sliders voltam a ele.
        if self._manip_active or self._imu_tracking:
            espelha = (self._manip_mirror_on if self._manip_active
                       else self._imu_mirror_on)
            if espelha or self._commanded_driver() is None:
                self._sliders_follow = False
                self._arm_cmd_until = agora + ARM_STILL_S
            return
        erro = max(abs(a - b) for a, b in zip(q, self._slider_values()))
        if agora < self._arm_cmd_until:
            if erro <= SLIDER_TOL_DEG:
                self._arm_cmd_until = 0.0             # chegou
            elif max(abs(a - b) for a, b in zip(q, self._arm_q_prev)) > 0.01:
                self._arm_cmd_until = max(self._arm_cmd_until,
                                          agora + ARM_STILL_S)
            return
        # Chegado ao alvo, o slider fica no valor pedido: copiar a leitura a
        # cada passo somaria o ruído dela no jog.
        if erro > SLIDER_TOL_DEG:
            self._sliders_follow = True
        if self._sliders_follow:
            self._set_sliders(q)

    def _arm_stopped(self) -> None:
        """Depois de um Stop: o alvo morreu, e os sliders e o simulador vão
        para onde o braço parou."""
        with self._lock:
            if self._latest_phase not in ('IDLE', 'DONE', 'ABORTED'):
                return            # palpação: o explorer é que recua à home
        self._sliders_follow, self._arm_cmd_until = True, 0.0
        if self._commanded_driver() is not None:
            self._follow_last_q = None
            self._follow_still_ticks, self._follow_moved = 0, False
            self._mirror_follow_until = time.monotonic() + 15.0
        elif (self._latest_joint_rad is not None
                and not self._robot_connecting
                and not self._robot_reconnecting):
            self._publish_arm_q(self._latest_joint_rad, MANIP_TRAJ_DURATION_S)

    def _refresh_arm_target(self) -> None:
        """No topo da janela: que braço os comandos movem agora."""
        if self._commanded_driver() is not None:
            novo = ('▶ moves the REAL ARM', '#fde047')
        else:
            novo = ('▶ moves the simulation only', '#cbd5e1')
        if novo != self._arm_target:
            self._arm_target = novo
            self._arm_target_lbl.config(text=novo[0], fg=novo[1])

    def _refresh_tcp_readout(self, q: list[float] | None) -> None:
        textos = ['—'] * 3
        if q is not None and _fk is not None:
            T = _fk(np.radians(q), T_end=self._manip_T_end())
            textos = [f'{v * 1e3:+.1f} mm' for v in T[:3, 3]]
        for lbl, texto in zip(self._tcp_lbls, textos):
            lbl.config(text=texto)

    def _arm_block_reason(self) -> str:
        """Por que os controles manuais não moveriam o braço, ou ''."""
        motivo = self._movement_block_reason() or self._manip_gate_reason()
        # Sem saber onde o braço está, os sliders são o último alvo do
        # simulador, e o jog levaria o CR10 até ele.
        if not motivo and self._arm_pose_deg() is None:
            motivo = 'no reading of where the arm is'
        return motivo

    # Juntas
    def _build_joint_card(self, parent: tk.Frame) -> None:
        card = self._card(parent, 'Joints', expand=False)
        self.joint_step_deg = tk.DoubleVar(value=1.0)
        topo = tk.Frame(card, bg=PANEL)
        topo.pack(fill='x', pady=(0, 6))
        tk.Label(topo, text='− / + step', bg=PANEL, fg=TEXT_MUTED,
                 font=FONT_SMALL).pack(side='left', padx=(0, 8))
        segmented(topo, self.joint_step_deg,
                  [(g, f'{g:g}°') for g in JOINT_STEPS_DEG]).pack(side='left')
        self.arm_sliders: dict[str, tk.DoubleVar] = {}
        for j in ARM_JOINTS:
            self.arm_sliders[j] = tk.DoubleVar(value=self._arm_home_deg[j])
            self._arm_joint_row(card, j)

    def _arm_joint_row(self, parent: tk.Frame, j: str) -> None:
        lo, hi = ARM_LIMITS_DEG[j]
        var = self.arm_sliders[j]
        row = tk.Frame(parent, bg=PANEL)
        row.pack(fill='x', pady=3)
        tk.Label(row, text=JOINT_NAMES[j], bg=PANEL, fg=TEXT, font=FONT_LBL,
                 width=12, anchor='w').pack(side='left')

        def passo(sinal: float) -> tk.Button:
            return tk.Button(
                row, text='+' if sinal > 0 else '−', width=3,
                command=lambda: self._set_joint(
                    j, var.get() + sinal * self.joint_step_deg.get()),
                bg=BTN_NEUTRAL, fg=TEXT, font=FONT_HEAD, relief='flat', bd=0,
                activebackground=_shade(BTN_NEUTRAL, -0.08),
                highlightthickness=0, pady=2, cursor='hand2')

        passo(-1.0).pack(side='left', padx=(0, 6))
        tk.Label(row, text='°', bg=PANEL, fg=TEXT_MUTED, font=FONT_LBL
                 ).pack(side='right')
        AngleEntry(row, var, lambda txt: self._type_joint(j, txt)
                   ).pack(side='right', padx=(8, 2), ipady=4)
        passo(+1.0).pack(side='right', padx=(6, 0))
        barra = ttk.Scale(row, from_=lo, to=hi, variable=var, takefocus=0,
                          orient='horizontal',
                          style='Tactile.Horizontal.TScale')
        barra.pack(side='left', fill='x', expand=True)
        barra.bind('<ButtonPress-1>', self._slider_press)
        barra.bind('<ButtonRelease-1>', self._slider_release)
        # O Tk salta a junta para o ponto clicado com estes dois botões.
        for botao in ('<Button-2>', '<Button-3>'):
            barra.bind(botao, lambda _e: 'break')

    def _slider_values(self) -> list[float]:
        return [float(self.arm_sliders[j].get()) for j in ARM_JOINTS]

    def _set_sliders(self, q_deg: list[float]) -> None:
        with self._suppress():
            for j, v in zip(ARM_JOINTS, q_deg):
                self.arm_sliders[j].set(round(v, 3))

    def _slider_press(self, _e) -> None:
        self._slider_held, self._slider_antes = True, self._slider_values()

    def _slider_release(self, _e) -> None:
        """Um arrasto, um comando. Publicado a cada pausa do mouse, cada ponto
        do caminho virava um MovJ na fila, e o braço o repetia depois."""
        self._slider_held = False
        q = self._slider_values()
        if q != self._slider_antes and not self._move_joints(q):
            self._set_sliders(self._slider_antes)

    def _type_joint(self, j: str, texto: str) -> None:
        try:
            self._set_joint(j, float(texto))
        except ValueError:
            self._set_status(f'"{texto}" is not an angle.', WARN)

    def _set_joint(self, j: str, graus: float) -> None:
        q = self._slider_values()
        q[ARM_JOINTS.index(j)] = graus
        self._move_joints(q)

    def _move_joints(self, q_deg: list[float]) -> bool:
        """Leva o braço a estas juntas, ou diz por que não."""
        motivo = self._arm_block_reason()
        for j, v in zip(ARM_JOINTS, q_deg):
            lo, hi = ARM_LIMITS_DEG[j]
            if not motivo and not lo <= v <= hi:
                motivo = f'{JOINT_NAMES[j]} at {v:.1f}° is outside {lo}…{hi}°'
        if motivo:
            self._set_status(f'Arm not moved: {motivo}.', WARN)
            return False
        self._set_sliders(q_deg)
        self._publish_arm_from_sliders()
        return True

    # Jog cartesiano
    def _build_cart_jog_card(self, parent: tk.Frame) -> None:
        card = self._card(parent, 'Move the tip', expand=False)

        self.jog_step_mm = tk.DoubleVar(value=1.0)
        self.jog_frame_var = tk.StringVar(value='base')

        topo = tk.Frame(card, bg=PANEL)
        topo.pack(fill='x', pady=(0, 10))
        for texto, var, opcoes in (
                ('Step', self.jog_step_mm,
                 [(mm, f'{mm:g} mm') for mm in JOG_STEPS_MM]),
                ('Axes', self.jog_frame_var,
                 [('base', 'Base'), ('tool', 'Tool')])):
            tk.Label(topo, text=texto, bg=PANEL, fg=TEXT_MUTED,
                     font=FONT_SMALL).pack(side='left', padx=(0, 8))
            segmented(topo, var, opcoes).pack(side='left', padx=(0, 24))

        corpo = tk.Frame(card, bg=PANEL)
        corpo.pack(fill='x')
        # X e Y em cruz e Z ao lado, como num controle de braço.
        cruz = tk.Frame(corpo, bg=PANEL)
        cruz.pack(side='left')
        for lin, col, eixo, sinal in (
                (0, 1, 1, +1.0), (1, 0, 0, -1.0), (1, 2, 0, +1.0),
                (2, 1, 1, -1.0), (0, 4, 2, +1.0), (2, 4, 2, -1.0)):
            tk.Button(cruz, text=f'{"XYZ"[eixo]}{"+" if sinal > 0 else "−"}',
                      command=lambda a=eixo, s=sinal: self._cart_jog(a, s),
                      bg=PRIMARY, fg='white', activebackground=PRIMARY_HV,
                      activeforeground='white', font=FONT_HEAD, width=7,
                      relief='flat', bd=0, pady=9, cursor='hand2'
                      ).grid(row=lin, column=col, padx=2, pady=2)
        cruz.columnconfigure(3, minsize=24)

        # Posição medida da ponta, ao vivo (_refresh_tcp_readout).
        pos = tk.Frame(corpo, bg=PANEL)
        pos.pack(side='left', padx=(36, 0))
        tk.Label(pos, text='Tip position (base axes)', bg=PANEL,
                 fg=TEXT_MUTED, font=FONT_SMALL
                 ).grid(row=0, column=0, columnspan=2, sticky='w', pady=(0, 4))
        self._tcp_lbls = []
        for i, eixo in enumerate('XYZ', start=1):
            tk.Label(pos, text=eixo, bg=PANEL, fg=TEXT_MUTED, font=FONT_HEAD
                     ).grid(row=i, column=0, sticky='w', padx=(0, 10), pady=3)
            lbl = tk.Label(pos, text='—', bg=PANEL, fg=TEXT, font=FONT_HEAD,
                           width=11, anchor='e')
            lbl.grid(row=i, column=1, sticky='e')
            self._tcp_lbls.append(lbl)

    def _cart_jog(self, axis: int, sign: float) -> None:
        """Anda `jog_step_mm` no eixo pedido, mantendo a atitude do TCP."""
        if _ik_step is None or _fk is None:
            self._set_status('kinematics unavailable — Cartesian jog off.',
                             DANGER)
            return
        reason = self._arm_block_reason()
        if reason:
            self._set_status(f'Cartesian jog blocked: {reason}.', WARN)
            return
        try:
            q = np.array([_math.radians(float(self.arm_sliders[j].get()))
                          for j in ARM_JOINTS])
            step_m = float(self.jog_step_mm.get()) * 1e-3
        except (ValueError, tk.TclError):
            self._set_status('Invalid sliders.', DANGER)
            return

        T_end = self._manip_T_end()
        T_now = _fk(q, T_end=T_end)
        e = np.zeros(3)
        e[axis] = sign
        # No frame da ferramenta o eixo pedido é o eixo do TCP levado ao mundo;
        # na base é o eixo do mundo mesmo.
        d = (T_now[:3, :3] @ e) if self.jog_frame_var.get() == 'tool' else e
        p_target = T_now[:3, 3] + d * step_m

        # R_lock = atitude ATUAL: o jog move o ponto, o pulso segura a pose.
        # Sem isso, um passo em z da ferramenta viria acompanhado de rotação
        # e a ponta entraria torta no fantoma.
        res = None
        for _ in range(JOG_IK_ITERS):
            res = _ik_step(q, p_target, T_end=T_end, R_lock=T_now[:3, :3],
                           tol_pos_m=JOG_IK_TOL_M)
            q = res.q
        if res is None:
            return

        lo_hi = [ARM_LIMITS_DEG[j] for j in ARM_JOINTS]
        graus = [_math.degrees(v) for v in q[:6]]
        if any(not (lo <= g <= hi) for g, (lo, hi) in zip(graus, lo_hi)):
            self._set_status(
                'Cartesian jog refused: the step would leave a joint limit.',
                WARN)
            return

        with self._suppress():
            for j, g in zip(ARM_JOINTS, graus):
                self.arm_sliders[j].set(round(g, 5))
        # O mirror reconhece este alvo e manda MovL em vez de MovJ. Lê de
        # volta dos sliders (que podem quantizar o valor): é isso que
        # _publish_arm_from_sliders vai de fato publicar.
        self._jog_linear_q = [_math.radians(float(self.arm_sliders[j].get()))
                              for j in ARM_JOINTS]
        self._publish_arm_from_sliders()

        erro_mm = float(res.pos_err_m) * 1e3
        if res.singular:
            self._set_status(
                'Cartesian jog: singular Jacobian — the step was truncated.',
                WARN)
        elif erro_mm > 0.05:
            self._set_status(
                f'Cartesian jog: the step ends {erro_mm:.2f} mm short.', WARN)

    # Freios por junta
    def _build_brake_card(self, parent: tk.Frame) -> None:
        card = self._collapsible(parent, 'Joint brakes (arm DISABLED only)')
        tk.Label(card,
                 text=('Hold the joint before releasing its brake — it drops '
                       'under its own weight. The controller refuses this '
                       'while the arm is enabled.'),
                 bg=PANEL, fg=WARN, font=FONT_SMALL, anchor='w',
                 wraplength=430, justify='left').pack(fill='x')
        grid = tk.Frame(card, bg=PANEL)
        grid.pack(fill='x', pady=(8, 0))
        for i in range(6):
            axis = i + 1
            tk.Label(grid, text=f'J{axis}', bg=PANEL, fg=TEXT_MUTED,
                     font=FONT_SMALL).grid(row=0, column=i, pady=(0, 2))
            tk.Button(grid, text='release',
                      command=lambda a=axis: self._brake_set(a, True),
                      bg=DANGER, fg='white',
                      activebackground=_shade(DANGER, -0.08),
                      activeforeground='white', font=FONT_SMALL,
                      relief='flat', bd=0, padx=4, pady=5, cursor='hand2'
                      ).grid(row=1, column=i, padx=2, sticky='ew')
            tk.Button(grid, text='lock',
                      command=lambda a=axis: self._brake_set(a, False),
                      bg=BG, fg=TEXT, activebackground=_shade(BG, -0.08),
                      activeforeground=TEXT, font=FONT_SMALL,
                      relief='flat', bd=0, padx=4, pady=5, cursor='hand2'
                      ).grid(row=2, column=i, padx=2, pady=(2, 0), sticky='ew')
            grid.columnconfigure(i, weight=1)

    def _brake_set(self, axis: int, released: bool) -> None:
        if not self._robot_connected or self._real_driver is None:
            self._set_status('Connect the CR10 to control the brakes.', WARN)
            return
        try:
            self._real_driver.brake(axis, released)
        except Exception as exc:
            self._set_status(f'J{axis} brake: {exc}', DANGER)
            return
        self._set_status(
            f'J{axis} brake {"RELEASED — hold the joint" if released else "locked"}.',
            DANGER if released else OK)
