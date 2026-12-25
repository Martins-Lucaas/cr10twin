"""
Controle manual da célula de manufatura — CR10 + COVVI + Esteira + Mão Real.

GUI Tkinter inspirada no Dobot CRStudio: tema claro, layout em abas,
indicadores de estado e botão de parada de emergência.

A pega não está aqui: os botões da aba Célula pedem ao grasp_executor
(serviços /cell/*) e a tela mostra o /cell/status dele. Com o ECI ligado, a mão
real repete os comandos que o executor dá à mão simulada.

Os comandos manuais (sliders, campos, poses) partem da posição medida e só
mexem no que o operador tocou. Com um ciclo em curso eles são recusados.

Parâmetros ROS:
  eci_prefix  (string, default '/covvi/hand')
      Prefixo do servidor ECI: /{namespace}/{server_name}

Uso:
  ros2 launch grasp_ml_pack conveyor_cell.launch.py no_gui:=true
  ros2 run   grasp_ml_pack manual_control
  ros2 run   grasp_ml_pack manual_control --ros-args -p eci_prefix:=/test/server_1
"""

from __future__ import annotations

import json
import math
import os
import queue
import signal
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from control_msgs.msg import JointTrajectoryControllerState
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from vision_msgs.msg import Detection2DArray

from touch_pack.constants import ECI_POSN_CLOSED, ECI_POSN_OPEN

from .collision import clearance
from .grasp_strategy import OBJ_BIN
from .hand_colliders import hand_points
from .poses import (ARM_JOINTS, ARM_LIMITS_DEG, ARM_PRESETS_BASE,
                    HAND_EXTRA_POSES, HAND_GRIPS, HAND_JOINTS)

_FINGERS = ('Thumb', 'Index', 'Middle', 'Ring', 'Little')

# Fases do ciclo em /cell/status, na ordem, com o rótulo de cada LED.
PHASES = {'APPROACH': 'Acima', 'DESCEND': 'Desce', 'ENGAGE': 'Encosta',
          'GRASPING': 'Fecha', 'LIFTING': 'Sobe', 'TRANSIT': 'Leva',
          'PLACING': 'Solta', 'HOMING': 'Volta'}

# COL ON: menor distância (m) entre o robô e a célula.
_COL_MARGIN = 0.005
# Erro da falange (rad) em que o torque dela satura (cell_controllers.yaml).
_MAX_TORQUE_ERR = 0.33
# Conversão dos slider values (0-200) para o ângulo primário (rad).
_HAND_DRIVER_MAX = {'Thumb': 1.0, 'Index': 1.0, 'Middle': 1.0,
                    'Ring':  1.0, 'Little': 1.0, 'Rotate': 1.0}
_HAND_DRIVER_MIN = {'Thumb': 0.08, 'Index': 0.12, 'Middle': 0.12,
                    'Ring':  0.12, 'Little': 0.12, 'Rotate': 0.0}


def _hand_slider_to_rad(j: str, slider_val: float) -> float:
    """Converte slider 0..200 em rad interpolando [MIN, MAX] do driver."""
    return (_HAND_DRIVER_MIN[j]
            + float(slider_val) / 200.0
            * (_HAND_DRIVER_MAX[j] - _HAND_DRIVER_MIN[j]))


def _hand_rad_to_slider(j: str, rad: float) -> int:
    lo, hi = _HAND_DRIVER_MIN[j], _HAND_DRIVER_MAX[j]
    return round(max(0.0, min(200.0, (rad - lo) / (hi - lo) * 200.0)))


def _slider_to_eci(j: str, slider_val: float) -> int:
    """0..200 na contagem do SetDigitPosn (~47 aberto, ~198 fechado)."""
    lo, hi = ECI_POSN_OPEN[j], ECI_POSN_CLOSED[j]
    return round(lo + slider_val / 200.0 * (hi - lo))


def _eci_to_slider(j: str, posn: float) -> int:
    lo, hi = ECI_POSN_OPEN[j], ECI_POSN_CLOSED[j]
    return round(max(0.0, min(200.0, (posn - lo) / (hi - lo) * 200.0)))


# ECI built-in grip IDs (CurrentGripID.value)
ECI_GRIP_IDS: dict[str, int] = {
    'Tripod':       1,  'Power':        2,  'Trigger':      3,
    'Prec. Open':   4,  'Prec. Closed': 5,  'Key':          6,
    'Finger':       7,  'Cylinder':     8,  'Column':       9,
    'Relaxed':     10,  'Glove':       11,  'Tap':         12,
    'Grab':        13,  'Tripod Open': 14,
}
ECI_GRIP_NAMES: dict[int, str] = {v: k for k, v in ECI_GRIP_IDS.items()}

ECI_GRIP_GAZEBO: dict[str, dict[str, int]] = {
    'Tripod':       {'Thumb': 125, 'Index': 115, 'Middle': 115, 'Ring':   0, 'Little':  0, 'Rotate': 145},
    'Power':        {'Thumb': 155, 'Index': 165, 'Middle': 165, 'Ring': 160, 'Little': 155, 'Rotate':  40},
    'Trigger':      {'Thumb': 100, 'Index':   0, 'Middle': 140, 'Ring': 140, 'Little': 140, 'Rotate':  70},
    'Prec. Open':   {'Thumb':  50, 'Index':  50, 'Middle':   0, 'Ring':   0, 'Little':   0, 'Rotate': 155},
    'Prec. Closed': {'Thumb': 105, 'Index': 100, 'Middle':   0, 'Ring':   0, 'Little':   0, 'Rotate': 155},
    'Key':          {'Thumb': 115, 'Index': 130, 'Middle': 130, 'Ring': 125, 'Little': 115, 'Rotate':  10},
    'Finger':       {'Thumb':  60, 'Index':   0, 'Middle': 100, 'Ring': 100, 'Little': 100, 'Rotate':  60},
    'Cylinder':     {'Thumb': 130, 'Index': 150, 'Middle': 155, 'Ring': 150, 'Little': 140, 'Rotate':  35},
    'Column':       {'Thumb': 100, 'Index': 140, 'Middle': 140, 'Ring': 140, 'Little': 140, 'Rotate':  80},
    'Relaxed':      {'Thumb':  20, 'Index':  20, 'Middle':  20, 'Ring':  20, 'Little':  20, 'Rotate':   5},
    'Glove':        {'Thumb':   0, 'Index':   0, 'Middle':   0, 'Ring':   0, 'Little':   0, 'Rotate':   0},
    'Tap':          {'Thumb':   0, 'Index':   0, 'Middle': 160, 'Ring': 160, 'Little': 160, 'Rotate':  50},
    'Grab':         {'Thumb': 165, 'Index': 175, 'Middle': 175, 'Ring': 175, 'Little': 170, 'Rotate':  45},
    'Tripod Open':  {'Thumb':  60, 'Index':  50, 'Middle':  50, 'Ring':   0, 'Little':   0, 'Rotate': 145},
}

PROJECT_GRIP_ECI: dict[str, int] = {
    'Palm Grip (frasco)':      8,   # Cylinder
    'Claw Grip (tubo)':        1,   # Tripod
    'Fingertip Grip (ampola)': 5,   # Prec. Closed
}

MIMIC_JOINTS = [
    ('_lisa_j01',            'Rotate', 1.07337741974876),
    ('_thumb_chassis_j01',   'Rotate', 1.53339618284689),
    ('_thumb_proximal_j01',  'Thumb',  0.72022188617106),
    ('_thumb_distal_j01',    'Thumb',  1.06686018440504),
    ('_thumb_link_j01',      'Thumb',  0.76799454671462),
    ('_thumb_follower_j01',  'Thumb',  0.93732763826281),
    ('_index_proximal_j01',  'Index',  1.51604339913514),
    ('_index_distal_j01',    'Index',  1.33574108836936),
    ('_index_knuckle_j01',   'Index',  1.25181519799450),
    ('_index_follower_j01',  'Index',  0.26422627443924),
    ('_index_link_j01',      'Index',  1.33574038782548),
    ('_middle_proximal_j01', 'Middle', 1.51604368978713),
    ('_middle_distal_j01',   'Middle', 1.34986011532341),
    ('_middle_knuckle_j01',  'Middle', 1.25181499257525),
    ('_middle_follower_j01', 'Middle', 0.26422641895880),
    ('_middle_link_j01',     'Middle', 1.34986028913701),
    ('_ring_proximal_j01',   'Ring',   1.51604328762194),
    ('_ring_distal_j01',     'Ring',   1.34878317629563),
    ('_ring_knuckle_j01',    'Ring',   1.25181510906761),
    ('_ring_follower_j01',   'Ring',   0.26423062522385),
    ('_ring_link_j01',       'Ring',   1.34878364034377),
    ('_little_proximal_j01', 'Little', 1.51604353824541),
    ('_little_distal_j01',   'Little', 1.31664152870820),
    ('_little_knuckle_j01',  'Little', 1.25181529061989),
    ('_little_follower_j01', 'Little', 0.26422625333146),
    ('_little_link_j01',     'Little', 1.31664159359670),
]


# Paleta CRStudio-like (tema claro industrial)
BG          = '#f2f3f5'   # cinza claro (fundo da janela)
PANEL       = '#ffffff'   # branco (cartões)
SURFACE     = '#fafbfc'   # cinza muito claro (linhas alternadas)
BORDER      = '#d6dae0'   # cinza linha
HEADER      = '#2c3e50'   # azul escuro corporativo
HEADER_FG   = '#ffffff'
TEXT        = '#1f2937'
TEXT_DIM    = '#6b7280'
TEXT_MUTED  = '#9ca3af'
VALUE_FG    = '#0f172a'

PRIMARY     = '#2563eb'   # azul ação principal
PRIMARY_HV  = '#1d4ed8'
ACCENT_ARM  = '#0e7490'   # ciano braço
ACCENT_HND  = '#15803d'   # verde mão
DANGER      = '#dc2626'   # vermelho E-stop
DANGER_HV   = '#b91c1c'
WARN        = '#d97706'
OK          = '#16a34a'

BTN_NEUTRAL = '#e5e7eb'   # cinza claro botão neutro
BTN_NEUTRAL_HV = '#d1d5db'
TROUGH      = '#e5e7eb'

COLOR_FRASCO, COLOR_TUBO, COLOR_AMPOLA = '#ea580c', '#0369a1', '#15803d'
_BOX_COLOR = {'box1': 'vermelha', 'box2': 'verde', 'box3': 'azul'}

FONT_TITLE  = ('Segoe UI', 13, 'bold')
FONT_H      = ('Segoe UI', 11, 'bold')
FONT_BODY   = ('Segoe UI', 10)
FONT_LBL    = ('Segoe UI', 9)
FONT_SMALL  = ('Segoe UI', 8)
FONT_MONO   = ('Consolas', 10, 'bold')
FONT_MONO_S = ('Consolas', 9)


def _flat_btn(parent, text, command, *, bg=BTN_NEUTRAL, fg=TEXT,
              hover=None, font=FONT_LBL, padx=10, pady=5, width=None):
    """Botão chato sem borda, com efeito de hover sutil."""
    hover_bg = hover or _shade(bg, -0.08)
    btn = tk.Button(parent, text=text, command=command,
                    bg=bg, fg=fg,
                    activebackground=hover_bg, activeforeground=fg,
                    relief='flat', bd=0, padx=padx, pady=pady,
                    font=font, cursor='hand2',
                    highlightthickness=1, highlightbackground=BORDER,
                    highlightcolor=BORDER)
    if width:
        btn.config(width=width)
    btn.bind('<Enter>', lambda e: btn.config(bg=hover_bg))
    btn.bind('<Leave>', lambda e: btn.config(bg=bg))
    return btn


def _hdr_btn(parent, icon, label, command, *, bg=BTN_NEUTRAL, fg=TEXT,
             font=FONT_LBL, padx=12, pady=5):
    """Botão estilizado para a barra superior: ícone Unicode + label."""
    state = {'bg': bg, 'fg': fg}
    text = f' {icon}  {label} ' if icon else f' {label} '
    btn = tk.Button(parent, text=text, command=command,
                    bg=bg, fg=fg,
                    activebackground=_shade(bg, -0.08),
                    activeforeground=fg,
                    relief='flat', bd=0, padx=padx, pady=pady,
                    font=font, cursor='hand2',
                    highlightthickness=0)

    def _on_enter(_e):
        btn.config(bg=_shade(state['bg'], -0.08))

    def _on_leave(_e):
        btn.config(bg=state['bg'])

    btn.bind('<Enter>', _on_enter)
    btn.bind('<Leave>', _on_leave)

    def set_state(icon: str, label: str, bg: str, fg: str = 'white'):
        state['bg'] = bg
        state['fg'] = fg
        new_text = f' {icon}  {label} ' if icon else f' {label} '
        btn.config(text=new_text, bg=bg, fg=fg,
                   activebackground=_shade(bg, -0.08),
                   activeforeground=fg)

    btn.set_state = set_state  # type: ignore[attr-defined]
    return btn


def _shade(hex_color: str, amount: float) -> str:
    """Clareia (amount>0) ou escurece (amount<0) uma cor HEX."""
    h = hex_color.lstrip('#')
    r, g, b = int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16)
    if amount >= 0:
        r = int(r + (255 - r) * amount)
        g = int(g + (255 - g) * amount)
        b = int(b + (255 - b) * amount)
    else:
        r = int(r * (1 + amount))
        g = int(g * (1 + amount))
        b = int(b * (1 + amount))
    r, g, b = max(0, min(255, r)), max(0, min(255, g)), max(0, min(255, b))
    return f'#{r:02x}{g:02x}{b:02x}'


def _card(parent, title: str | None = None):
    """Cria um container 'card' com borda fina e cabeçalho opcional."""
    outer = tk.Frame(parent, bg=BORDER, bd=0)
    inner = tk.Frame(outer, bg=PANEL)
    inner.pack(fill='both', expand=True, padx=1, pady=1)
    if title:
        ttl = tk.Label(inner, text=title, font=FONT_H,
                       bg=PANEL, fg=TEXT, anchor='w',
                       padx=12, pady=8)
        ttl.pack(fill='x')
        tk.Frame(inner, bg=BORDER, height=1).pack(fill='x')
    return outer, inner


class StatusLED(tk.Canvas):
    """Pequeno LED circular usado nos badges do cabeçalho."""

    def __init__(self, parent, **kw):
        super().__init__(parent, width=12, height=12,
                         bg=kw.pop('bg', HEADER), highlightthickness=0)
        self._dot = self.create_oval(2, 2, 11, 11, fill=TEXT_MUTED, outline='')

    def set_state(self, color: str):
        self.itemconfig(self._dot, fill=color)


class ManualControlNode(Node):
    """Nó ROS 2 + GUI Tkinter para controle manual da célula (estilo CRStudio)."""

    def __init__(self, root: tk.Tk):
        super().__init__('manual_control')
        self._pending_hand_after: str | None = None
        self.root = root

        cb = ReentrantCallbackGroup()

        self.arm_pub = self.create_publisher(
            JointTrajectory, '/cr10_group_controller/joint_trajectory', 10)
        self.hand_pub = self.create_publisher(
            JointTrajectory, '/hand_position_controller/joint_trajectory', 10)

        # Serviços da esteira e do executor
        self._cli = {
            name: self.create_client(Trigger, name, callback_group=cb)
            for name in ('/conveyor/retreat', '/conveyor/reset',
                         *(f'/conveyor/spawn_{o}' for o in OBJ_BIN),
                         *(f'/cell/{what}_{o}' for o in OBJ_BIN
                           for what in ('approach', 'hover', 'pick')),
                         '/cell/close_hand', '/cell/deliver', '/cell/go_home',
                         '/cell/next_phase', '/cell/stop')}
        self._cli['/cell/step_by_step'] = self.create_client(
            SetBool, '/cell/step_by_step', callback_group=cb)
        self._cli_param = self.create_client(
            SetParameters, '/grasp_executor/set_parameters', callback_group=cb)

        self._conveyor_state: dict = {}
        self._last_detection: str | None = None
        self._status_q: queue.Queue = queue.Queue()

        self.create_subscription(
            String, '/conveyor/status', self._cb_conveyor, 10,
            callback_group=cb)
        self.create_subscription(
            Detection2DArray, '/detected_objects', self._cb_detection, 10,
            callback_group=cb)
        # Executor: último /cell/status, quando chegou, e o que a tela já mostrou
        self._cell: dict = {}
        self._t_cell = 0.0
        self._cell_q: queue.Queue = queue.Queue()
        self._cell_state: str | None = None
        self._cell_hand_n: int | None = None    # comandos da mão já repetidos
        self._phase = ''
        self._phase_colors = dict.fromkeys(PHASES, TEXT_MUTED)
        self.create_subscription(
            String, '/cell/status', self._cb_cell, 10, callback_group=cb)

        # Posição medida: braço em graus, mão em 0..200
        self._arm_pos: dict[str, float] = {}
        self._hand_sim: dict[str, int] = {}
        self._arm_target: dict[str, float] | None = None  # onde o braço está
        #                                       ou para onde esta tela o mandou
        self._hand_base: dict[str, int] = {}    # onde cada dedo parou
        self._arm_free_at = self._hand_free_at = 0.0    # fim do último comando
        self.create_subscription(
            JointState, '/joint_states', self._cb_joint_state, 1,
            callback_group=cb)

        # Força dos dedos na simulação (0-255), do controlador da mão
        self._sim_force: dict[str, int] = {}
        self.create_subscription(
            JointTrajectoryControllerState,
            '/hand_position_controller/controller_state',
            self._cb_hand_controller, 1, callback_group=cb)

        # ECI real-hand (lazy)
        self._eci_enabled = False
        eci_prefix = self.declare_parameter('eci_prefix', '/covvi/hand').value
        self._eci_prefix: str = eci_prefix
        self._eci_grip_id: int | None = None
        self._eci_posn: dict[str, int] = {}
        self._eci_last_sent: str | None = None
        self._eci_posn_after: str | None = None
        self._eci_srv = None
        self._eci_msg = None
        self._cli_eci = None
        self._cli_eci_posn = None
        self._cli_eci_cfg = None
        self._cli_eci_stop: tuple = ()
        self._eci_cfg_asked = False
        self._cli_hand_pwr_on = None
        self._cli_hand_pwr_off = None
        self._hand_powered: bool = False

        # Conexão com o driver ECI (subprocesso `covvi_hand_driver server`)
        self._hand_proc: subprocess.Popen | None = None
        self._hand_ip_var: tk.StringVar | None = None  # set em _build_header

        # Sistema de colisão: desligado por padrão (operador habilita via
        # toggle do header quando quiser proteção).
        self._collision_enabled: bool = False

        self._build_ui()
        self.root.protocol('WM_DELETE_WINDOW', self.root.quit)
        self.root.deiconify()
        self._sync()
        self._poll_status()

    # Conveyor, executor & detection callbacks (thread do ROS: só guardam)
    def _cb_conveyor(self, msg: String):
        try:
            self._conveyor_state = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _cb_cell(self, msg: String):
        try:
            self._cell = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self._t_cell = time.monotonic()
        self._cell_q.put(self._cell)

    def _cb_joint_state(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in ARM_JOINTS):
            self._arm_pos = {j: math.degrees(pos[j]) for j in ARM_JOINTS}
        if all(j in pos for j in HAND_JOINTS):
            self._hand_sim = {j: _hand_rad_to_slider(j, pos[j])
                              for j in HAND_JOINTS}

    def _cb_hand_controller(self, msg: JointTrajectoryControllerState):
        err = dict(zip(msg.joint_names, msg.error.positions))
        self._sim_force = {
            f: int(255 * min(1.0, max(
                abs(err.get(f'_{f.lower()}_{part}_j01', 0.0))
                for part in ('proximal', 'distal')) / _MAX_TORQUE_ERR))
            for f in _FINGERS}

    def _cb_detection(self, msg: Detection2DArray):
        if msg.detections:
            try:
                cls = msg.detections[0].results[0].hypothesis.class_id
                self._last_detection = cls if cls in OBJ_BIN else None
            except (IndexError, AttributeError):
                self._last_detection = None
        else:
            self._last_detection = None

    def _call(self, name: str, pending_msg: str | None = None, request=None):
        """Pede `name` à esteira ou ao executor; a resposta vai para a barra."""
        cli = self._cli[name]
        if not cli.service_is_ready():
            self._set_status(f'Serviço {name} indisponível', _CLR=DANGER)
            return
        if pending_msg:
            self._set_status(pending_msg, _CLR=WARN)
        future = cli.call_async(request or Trigger.Request())

        def _done(f):
            try:
                res = f.result()
                color = OK if res.success else DANGER
                self._status_q.put((res.message, color))
            except Exception as exc:
                self._status_q.put((str(exc), DANGER))

        future.add_done_callback(_done)

    # ECI callbacks
    def _cb_eci_grip(self, msg) -> None:
        self._eci_grip_id = int(msg.grip_id.value)

    def _cb_eci_posn(self, msg) -> None:
        self._eci_posn = {
            'Thumb':  msg.thumb_pos, 'Index':  msg.index_pos,
            'Middle': msg.middle_pos, 'Ring':   msg.ring_pos,
            'Little': msg.little_pos, 'Rotate': msg.rotate_pos,
        }

    def _cb_eci_touch(self, msg) -> None:
        """DigitTouchAllMsg: força de toque por dedo (0-255)."""
        self._touch_values = {
            'Thumb':  int(msg.thumb_touch),
            'Index':  int(msg.index_touch),
            'Middle': int(msg.middle_touch),
            'Ring':   int(msg.ring_touch),
            'Little': int(msg.little_touch),
        }

    def _cb_eci_current(self, msg) -> None:
        """MotorCurrentAllMsg: corrente do motor por dedo (0-255, proxy de força)."""
        self._current_values = {
            'Thumb':  int(msg.thumb_current),
            'Index':  int(msg.index_current),
            'Middle': int(msg.middle_current),
            'Ring':   int(msg.ring_current),
            'Little': int(msg.little_current),
        }

    def _send_eci_grip(self, grip_id: int, label: str) -> None:
        if not self._eci_enabled or self._cli_eci is None:
            return
        if not self._cli_eci.service_is_ready():
            self._status_q.put(
                (f'ECI SetCurrentGrip indisponível ({self._eci_prefix})', DANGER))
            return
        self._cancel_eci_posn()     # uma posição atrasada desfaria a preensão
        req = self._eci_srv.SetCurrentGrip.Request()
        req.grip_id = self._eci_msg.CurrentGripID()
        req.grip_id.value = grip_id
        self._eci_last_sent = label
        future = self._cli_eci.call_async(req)

        def _done(f):
            try:
                f.result()
                self._status_q.put(
                    (f'ECI > {label} (id={grip_id})', OK))
            except Exception as exc:
                self._status_q.put((f'ECI erro: {exc}', DANGER))

        future.add_done_callback(_done)

    def _cancel_eci_posn(self) -> None:
        if self._eci_posn_after is not None:
            self.root.after_cancel(self._eci_posn_after)
            self._eci_posn_after = None

    def _schedule_eci_posn(self, vals: dict) -> None:
        if not self._eci_enabled or self._cli_eci_posn is None:
            return
        self._cancel_eci_posn()
        self._eci_posn_after = self.root.after(
            60, lambda v=dict(vals): self._send_eci_posn_now(v))

    def _send_eci_posn_now(self, vals: dict) -> None:
        self._eci_posn_after = None
        if not self._eci_enabled or self._cli_eci_posn is None:
            return
        if not self._cli_eci_posn.service_is_ready():
            self._status_q.put(
                (f'ECI SetDigitPosn indisponível ({self._eci_prefix})', DANGER))
            return
        req = self._eci_srv.SetDigitPosn.Request()
        req.speed = self._eci_msg.Speed()
        req.speed.value = 50
        for j in HAND_JOINTS:
            setattr(req, j.lower(), _slider_to_eci(j, vals[j]))
        self._eci_last_sent = (
            f"T:{req.thumb} I:{req.index} M:{req.middle} "
            f"R:{req.ring} L:{req.little} Rot:{req.rotate}"
        )
        future = self._cli_eci_posn.call_async(req)
        future.add_done_callback(lambda f: None)

    def _toggle_hand_power(self) -> None:
        """Liga/desliga a alimentação da mão COVVI via SetHandPowerOn/Off."""
        if not self._eci_enabled:
            self._set_status(
                'Ligue o ECI primeiro (clique Conectar ou ECI ON).',
                _CLR=DANGER)
            return
        try:
            import covvi_interfaces.srv as _eci_srv
        except ImportError:
            self._set_status(
                'covvi_interfaces não instalado — source o workspace.',
                _CLR=DANGER)
            return

        if self._cli_hand_pwr_on is None:
            cb = ReentrantCallbackGroup()
            self._cli_hand_pwr_on = self.create_client(
                _eci_srv.SetHandPowerOn,
                f'{self._eci_prefix}/SetHandPowerOn',
                callback_group=cb)
            self._cli_hand_pwr_off = self.create_client(
                _eci_srv.SetHandPowerOff,
                f'{self._eci_prefix}/SetHandPowerOff',
                callback_group=cb)

        cli = self._cli_hand_pwr_off if self._hand_powered \
            else self._cli_hand_pwr_on
        req_cls = _eci_srv.SetHandPowerOff if self._hand_powered \
            else _eci_srv.SetHandPowerOn
        target = not self._hand_powered

        if not cli.service_is_ready():
            self._set_status(
                f'Serviço {cli.srv_name} indisponível.', _CLR=DANGER)
            return

        future = cli.call_async(req_cls.Request())

        def _done(_f):
            try:
                _f.result()
            except Exception as exc:
                self._status_q.put(
                    (f'Erro Power {"ON" if target else "OFF"}: {exc}',
                     DANGER))
                return
            self._hand_powered = target
            self._status_q.put(
                (f'Mão {"LIGADA" if target else "DESLIGADA"}.',
                 OK if target else TEXT_DIM))

        future.add_done_callback(_done)

    def _refresh_hand_power_btn(self) -> None:
        if self._hand_powered:
            self._pwr_btn.set_state('⏻', 'PWR ON', OK, 'white')
        else:
            self._pwr_btn.set_state('⏻', 'PWR OFF', BTN_NEUTRAL, TEXT)

    def _toggle_collision(self) -> None:
        """Alterna o sistema anticolisão (default OFF). Quando ON o braço
        é freado antes de obstáculos; quando OFF os comandos passam sem
        verificação (modo de jog livre)."""
        self._collision_enabled = not self._collision_enabled
        if self._collision_enabled:
            self._col_btn.set_state('⊘', 'COL ON', ACCENT_ARM, 'white')
            self._set_status(
                'Colisão habilitada — comandos serão verificados.',
                _CLR=OK)
        else:
            self._col_btn.set_state('⊘', 'COL OFF', BTN_NEUTRAL, TEXT)
            self._set_status(
                'Colisão desabilitada — comandos serão enviados sem '
                'verificação. Cuidado com a esteira/caixas.', _CLR=WARN)

    def _toggle_eci(self) -> None:
        if self._eci_enabled:
            self._eci_enabled = False
            self._cancel_eci_posn()
            self._hand_base = {}
            self._eci_btn.set_state('◉', 'ECI OFF', BTN_NEUTRAL, TEXT)
            self._led_eci.set_state(TEXT_MUTED)
            self._lbl_eci.config(text='desativada', fg=TEXT_DIM)
            self._force_src_lbl.config(
                text='(simulado — torque das falanges)', fg=TEXT_MUTED)
            self._set_status('Mão real desativada', _CLR=TEXT_DIM)
            return

        if self._cli_eci is None:
            try:
                import covvi_interfaces.srv as _eci_srv
                import covvi_interfaces.msg as _eci_msg
            except ImportError:
                self._set_status(
                    'covvi_interfaces não instalado — instale e recompile.',
                    _CLR=DANGER)
                return
            self._eci_srv = _eci_srv
            self._eci_msg = _eci_msg
            cb = ReentrantCallbackGroup()
            self._cli_eci = self.create_client(
                _eci_srv.SetCurrentGrip,
                f'{self._eci_prefix}/SetCurrentGrip',
                callback_group=cb)
            self._cli_eci_posn = self.create_client(
                _eci_srv.SetDigitPosn,
                f'{self._eci_prefix}/SetDigitPosn',
                callback_group=cb)
            self._cli_eci_cfg = self.create_client(
                _eci_srv.SetRealtimeCfg,
                f'{self._eci_prefix}/SetRealtimeCfg',
                callback_group=cb)
            self._cli_eci_stop = tuple(
                self.create_client(srv, f'{self._eci_prefix}/{srv.__name__}',
                                   callback_group=cb)
                for srv in (_eci_srv.SetDigitPosnStop,
                            _eci_srv.SetDirectControlStop))
            # Sensores de força/toque da mão COVVI
            self.create_subscription(
                _eci_msg.DigitTouchAllMsg,
                f'{self._eci_prefix}/DigitTouchAllMsg',
                self._cb_eci_touch, 10, callback_group=cb)
            self.create_subscription(
                _eci_msg.MotorCurrentAllMsg,
                f'{self._eci_prefix}/MotorCurrentAllMsg',
                self._cb_eci_current, 10, callback_group=cb)
            self.create_subscription(
                _eci_msg.CurrentGripMsg,
                f'{self._eci_prefix}/CurrentGripMsg',
                self._cb_eci_grip, 10, callback_group=cb)
            self.create_subscription(
                _eci_msg.DigitPosnAllMsg,
                f'{self._eci_prefix}/DigitPosnAllMsg',
                self._cb_eci_posn, 10, callback_group=cb)

        self._eci_posn = {}
        self._hand_base = {}
        self._eci_cfg_asked = False
        self._eci_enabled = True
        self._eci_btn.set_state('◉', 'ECI ON', ACCENT_HND, 'white')
        self._force_src_lbl.config(
            text='(real — DigitTouch + MotorCurrent)', fg=ACCENT_HND)
        self._set_status(f'Mão real ativada ({self._eci_prefix})', _CLR=OK)

    # ──────────────────────────────────────────────────────── REAL-HAND CONNECT
    def _connect_real_hand(self) -> None:
        """Sobe `covvi_hand_driver server <IP>` num subprocesso e ativa o ECI."""
        if self._hand_proc is not None and self._hand_proc.poll() is None:
            self._set_status('Driver da mão já em execução.', _CLR=WARN)
            return

        ip = (self._hand_ip_var.get() if self._hand_ip_var else '').strip()
        if not ip:
            self._set_status('Informe o IP da mão COVVI.', _CLR=DANGER)
            return

        # Quebrar o eci_prefix em (namespace, name) para o remap do ROS.
        parts = self._eci_prefix.strip('/').split('/')
        ns = '/' + parts[0]
        name = parts[1] if len(parts) > 1 else 'server'

        cmd = ['ros2', 'run', 'covvi_hand_driver', 'server', ip,
               '--ros-args',
               '--remap', f'__ns:={ns}',
               '--remap', f'__name:={name}']
        try:
            self._hand_proc = subprocess.Popen(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.STDOUT,
                preexec_fn=os.setsid)
        except FileNotFoundError:
            self._set_status(
                'ros2 não encontrado no PATH. Faça source do workspace antes.',
                _CLR=DANGER)
            self._hand_proc = None
            return
        except Exception as exc:
            self._set_status(f'Erro ao iniciar driver: {exc}', _CLR=DANGER)
            self._hand_proc = None
            return

        self._connect_btn.set_state('⚡', 'Conectando…', PRIMARY_HV, 'white')
        self._connect_btn.config(state='disabled')
        self._set_status(
            f'Iniciando driver da mão em {ip} (aguarde 2 s)…', _CLR=WARN)
        self.root.after(2200, self._post_connect_real_hand)

    def _post_connect_real_hand(self) -> None:
        """Verifica o subprocesso e ativa o toggle ECI automaticamente."""
        proc = self._hand_proc
        if proc is None or proc.poll() is not None:
            self._set_status(
                'Driver da mão falhou ao iniciar — veja o terminal.',
                _CLR=DANGER)
            self._connect_btn.set_state('⚡', 'Conectar', PRIMARY, 'white')
            self._connect_btn.config(state='normal',
                                     command=self._connect_real_hand)
            self._hand_proc = None
            return

        if not self._eci_enabled:
            self._toggle_eci()

        self._connect_btn.set_state('⚡', 'Desconectar', DANGER, 'white')
        self._connect_btn.config(state='normal',
                                 command=self._disconnect_real_hand)

    def _disconnect_real_hand(self) -> None:
        """Mata o subprocesso do driver e desativa o ECI."""
        if self._eci_enabled:
            self._toggle_eci()
        self._stop_hand_driver()
        self._connect_btn.set_state('⚡', 'Conectar', PRIMARY, 'white')
        self._connect_btn.config(state='normal',
                                 command=self._connect_real_hand)
        self._set_status('Mão real desconectada.', _CLR=TEXT_DIM)

    def _stop_hand_driver(self) -> None:
        proc = self._hand_proc
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                proc.wait(timeout=2.0)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        self._hand_proc = None

    def _estop(self) -> None:
        """Para o ciclo, o braço e a mão onde estão. Não abre a mão (soltaria o
        objeto) nem leva o braço à Home."""
        self._cancel_eci_posn()
        self._call('/cell/stop')
        if self._arm_pos:
            self._send_arm(self._arm_pos, 0.2)
        if self._eci_enabled:
            for cli in self._cli_eci_stop:
                if cli.service_is_ready():
                    cli.call_async(cli.srv_type.Request())
        self._set_status('E-STOP — braço e mão parados onde estavam.',
                         _CLR=DANGER)

    # UI construction
    def _build_ui(self):
        self.root.title('CR10 + COVVI  —  Manual Control')
        self.root.configure(bg=BG)
        self.root.minsize(1080, 720)

        style = ttk.Style()
        style.theme_use('clam')

        # Notebook (abas)
        style.configure('TNotebook', background=BG, borderwidth=0)
        style.configure('TNotebook.Tab', background=BTN_NEUTRAL,
                        foreground=TEXT, padding=(18, 8), font=FONT_LBL,
                        borderwidth=0)
        style.map('TNotebook.Tab',
                  background=[('selected', PANEL)],
                  foreground=[('selected', PRIMARY)],
                  expand=[('selected', [0, 0, 0, 0])])

        # Separator
        style.configure('Sep.TFrame', background=BORDER)

        self._build_header()
        self._build_statusbar()     # antes das abas: numa janela baixa não some
        self._build_tabs()

    # ──────────────────────────────────────────────────────── HEADER
    def _build_header(self):
        # Bandeira azul mais alta para caber título, badges, conexão e E-STOP
        hdr = tk.Frame(self.root, bg=HEADER, height=110)
        hdr.pack(fill='x', side='top')
        hdr.pack_propagate(False)

        # Linha 1 — título à esquerda, conexão e E-STOP à direita ─────────
        top = tk.Frame(hdr, bg=HEADER)
        top.pack(fill='x', padx=18, pady=(10, 0))

        title_box = tk.Frame(top, bg=HEADER)
        title_box.pack(side='left')
        tk.Label(title_box, text='CR10 + COVVI', font=FONT_TITLE,
                 bg=HEADER, fg=HEADER_FG).pack(anchor='w')
        tk.Label(title_box, text='Célula de Manufatura — Manual Control',
                 font=FONT_SMALL, bg=HEADER, fg='#cbd5e1').pack(anchor='w')

        # E-STOP no extremo direito — ícone de parada (■)
        estop = _hdr_btn(
            top, '⏹', 'E-STOP', self._estop,
            bg=DANGER, fg='white',
            font=('Segoe UI', 11, 'bold'),
            padx=20, pady=10)
        estop.bind('<Enter>',
                    lambda e, b=estop: b.config(bg=DANGER_HV), add='+')
        estop.bind('<Leave>',
                    lambda e, b=estop: b.config(bg=DANGER), add='+')
        estop.pack(side='right', padx=(12, 0))

        # Painel de conexão à mão real (rótulo + IP + Conectar + ECI)
        conn = tk.Frame(top, bg=HEADER)
        conn.pack(side='right')

        tk.Label(conn, text='MÃO COVVI', font=FONT_SMALL,
                 bg=HEADER, fg='#cbd5e1'
                 ).grid(row=0, column=0, columnspan=3, sticky='w',
                        pady=(0, 2))

        tk.Label(conn, text='IP:', font=FONT_LBL,
                 bg=HEADER, fg=HEADER_FG
                 ).grid(row=1, column=0, sticky='w', padx=(0, 6))

        self._hand_ip_var = tk.StringVar(value='192.168.5.105')
        ip_entry = tk.Entry(conn, textvariable=self._hand_ip_var,
                            width=16, font=FONT_MONO_S, bg='white',
                            fg=TEXT, relief='flat', bd=0,
                            highlightthickness=1,
                            highlightbackground=BORDER,
                            highlightcolor=PRIMARY,
                            justify='center')
        ip_entry.grid(row=1, column=1, padx=(0, 8), ipady=4, sticky='w')

        # ⚡ = link/plug (conectar)
        self._connect_btn = _hdr_btn(
            conn, '⚡', 'Conectar', self._connect_real_hand,
            bg=PRIMARY, fg='white', font=FONT_LBL, padx=14, pady=5)
        self._connect_btn.grid(row=1, column=2, sticky='w', padx=(0, 8))

        # ◉ = sinal (ECI = canal de comunicação)
        self._eci_btn = _hdr_btn(
            conn, '◉', 'ECI OFF', self._toggle_eci,
            bg=BTN_NEUTRAL, fg=TEXT, font=FONT_SMALL, padx=12, pady=5)
        self._eci_btn.grid(row=1, column=3, sticky='w')

        # ⏻ = botão de power (alimentação da mão)
        self._pwr_btn = _hdr_btn(
            conn, '⏻', 'PWR OFF', self._toggle_hand_power,
            bg=BTN_NEUTRAL, fg=TEXT, font=FONT_SMALL, padx=12, pady=5)
        self._pwr_btn.grid(row=1, column=4, sticky='w', padx=(6, 0))

        # ⊘ = barreira / no-go (anticolisão)
        self._col_btn = _hdr_btn(
            conn, '⊘', 'COL OFF', self._toggle_collision,
            bg=BTN_NEUTRAL, fg=TEXT, font=FONT_SMALL, padx=12, pady=5)
        self._col_btn.grid(row=1, column=5, sticky='w', padx=(6, 0))

        # Linha 2 — badges de estado ───────────────────────────────────────
        mid = tk.Frame(hdr, bg=HEADER)
        mid.pack(fill='x', padx=18, pady=(8, 10))

        self._led_arm,  self._lbl_arm  = self._badge(mid, 'Arm',  OK, 'pronto')
        self._led_hand, self._lbl_hand = self._badge(mid, 'Hand', OK, 'pronto')
        self._led_eci,  self._lbl_eci  = self._badge(mid, 'ECI',  TEXT_MUTED,
                                                      'desativada')
        self._led_belt, self._lbl_belt = self._badge(mid, 'Belt', TEXT_MUTED,
                                                      'vazia')

        # Linha 3 — barra de sensores (força/toque por dedo) ──────────────
        self._build_sensor_bar()

    def _badge(self, parent, label: str, led_color: str, text: str):
        cell = tk.Frame(parent, bg=HEADER)
        cell.pack(side='left', padx=10)
        row = tk.Frame(cell, bg=HEADER)
        row.pack(anchor='w')
        led = StatusLED(row, bg=HEADER)
        led.set_state(led_color)
        led.pack(side='left', padx=(0, 5))
        tk.Label(row, text=label, font=FONT_LBL, bg=HEADER,
                 fg='#cbd5e1').pack(side='left')
        lbl = tk.Label(cell, text=text, font=FONT_SMALL, bg=HEADER,
                       fg=HEADER_FG, anchor='w')
        lbl.pack(anchor='w')
        return led, lbl

    # ──────────────────────────────────────────────────────── SENSOR BAR
    def _build_sensor_bar(self):
        """Faixa fina sob o header com 5 bargraphs (T/I/M/R/L)."""
        strip = tk.Frame(self.root, bg=SURFACE, height=52)
        strip.pack(fill='x', side='top')
        strip.pack_propagate(False)
        tk.Frame(strip, bg=BORDER, height=1).pack(fill='x', side='top')

        inner = tk.Frame(strip, bg=SURFACE)
        inner.pack(fill='both', expand=True, padx=14, pady=4)

        tk.Label(inner, text='SENSORES', font=FONT_SMALL,
                 bg=SURFACE, fg=TEXT_MUTED).pack(side='left', padx=(0, 12))

        self._force_widgets: dict[str, tuple[tk.Canvas, tk.Label]] = {}
        # Mão real: toque e corrente do motor.
        self._touch_values:   dict[str, int] = {j: 0 for j in
                                                ('Thumb', 'Index', 'Middle',
                                                 'Ring', 'Little')}
        self._current_values: dict[str, int] = dict(self._touch_values)

        self._force_mode_var = tk.StringVar(value='sim')

        for finger in ('Thumb', 'Index', 'Middle', 'Ring', 'Little'):
            cell = tk.Frame(inner, bg=SURFACE)
            cell.pack(side='left', padx=8, fill='y')

            tk.Label(cell, text=finger[0], font=('Segoe UI', 9, 'bold'),
                     bg=SURFACE, fg=TEXT_DIM, width=2
                     ).grid(row=0, column=0, sticky='w', padx=(0, 4))

            cv = tk.Canvas(cell, width=110, height=10,
                           bg='white', highlightthickness=1,
                           highlightbackground=BORDER, bd=0)
            cv.grid(row=0, column=1, sticky='w')
            cv.create_rectangle(0, 0, 0, 10, fill=ACCENT_HND,
                                outline='', tags='bar')

            val = tk.Label(cell, text='0', font=FONT_MONO_S,
                           bg=SURFACE, fg=VALUE_FG, width=4, anchor='e')
            val.grid(row=0, column=2, sticky='w', padx=(6, 0))

            self._force_widgets[finger] = (cv, val)

        # Indicador de fonte: real (ECI) vs simulado
        self._force_src_lbl = tk.Label(
            inner, text='(simulado — torque das falanges)',
            font=FONT_SMALL, bg=SURFACE, fg=TEXT_MUTED)
        self._force_src_lbl.pack(side='right', padx=(0, 4))

    def _update_force_bar(self, finger: str, value: int):
        """Atualiza um bargraph: largura proporcional ao valor 0..255."""
        if finger not in self._force_widgets:
            return
        cv, val_lbl = self._force_widgets[finger]
        v = max(0, min(255, int(value)))
        width_px = int(110 * v / 255)
        # cor: verde<80, amarelo 80-160, vermelho >160
        if v < 80:
            color = ACCENT_HND
        elif v < 160:
            color = WARN
        else:
            color = DANGER
        cv.coords('bar', 0, 0, width_px, 10)
        cv.itemconfig('bar', fill=color)
        val_lbl.config(text=str(v))

    # ──────────────────────────────────────────────────────── TABS
    def _build_tabs(self):
        wrapper = tk.Frame(self.root, bg=BG)
        wrapper.pack(fill='both', expand=True, padx=14, pady=12)

        nb = ttk.Notebook(wrapper)
        nb.pack(fill='both', expand=True)

        tab_jog = tk.Frame(nb, bg=BG, padx=14, pady=14)
        tab_hand = tk.Frame(nb, bg=BG, padx=14, pady=14)
        tab_cell = tk.Frame(nb, bg=BG, padx=14, pady=14)
        nb.add(tab_jog,  text='  Jog (Braço)  ')
        nb.add(tab_hand, text='  Mão COVVI  ')
        nb.add(tab_cell, text='  Célula  ')

        self._build_arm_tab(tab_jog)
        self._build_hand_tab(tab_hand)
        self._build_cell_tab(tab_cell)

    # ──────────────────────────────────────────────────────── ARM TAB
    def _build_arm_tab(self, parent):
        parent.columnconfigure(0, weight=3)
        parent.columnconfigure(1, weight=2)
        parent.rowconfigure(0, weight=1)

        # Cartão 1: sliders por junta
        card_jog, jog_body = _card(parent, 'Posição articular (graus)')
        card_jog.grid(row=0, column=0, sticky='nsew', padx=(0, 8))

        body = tk.Frame(jog_body, bg=PANEL, padx=14, pady=8)
        body.pack(fill='both', expand=True)

        self.arm_sliders: dict[str, tk.Scale] = {}
        self.arm_value_vars: dict[str, tk.StringVar] = {}
        self.arm_entries: dict[str, tk.Entry] = {}
        for i, j in enumerate(ARM_JOINTS):
            lo, hi = ARM_LIMITS_DEG[j]
            row_bg = SURFACE if i % 2 == 0 else PANEL
            row = tk.Frame(body, bg=row_bg)
            row.pack(fill='x', pady=0, ipady=6)

            tk.Label(row, text=j.upper(), font=FONT_H,
                     bg=row_bg, fg=ACCENT_ARM, width=8, anchor='w',
                     padx=8).pack(side='left')

            var = tk.StringVar(value=' +0°')
            self.arm_value_vars[j] = var
            ent = tk.Entry(row, textvariable=var, font=FONT_MONO,
                           bg=row_bg, fg=VALUE_FG, width=7,
                           justify='right', relief='flat', bd=0,
                           highlightthickness=1,
                           highlightbackground=row_bg,
                           highlightcolor=PRIMARY,
                           insertbackground=VALUE_FG)
            ent.pack(side='right', padx=8, ipady=2)
            ent.bind('<Return>',
                     lambda e, jn=j: (self._arm_entry_commit(jn),
                                       e.widget.master.focus_set()))
            ent.bind('<FocusOut>',
                     lambda e, jn=j: self._arm_entry_commit(jn))
            ent.bind('<FocusIn>', self._entry_focus)
            ent.bind('<Escape>',
                     lambda e, jn=j: (self._arm_entry_restore(jn),
                                       e.widget.master.focus_set()))
            self.arm_entries[j] = ent

            tk.Label(row, text=f'{hi:+d}', font=FONT_SMALL,
                     bg=row_bg, fg=TEXT_MUTED, width=5).pack(side='right')

            sl = tk.Scale(row, from_=lo, to=hi, resolution=1,
                          orient='horizontal', showvalue=False,
                          bg=row_bg, troughcolor=TROUGH,
                          activebackground=ACCENT_ARM, fg=row_bg,
                          highlightthickness=0, sliderrelief='flat',
                          sliderlength=18, width=10,
                          command=lambda v, jn=j:
                                  self._arm_slider_changed(v, jn))
            self._place(sl, 0)
            sl.pack(side='left', fill='x', expand=True, padx=(4, 4))

            tk.Label(row, text=f'{lo:+d}', font=FONT_SMALL,
                     bg=row_bg, fg=TEXT_MUTED, width=5).pack(side='left')
            self.arm_sliders[j] = sl

        # Duração + velocidade
        ctrl = tk.Frame(body, bg=PANEL, pady=12)
        ctrl.pack(fill='x')
        tk.Label(ctrl, text='Duração do movimento', font=FONT_LBL,
                 bg=PANEL, fg=TEXT_DIM).pack(side='left')
        self.dur_val_lbl = tk.Label(ctrl, text='2.0 s', font=FONT_MONO,
                                     bg=PANEL, fg=PRIMARY, width=7)
        self.dur_val_lbl.pack(side='right')
        self.time_sl = tk.Scale(
            ctrl, from_=0.3, to=8.0, resolution=0.1,
            orient='horizontal', length=240, showvalue=False,
            bg=PANEL, troughcolor=TROUGH, activebackground=PRIMARY,
            highlightthickness=0, sliderrelief='flat',
            sliderlength=16, width=8,
            command=lambda v: self.dur_val_lbl.config(text=f'{float(v):.1f} s'))
        self.time_sl.set(2.0)
        self.time_sl.pack(side='right', padx=10)

        # Cartão 2: presets
        card_p, p_body = _card(parent, 'Poses pré-calculadas')
        card_p.grid(row=0, column=1, sticky='nsew', padx=(8, 0))

        pad = tk.Frame(p_body, bg=PANEL, padx=14, pady=10)
        pad.pack(fill='both', expand=True)

        tk.Label(pad, text='POSES BASE', font=FONT_SMALL,
                 bg=PANEL, fg=TEXT_MUTED).pack(anchor='w', pady=(0, 4))
        for label, command in (
                ('Home', lambda: self._call('/cell/go_home', 'Indo para Home…')),
                *((label, lambda p=preset: self._move_arm(p))
                  for label, preset in ARM_PRESETS_BASE.items())):
            b = _flat_btn(pad, label, command=command,
                          bg=PANEL, padx=12, pady=7, font=FONT_BODY)
            b.pack(fill='x', pady=2)

        tk.Label(pad, text='ACIMA DO OBJETO', font=FONT_SMALL,
                 bg=PANEL, fg=TEXT_MUTED).pack(anchor='w', pady=(14, 4))
        approach_colors = {'frasco': COLOR_FRASCO,
                           'tubo':   COLOR_TUBO,
                           'ampola': COLOR_AMPOLA}
        for obj in ('frasco', 'ampola', 'tubo'):
            clr = approach_colors[obj]
            b = tk.Button(
                pad, text=obj.capitalize(), bg=clr, fg='white',
                activebackground=_shade(clr, -0.15),
                activeforeground='white',
                relief='flat', bd=0, padx=12, pady=6,
                font=FONT_BODY, cursor='hand2',
                command=lambda o=obj: self._call(f'/cell/approach_{o}'))
            b.pack(fill='x', pady=2)
        tk.Label(pad,
                 text='Home e estes três botões passam pelo executor: a mão '
                      'vai aberta, por um caminho livre, até cima do objeto '
                      'que está na estação.',
                 font=FONT_SMALL, bg=PANEL, fg=TEXT_MUTED,
                 wraplength=380, justify='left'
                 ).pack(anchor='w', pady=(8, 0))

    # ──────────────────────────────────────────────────────── HAND TAB
    def _build_hand_tab(self, parent):
        parent.columnconfigure(0, weight=3)
        parent.columnconfigure(1, weight=2)
        parent.rowconfigure(0, weight=1)

        # Cartão 1: sliders
        card_s, s_body = _card(parent, 'Dedos (0 = aberto · 200 = fechado)')
        card_s.grid(row=0, column=0, sticky='nsew', padx=(0, 8))

        body = tk.Frame(s_body, bg=PANEL, padx=14, pady=8)
        body.pack(fill='both', expand=True)

        self.hand_sliders: dict[str, tk.Scale] = {}
        self.hand_value_vars: dict[str, tk.StringVar] = {}
        self.hand_entries: dict[str, tk.Entry] = {}
        for i, j in enumerate(HAND_JOINTS):
            row_bg = SURFACE if i % 2 == 0 else PANEL
            row = tk.Frame(body, bg=row_bg)
            row.pack(fill='x', ipady=6)

            tk.Label(row, text=j.upper(), font=FONT_H,
                     bg=row_bg, fg=ACCENT_HND, width=8, anchor='w',
                     padx=8).pack(side='left')

            var = tk.StringVar(value='  0')
            self.hand_value_vars[j] = var
            ent = tk.Entry(row, textvariable=var, font=FONT_MONO,
                           bg=row_bg, fg=VALUE_FG, width=5,
                           justify='right', relief='flat', bd=0,
                           highlightthickness=1,
                           highlightbackground=row_bg,
                           highlightcolor=PRIMARY,
                           insertbackground=VALUE_FG)
            ent.pack(side='right', padx=8, ipady=2)
            ent.bind('<Return>',
                     lambda e, jn=j: (self._hand_entry_commit(jn),
                                       e.widget.master.focus_set()))
            ent.bind('<FocusOut>',
                     lambda e, jn=j: self._hand_entry_commit(jn))
            ent.bind('<FocusIn>', self._entry_focus)
            ent.bind('<Escape>',
                     lambda e, jn=j: (self._hand_entry_restore(jn),
                                       e.widget.master.focus_set()))
            self.hand_entries[j] = ent

            tk.Label(row, text='200', font=FONT_SMALL, bg=row_bg,
                     fg=TEXT_MUTED, width=4).pack(side='right')

            sl = tk.Scale(row, from_=0, to=200, resolution=1,
                          orient='horizontal', showvalue=False,
                          bg=row_bg, troughcolor=TROUGH,
                          activebackground=ACCENT_HND, fg=row_bg,
                          highlightthickness=0, sliderrelief='flat',
                          sliderlength=18, width=10,
                          command=lambda v, jn=j:
                                  self._hand_slider_changed(v, jn))
            self._place(sl, 0)
            sl.pack(side='left', fill='x', expand=True, padx=(4, 4))

            tk.Label(row, text='0', font=FONT_SMALL, bg=row_bg,
                     fg=TEXT_MUTED, width=4).pack(side='left')
            self.hand_sliders[j] = sl

        # Acesso rápido
        quick = tk.Frame(body, bg=PANEL, pady=10)
        quick.pack(fill='x')
        for label, v in (('Abrir tudo', 0), ('Meio', 100), ('Fechar tudo', 200)):
            _flat_btn(quick, label,
                      command=lambda val=v: self._apply_hand(
                          {j: val for j in HAND_JOINTS}),
                      bg=PANEL, padx=12, pady=6, font=FONT_BODY
                      ).pack(side='left', padx=4, fill='x', expand=True)

        # Cartão 2: grips (com scroll vertical — cabe em janelas pequenas)
        card_g, g_body = _card(parent, 'Preensões')
        card_g.grid(row=0, column=1, sticky='nsew', padx=(8, 0))

        canvas = tk.Canvas(g_body, bg=PANEL, highlightthickness=0,
                           bd=0)
        vsb = ttk.Scrollbar(g_body, orient='vertical',
                             command=canvas.yview)
        canvas.configure(yscrollcommand=vsb.set)
        vsb.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)

        pad = tk.Frame(canvas, bg=PANEL, padx=14, pady=10)
        pad_window = canvas.create_window((0, 0), window=pad, anchor='nw')

        def _on_pad_configure(_e):
            canvas.configure(scrollregion=canvas.bbox('all'))
        pad.bind('<Configure>', _on_pad_configure)

        def _on_canvas_configure(e):
            canvas.itemconfigure(pad_window, width=e.width)
        canvas.bind('<Configure>', _on_canvas_configure)

        # Scroll por roda do mouse só quando o cursor está sobre o card.
        def _wheel(e):
            if hasattr(e, 'num') and e.num in (4, 5):
                canvas.yview_scroll(-1 if e.num == 4 else 1, 'units')
            else:
                canvas.yview_scroll(int(-e.delta / 120), 'units')

        def _bind_wheel(_e):
            canvas.bind_all('<MouseWheel>', _wheel)
            canvas.bind_all('<Button-4>', _wheel)
            canvas.bind_all('<Button-5>', _wheel)

        def _unbind_wheel(_e):
            canvas.unbind_all('<MouseWheel>')
            canvas.unbind_all('<Button-4>')
            canvas.unbind_all('<Button-5>')

        canvas.bind('<Enter>', _bind_wheel)
        canvas.bind('<Leave>', _unbind_wheel)

        tk.Label(pad, text='PROJETO', font=FONT_SMALL,
                 bg=PANEL, fg=TEXT_MUTED).pack(anchor='w', pady=(0, 4))
        grip_colors = {
            'Palm Grip (frasco)':      COLOR_FRASCO,
            'Claw Grip (tubo)':        COLOR_TUBO,
            'Fingertip Grip (ampola)': COLOR_AMPOLA,
        }
        for label in ('Palm Grip (frasco)', 'Claw Grip (tubo)',
                      'Fingertip Grip (ampola)'):
            clr = grip_colors[label]
            b = tk.Button(pad, text=label, bg=clr, fg='white',
                          activebackground=_shade(clr, -0.15),
                          activeforeground='white',
                          relief='flat', bd=0, padx=12, pady=7,
                          font=FONT_BODY, cursor='hand2',
                          command=lambda l=label: self._apply_hand(
                              HAND_GRIPS[l], PROJECT_GRIP_ECI[l], l))
            b.pack(fill='x', pady=2)

        # Poses extras (gestos / formas livres)
        tk.Label(pad, text='POSES EXTRAS', font=FONT_SMALL,
                 bg=PANEL, fg=TEXT_MUTED).pack(anchor='w', pady=(14, 4))
        extras = tk.Frame(pad, bg=PANEL)
        extras.pack(fill='x')
        for col in range(2):
            extras.columnconfigure(col, weight=1)
        # Ícone + cor de destaque por pose (glifos universais DejaVu/Symbola).
        pose_style = {
            'Punho':        ('●',  '#7c3aed'),  # roxo — fechamento total
            'Apontar':      ('➤',  '#0ea5e9'),  # ciano — direção
            'Paz (V)':      ('✌',  '#10b981'),  # verde — paz
            'Joinha':       ('▲',  '#f59e0b'),  # âmbar — para cima
            'Rock':         ('♬',  '#ef4444'),  # vermelho — rock
            'Pistola':      ('⌐',  '#475569'),  # cinza — formato L
            'Gancho':       ('⌒',  '#0891b2'),  # azul-petróleo — curva
            'Concha':       ('⌣',  '#a16207'),  # terracota — copo
            'Garra Aberta': ('◯',  '#65a30d'),  # oliva — abertura
            'Contar 3':     ('❸',  '#db2777'),  # rosa — número
        }
        for idx, name in enumerate(HAND_EXTRA_POSES.keys()):
            r, c = divmod(idx, 2)
            glyph, accent = pose_style.get(name, ('◆', ACCENT_HND))
            b = self._make_pose_btn(extras, glyph, name, accent,
                                     lambda n=name: self._apply_hand(
                                         HAND_EXTRA_POSES[n], label=n))
            b.grid(row=r, column=c, sticky='ew', padx=3, pady=3)

        tk.Label(pad, text='COVVI BUILT-IN (ECI)', font=FONT_SMALL,
                 bg=PANEL, fg=TEXT_MUTED).pack(anchor='w', pady=(14, 4))

        grid = tk.Frame(pad, bg=PANEL)
        grid.pack(fill='x')
        names = list(ECI_GRIP_IDS.keys())
        for col in range(2):
            grid.columnconfigure(col, weight=1)
        for idx, name in enumerate(names):
            r, c = divmod(idx, 2)
            b = _flat_btn(grid, name,
                          command=lambda n=name: self._apply_hand(
                              ECI_GRIP_GAZEBO[n], ECI_GRIP_IDS[n], n),
                          bg=PANEL, padx=8, pady=6, font=FONT_LBL)
            b.grid(row=r, column=c, sticky='ew', padx=2, pady=2)

        # Feedback ECI
        fb_outer, fb = _card(pad, None)
        fb_outer.pack(fill='x', pady=(14, 0))
        inner = tk.Frame(fb, bg=PANEL, padx=10, pady=8)
        inner.pack(fill='x')
        tk.Label(inner, text='ECI FEEDBACK', font=FONT_SMALL,
                 bg=PANEL, fg=TEXT_MUTED).pack(anchor='w')

        def _kv(label):
            row = tk.Frame(inner, bg=PANEL)
            row.pack(fill='x', pady=1)
            tk.Label(row, text=label, font=FONT_SMALL, bg=PANEL,
                     fg=TEXT_DIM, width=12, anchor='w').pack(side='left')
            v = tk.Label(row, text='—', font=FONT_MONO_S, bg=PANEL,
                         fg=VALUE_FG, anchor='w')
            v.pack(side='left', fill='x', expand=True)
            return v

        self._eci_grip_lbl = _kv('grip atual')
        self._eci_sent_lbl = _kv('último env.')
        self._eci_posn_lbl = _kv('posições')
        self._eci_posn_lbl.config(text='T:- I:- M:- R:- L:- Rot:-')

    # ──────────────────────────────────────────────────────── CELL TAB
    def _build_cell_tab(self, parent):
        parent.columnconfigure(0, weight=1)
        parent.columnconfigure(1, weight=1)
        parent.rowconfigure(0, weight=0)
        parent.rowconfigure(1, weight=1)

        # Cartão 1: spawn
        card_sp, sp_body = _card(parent, 'Esteira — spawn de objetos')
        card_sp.grid(row=0, column=0, sticky='nsew', padx=(0, 8), pady=(0, 8))

        pad = tk.Frame(sp_body, bg=PANEL, padx=14, pady=12)
        pad.pack(fill='both', expand=True)

        tk.Label(pad, text='Coloca um objeto novo na estação de pick.',
                 font=FONT_SMALL, bg=PANEL, fg=TEXT_DIM
                 ).pack(anchor='w', pady=(0, 8))

        row = tk.Frame(pad, bg=PANEL)
        row.pack(fill='x', pady=(0, 10))
        for label, color in [
            ('Frasco', COLOR_FRASCO),
            ('Tubo',   COLOR_TUBO),
            ('Ampola', COLOR_AMPOLA),
        ]:
            b = tk.Button(
                row, text=label, bg=color, fg='white',
                activebackground=_shade(color, -0.15),
                activeforeground='white',
                relief='flat', bd=0, padx=12, pady=7,
                font=FONT_BODY, cursor='hand2',
                command=lambda l=label: self._call(
                    f'/conveyor/spawn_{l.lower()}', f'Spawnando {l}…'))
            b.pack(side='left', padx=3, fill='x', expand=True)

        tk.Frame(pad, bg=BORDER, height=1).pack(fill='x', pady=8)

        row2 = tk.Frame(pad, bg=PANEL)
        row2.pack(fill='x')
        _flat_btn(row2, 'Remover objeto',
                  command=lambda: self._call(
                      '/conveyor/retreat', 'Removendo objeto…'),
                  bg=PANEL, padx=10, pady=6, font=FONT_BODY
                  ).pack(side='left', padx=2, fill='x', expand=True)
        _flat_btn(row2, 'Resetar esteira',
                  command=lambda: self._call(
                      '/conveyor/reset', 'Resetando esteira…'),
                  bg=PANEL, padx=10, pady=6, font=FONT_BODY
                  ).pack(side='left', padx=2, fill='x', expand=True)

        card_r, r_body = _card(parent, 'Ciclo completo de pick e entrega')
        card_r.grid(row=0, column=1, sticky='nsew', padx=(8, 0), pady=(0, 8))

        pad2 = tk.Frame(r_body, bg=PANEL, padx=14, pady=12)
        pad2.pack(fill='both', expand=True)

        tk.Label(pad2,
                 text='Pick: a mão desce ao lado do objeto com o polegar para '
                      'baixo, encosta de lado, fecha os cinco dedos e sobe. '
                      'Entregar: solta na caixa dele e volta à Home.',
                 font=FONT_SMALL, bg=PANEL, fg=TEXT_DIM,
                 justify='left', wraplength=380
                 ).pack(anchor='w', pady=(0, 10))

        # Fases do ciclo
        stepper = tk.Frame(pad2, bg=PANEL)
        stepper.pack(fill='x', pady=(0, 8))
        self._phase_leds: dict[str, StatusLED] = {}
        for phase, name in PHASES.items():
            cell = tk.Frame(stepper, bg=PANEL)
            cell.pack(side='left', padx=4)
            led = StatusLED(cell, bg=PANEL)
            led.set_state(TEXT_MUTED)
            led.pack()
            tk.Label(cell, text=name,
                     font=('Segoe UI', 8, 'bold'),
                     bg=PANEL, fg=TEXT_DIM).pack()
            self._phase_leds[phase] = led

        # Modo step-by-step + botões de controle
        self._step_by_step_var = tk.BooleanVar(value=False)
        ctl_row = tk.Frame(pad2, bg=PANEL)
        ctl_row.pack(fill='x', pady=(2, 8))
        tk.Checkbutton(ctl_row,
                        text='Step-by-step (pausa entre fases)',
                        variable=self._step_by_step_var,
                        command=lambda: self._call(
                            '/cell/step_by_step', request=SetBool.Request(
                                data=self._step_by_step_var.get())),
                        font=FONT_SMALL, bg=PANEL, fg=TEXT_DIM,
                        activebackground=PANEL,
                        selectcolor=PANEL).pack(side='left')
        self._btn_next_phase = tk.Button(
            ctl_row, text='▶ Próxima fase', state='disabled',
            bg=PRIMARY, fg='white',
            activebackground=PRIMARY_HV, activeforeground='white',
            relief='flat', bd=0, padx=10, pady=4,
            font=FONT_SMALL, cursor='hand2',
            command=lambda: self._call('/cell/next_phase'))
        self._btn_next_phase.pack(side='right', padx=4)
        tk.Button(
            ctl_row, text='■ Abortar',
            bg=DANGER, fg='white',
            activebackground=DANGER_HV, activeforeground='white',
            relief='flat', bd=0, padx=10, pady=4,
            font=FONT_SMALL, cursor='hand2',
            command=self._estop
        ).pack(side='right', padx=4)

        # Altura da mão na pega: parâmetro extra_descent_mm do executor
        param_row = tk.Frame(pad2, bg=PANEL)
        param_row.pack(fill='x', pady=(0, 8))
        tk.Label(param_row, text='Descida extra (mm):',
                 font=FONT_SMALL, bg=PANEL, fg=TEXT_DIM
                 ).pack(side='left', padx=(0, 6))
        self._descent_extra_var = tk.IntVar(value=0)
        self._descent_sent = 0
        spin = tk.Spinbox(param_row, from_=-30, to=6, increment=2,
                          textvariable=self._descent_extra_var,
                          command=self._send_descent,
                          font=FONT_MONO_S, width=5,
                          bg='white', fg=VALUE_FG,
                          relief='flat', bd=0,
                          highlightthickness=1,
                          highlightbackground=BORDER,
                          highlightcolor=PRIMARY,
                          justify='center')
        spin.pack(side='left', padx=2, ipady=2)
        for event in ('<Return>', '<FocusOut>'):
            spin.bind(event, lambda _e: self._send_descent())
        tk.Label(param_row,
                 text='(+ mão mais perto da esteira; - mais alta. Padrão: 8 mm)',
                 font=FONT_SMALL, bg=PANEL, fg=TEXT_MUTED
                 ).pack(side='left', padx=(8, 0))

        # Hover (encosta sem fechar) e fechar depois
        hover_row = tk.Frame(pad2, bg=PANEL)
        hover_row.pack(fill='x', pady=(0, 8))
        tk.Label(hover_row, text='Hover (pré-pick):', font=FONT_SMALL,
                 bg=PANEL, fg=TEXT_DIM).pack(side='left', padx=(0, 6))
        for obj in ('frasco', 'tubo', 'ampola'):
            clr = {'frasco': COLOR_FRASCO, 'tubo': COLOR_TUBO,
                   'ampola': COLOR_AMPOLA}[obj]
            tk.Button(
                hover_row, text=obj.capitalize(),
                bg=clr, fg='white',
                activebackground=_shade(clr, -0.15),
                activeforeground='white',
                relief='flat', bd=0, padx=8, pady=4,
                font=FONT_SMALL, cursor='hand2',
                command=lambda o=obj: self._call(f'/cell/hover_{o}')
            ).pack(side='left', padx=2)
        tk.Button(
            hover_row, text='Close (após Hover)',
            bg=ACCENT_HND, fg='white',
            activebackground=_shade(ACCENT_HND, -0.15),
            activeforeground='white',
            relief='flat', bd=0, padx=8, pady=4,
            font=FONT_SMALL, cursor='hand2',
            command=lambda: self._call('/cell/close_hand')
        ).pack(side='right', padx=2)

        for obj in ('frasco', 'tubo', 'ampola'):
            clr = {'frasco': COLOR_FRASCO, 'tubo': COLOR_TUBO,
                   'ampola': COLOR_AMPOLA}[obj]
            b = tk.Button(
                pad2, text=f'Pick: {obj.capitalize()}',
                bg=clr, fg='white',
                activebackground=_shade(clr, -0.15),
                activeforeground='white',
                relief='flat', bd=0, padx=12, pady=8,
                font=FONT_BODY, cursor='hand2',
                command=lambda o=obj: self._call(f'/cell/pick_{o}'))
            b.pack(fill='x', pady=3)

        tk.Frame(pad2, bg=BORDER, height=1).pack(fill='x', pady=10)

        tk.Label(pad2, text='ENTREGA', font=FONT_SMALL,
                 bg=PANEL, fg=TEXT_MUTED).pack(anchor='w', pady=(0, 4))
        self._btn_entrega = tk.Button(
            pad2, text='Entregar na caixa correspondente',
            bg=PRIMARY, fg='white',
            activebackground=PRIMARY_HV, activeforeground='white',
            relief='flat', bd=0, padx=12, pady=8,
            font=FONT_BODY, cursor='hand2',
            command=lambda: self._call('/cell/deliver'))
        self._btn_entrega.pack(fill='x', pady=3)
        self._entrega_hint = tk.Label(
            pad2, text='Nada na mão.',
            font=FONT_SMALL, bg=PANEL, fg=TEXT_MUTED,
            anchor='w', justify='left')
        self._entrega_hint.pack(fill='x', pady=(4, 0))

        # Cartão 3: monitor
        card_m, m_body = _card(parent, 'Monitor da célula')
        card_m.grid(row=1, column=0, columnspan=2, sticky='nsew')

        pad3 = tk.Frame(m_body, bg=PANEL, padx=14, pady=12)
        pad3.pack(fill='both', expand=True)

        def _kv(parent, k):
            row = tk.Frame(parent, bg=PANEL)
            row.pack(fill='x', pady=2)
            tk.Label(row, text=k, font=FONT_LBL, bg=PANEL,
                     fg=TEXT_DIM, width=18, anchor='w').pack(side='left')
            v = tk.Label(row, text='—', font=FONT_MONO, bg=PANEL,
                         fg=VALUE_FG, anchor='w')
            v.pack(side='left', fill='x', expand=True)
            return v

        self._mon_belt = _kv(pad3, 'Esteira (atual)')
        self._mon_det  = _kv(pad3, 'Detecção câmera')
        self._mon_eci  = _kv(pad3, 'ECI grip ativo')

    # ──────────────────────────────────────────────────────── STATUS BAR
    def _build_statusbar(self):
        sb = tk.Frame(self.root, bg=PANEL, height=28)
        sb.pack(fill='x', side='bottom')
        tk.Frame(sb, bg=BORDER, height=1).pack(fill='x', side='top')
        self.status_var = tk.StringVar(value='Pronto.')
        self.status_lbl = tk.Label(sb, textvariable=self.status_var,
                                    font=FONT_LBL, bg=PANEL,
                                    fg=TEXT, anchor='w', padx=14, pady=4)
        self.status_lbl.pack(fill='x')

    # ──────────────────────────────────────────────────────── HANDLERS
    @staticmethod
    def _fmt_arm(deg: float) -> str:
        return f'{round(deg):+4d}°'

    @staticmethod
    def _fmt_hand(v: int) -> str:
        return f'{int(v):3d}'

    @staticmethod
    def _place(sl: tk.Scale, val) -> None:
        """Move o slider sem comandar nada. O Tk chama o `command` depois, até
        quando a aba reaparece: é pelo valor que o callback o reconhece."""
        sl.set(val)
        sl.placed = sl.get()

    @staticmethod
    def _by_operator(sl: tk.Scale, val) -> bool:
        if float(val) == sl.placed:
            return False
        sl.placed = None
        return True

    @staticmethod
    def _entry_focus(event) -> None:
        event.widget.before = event.widget.get()

    @staticmethod
    def _typed(entry: tk.Entry, lo: int, hi: int) -> int | None:
        """O número que o operador digitou no campo; None se não mexeu nele."""
        raw = entry.get()
        if raw == entry.before:
            return None
        entry.before = raw
        try:
            return max(lo, min(hi, round(float(raw.replace('°', '')))))
        except ValueError:
            return None

    def _show(self, entry: tk.Entry, var: tk.StringVar, text: str) -> None:
        if self.root.focus_get() is not entry:      # o operador está digitando
            var.set(text)

    def _show_arm(self, deg: dict) -> None:
        for j, v in deg.items():
            self._place(self.arm_sliders[j], v)
            self._show(self.arm_entries[j], self.arm_value_vars[j],
                       self._fmt_arm(v))

    def _show_hand(self, vals: dict) -> None:
        for j, v in vals.items():
            self._place(self.hand_sliders[j], v)
            self._show(self.hand_entries[j], self.hand_value_vars[j],
                       self._fmt_hand(v))

    def _show_hand_command(self, vals: dict) -> None:
        """Mostra a mão indo para `vals`. O dedo que o objeto parar no caminho
        fica com o valor comandado, que é o que o mantém apertando."""
        self._hand_free_at = time.monotonic() + 1.8
        self._show_hand(vals)

    def _arm_slider_changed(self, val, j):
        if self._by_operator(self.arm_sliders[j], val):
            self.arm_value_vars[j].set(self._fmt_arm(float(val)))
            self._move_arm({j: float(val)})

    def _arm_entry_commit(self, j):
        val = self._typed(self.arm_entries[j], *ARM_LIMITS_DEG[j])
        if val is None:
            self._arm_entry_restore(j)
        else:
            self._move_arm({j: float(val)})

    def _arm_entry_restore(self, j):
        text = self._fmt_arm(self.arm_sliders[j].get())
        self.arm_value_vars[j].set(text)
        self.arm_entries[j].before = text

    def _hand_slider_changed(self, val, j):
        if self._by_operator(self.hand_sliders[j], val):
            self.hand_value_vars[j].set(self._fmt_hand(float(val)))
            self._move_hand({j: int(float(val))})

    def _hand_entry_commit(self, j):
        val = self._typed(self.hand_entries[j], 0, 200)
        if val is None:
            self._hand_entry_restore(j)
        else:
            self._move_hand({j: val})

    def _hand_entry_restore(self, j):
        text = self._fmt_hand(self.hand_sliders[j].get())
        self.hand_value_vars[j].set(text)
        self.hand_entries[j].before = text

    def _sync(self) -> None:
        """Fora de um comando desta tela os sliders seguem as juntas: o toque em
        um deles não pode mandar as outras para uma posição velha. O dedo que
        parou num objeto não se mexe, e o comando dele continua valendo."""
        if not rclpy.ok():
            self.root.quit()
            return
        while not self._status_q.empty():
            msg, color = self._status_q.get()
            self._set_status(msg, _CLR=color)
        while not self._cell_q.empty():
            self._show_cell(self._cell_q.get())
        if self._eci_enabled and not self._eci_cfg_asked \
                and self._cli_eci_cfg.service_is_ready():
            self._eci_cfg_asked = True
            self._cli_eci_cfg.call_async(self._eci_srv.SetRealtimeCfg.Request(
                digit_posn=True, digit_status=True, digit_touch=True,
                current_grip=True, motor_current=True, environmental=True,
                orientation=True))

        now, arm = time.monotonic(), self._arm_pos
        if arm and now > self._arm_free_at and (self._arm_target is None or any(
                abs(self._arm_target[j] - v) > 1.0 for j, v in arm.items())):
            self._arm_target = dict(arm)
            self._show_arm(arm)
        hand = self._hand_sim if not self._eci_enabled else {
            j: _eci_to_slider(j, p) for j, p in self._eci_posn.items()}
        if now <= self._hand_free_at:
            self._hand_base = dict(hand)
        else:
            moved = {j: v for j, v in hand.items()
                     if abs(self._hand_base.get(j, -99) - v) > 1}
            self._hand_base.update(moved)
            self._show_hand(moved)
        self.root.after(100, self._sync)

    def _cell_busy(self) -> bool:
        """O executor está no meio de um movimento ou de um passo a passo?"""
        return bool(self._cell.get('busy')
                    and time.monotonic() - self._t_cell < 2.0)

    def _move_arm(self, joints: dict) -> None:
        """Leva as juntas de `joints` (graus); as outras ficam onde estão."""
        if self._arm_target is None:
            self._set_status('Sem /joint_states: o simulador está no ar?',
                             _CLR=DANGER)
            return
        target, by = {**self._arm_target, **joints}, ''
        if self._cell_busy():
            self._set_status('Ciclo em curso: aborte antes de mover o braço.',
                             _CLR=WARN)
            target = None
        elif self._collision_enabled:
            target, by = self._clear_until(target)
            if by:
                self._set_status(
                    f'Braço parado antes da colisão ({by}). Desligue o COL no '
                    'cabeçalho se quiser forçar.', _CLR=WARN)
        if target is not None:
            self._arm_target = target
            self._send_arm(target, float(self.time_sl.get()))
        self._show_arm(self._arm_target)

    def _clear_until(self, target: dict) -> tuple[dict, str]:
        """(alvo, '') se o caminho reto até ele está livre; senão, o último ponto
        livre e o que está no caminho. Vale para braço, acoplador e mão."""
        q0 = np.radians([self._arm_pos[j] for j in ARM_JOINTS])
        dq = np.radians([target[j] for j in ARM_JOINTS]) - q0
        travel = 1.6 * np.abs(dq).sum()     # m: nenhum ponto do robô anda mais
        hand = hand_points({j: _hand_slider_to_rad(j, v)
                            for j, v in self._hand_sim.items()})
        gap, _ = clearance(q0, hand)
        # Quem já está perto de algo só não pode chegar mais perto.
        limit = min(_COL_MARGIN, gap) - 0.001
        u = 0.0
        while u < 1.0 and travel > 0.0:
            nxt = min(1.0, u + max(0.005, gap - limit) / travel)
            gap, who = clearance(q0 + nxt * dq, hand)
            if gap < limit:
                return dict(zip(ARM_JOINTS, np.degrees(q0 + u * dq))), who
            u = nxt
        return target, ''

    def _send_arm(self, deg: dict, seconds: float) -> None:
        self._arm_free_at = time.monotonic() + seconds + 1.0
        self.arm_pub.publish(JointTrajectory(
            joint_names=list(ARM_JOINTS), points=[JointTrajectoryPoint(
                positions=[math.radians(deg[j]) for j in ARM_JOINTS],
                time_from_start=Duration(
                    sec=int(seconds), nanosec=int((seconds % 1) * 1e9)))]))

    def _move_hand(self, digits: dict) -> None:
        """Leva os dedos de `digits` (0..200); os outros ficam como estão."""
        if not self._hand_base:
            self._set_status(
                'A mão ainda não informou onde estão os dedos: nada foi enviado.',
                _CLR=DANGER)
            return
        self._apply_hand({**{j: sl.get() for j, sl in self.hand_sliders.items()},
                          **digits})

    def _apply_hand(self, vals: dict, grip_id: int | None = None,
                    label: str | None = None) -> None:
        """Leva a mão a `vals`. Com `grip_id`, a real vai pela preensão de
        fábrica, que para sozinha no contato, e não recebe posição: ela
        cancelaria a preensão."""
        if self._cell_busy():
            self._set_status('Ciclo em curso: aborte antes de mover a mão.',
                             _CLR=WARN)
            self._show_hand(self._hand_base)
            return
        self._publish_hand_values(vals)
        self._show_hand_command(vals)
        if grip_id is not None:
            self._send_eci_grip(
                grip_id, f'{label} > {ECI_GRIP_NAMES[grip_id]}')
        else:
            self._schedule_eci_posn(vals)
        if label:
            self._set_status(f'Mão: {label}', _CLR=OK)

    def _send_descent(self) -> None:
        """Manda ao executor a descida extra, se mudou."""
        try:
            mm = self._descent_extra_var.get()
        except tk.TclError:                 # campo vazio
            return
        if mm == self._descent_sent:
            return
        if not self._cli_param.service_is_ready():
            self._set_status('Executor indisponível: descida não mudou.',
                             _CLR=DANGER)
            return
        self._descent_sent = mm
        self._cli_param.call_async(SetParameters.Request(parameters=[Parameter(
            name='extra_descent_mm', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(mm)))]))
        self._set_status(f'Descida extra: {mm:+d} mm.', _CLR=OK)

    def _make_pose_btn(self, parent, glyph: str, label: str,
                       accent: str, command):
        """Botão de pose com faixa colorida à esquerda, ícone grande
        e label, com hover de fundo. Renderizado como Frame + Labels
        para permitir layout multi-componente."""
        bg = PANEL
        hover = _shade(accent, 0.85)
        wrap = tk.Frame(parent, bg=accent, bd=0, cursor='hand2',
                        highlightthickness=1,
                        highlightbackground=BORDER,
                        highlightcolor=BORDER)
        inner = tk.Frame(wrap, bg=bg)
        inner.pack(side='right', fill='both', expand=True, padx=(3, 0))

        icon = tk.Label(inner, text=glyph, font=('DejaVu Sans', 14, 'bold'),
                        bg=bg, fg=accent, padx=8, pady=4)
        icon.pack(side='left')
        name = tk.Label(inner, text=label, font=FONT_BODY,
                        bg=bg, fg=TEXT, anchor='w', padx=2, pady=4)
        name.pack(side='left', fill='x', expand=True)

        def _enter(_e):
            inner.config(bg=hover)
            icon.config(bg=hover)
            name.config(bg=hover)

        def _leave(_e):
            inner.config(bg=bg)
            icon.config(bg=bg)
            name.config(bg=bg)

        for w in (wrap, inner, icon, name):
            w.bind('<Button-1>', lambda _e, cb=command: cb())
            w.bind('<Enter>', _enter)
            w.bind('<Leave>', _leave)
        return wrap

    def _publish_hand_values(self, vals: dict):
        primary_rad = {j: _hand_slider_to_rad(j, vals[j]) for j in HAND_JOINTS}
        names = list(HAND_JOINTS)
        positions = [primary_rad[j] for j in HAND_JOINTS]
        for mimic, driver, mult in MIMIC_JOINTS:
            names.append(mimic)
            positions.append(primary_rad[driver] * mult)

        msg = JointTrajectory()
        msg.joint_names = names
        pt = JointTrajectoryPoint()
        pt.positions = positions
        pt.time_from_start = Duration(sec=0, nanosec=800_000_000)
        msg.points.append(pt)
        self.hand_pub.publish(msg)

    # ──────────────────────────────────────────────────────── STATUS
    def _show_cell(self, cell: dict) -> None:
        """Novo /cell/status: LEDs das fases, barra e a mão real junto."""
        n, known = cell['hand_n'], self._cell_hand_n
        self._cell_hand_n = n
        # O que o executor já tinha mandado antes desta tela não se repete.
        if known is not None and n > known:
            vals = {j: _hand_rad_to_slider(j, cell['hand'][j]) for j in HAND_JOINTS}
            self._show_hand_command(vals)
            self._schedule_eci_posn(vals)

        self._btn_next_phase.config(
            state='normal' if cell.get('waiting') else 'disabled')
        holding = cell.get('holding')
        self._btn_entrega.config(state='normal' if holding else 'disabled')
        self._entrega_hint.config(
            text=(f'Na mão: {holding}, para a caixa '
                  f'{_BOX_COLOR[OBJ_BIN[holding]]}.' if holding
                  else 'Nada na mão.'),
            fg=TEXT if holding else TEXT_MUTED)

        state = cell['state']
        if state == self._cell_state:
            return
        first, self._cell_state = self._cell_state is None, state
        phase, _, detail = state.partition(':')
        colors = self._phase_colors
        running = colors.get(self._phase) == WARN
        if phase in PHASES:
            if phase == 'APPROACH':
                colors.update(dict.fromkeys(PHASES, TEXT_MUTED))    # nova pega
            elif running:
                colors[self._phase] = OK
            self._phase, colors[phase] = phase, WARN
            self._set_status(f'{PHASES[phase]}  {detail}', _CLR=WARN)
        elif phase in ('FALHA', 'PARADO'):
            # A falha é repetida depois da volta à Home: o vermelho fica na fase
            # em que ela aconteceu.
            if running:
                colors[self._phase] = (
                    OK if DANGER in colors.values() else DANGER)
            if not first:
                self._set_status(f'{phase.capitalize()}: {detail}', _CLR=DANGER)
        elif phase == 'IDLE' and not first:
            if running:
                colors[self._phase] = OK
            self._set_status('Pronto.', _CLR=OK)
        for name, led in self._phase_leds.items():
            led.set_state(colors[name])

    def _set_status(self, msg: str, _CLR=TEXT):
        self.status_var.set(msg)
        self.status_lbl.configure(fg=_CLR)

    def _poll_status(self):
        cs = self._conveyor_state
        if cs:
            obj = cs.get('current_obj', 'none')
            has = cs.get('has_object', False)
            if hasattr(self, '_led_belt'):
                self._led_belt.set_state(OK if has else TEXT_MUTED)
                self._lbl_belt.config(text=f'{obj}' if has else 'vazia')
            if hasattr(self, '_mon_belt'):
                self._mon_belt.config(text=obj if has else 'vazia')

        det = self._last_detection
        if hasattr(self, '_mon_det'):
            self._mon_det.config(text=det if det else 'nenhum')

        if hasattr(self, '_eci_grip_lbl'):
            grip_id = self._eci_grip_id
            grip_name = (ECI_GRIP_NAMES.get(grip_id, f'id={grip_id}')
                         if grip_id else '—')
            self._eci_grip_lbl.config(text=grip_name)
            if hasattr(self, '_mon_eci'):
                self._mon_eci.config(text=grip_name)

            sent = self._eci_last_sent or '—'
            self._eci_sent_lbl.config(text=sent)

            p = self._eci_posn
            if p:
                posn_str = (
                    f"T:{p.get('Thumb','-'):3}  I:{p.get('Index','-'):3}  "
                    f"M:{p.get('Middle','-'):3}  R:{p.get('Ring','-'):3}  "
                    f"L:{p.get('Little','-'):3}  Rot:{p.get('Rotate','-'):3}"
                )
                self._eci_posn_lbl.config(text=posn_str)

        self._refresh_hand_power_btn()
        if self._eci_enabled:
            ok = bool(self._eci_posn)
            self._led_eci.set_state(OK if ok else WARN)
            self._lbl_eci.config(
                text=self._eci_prefix if ok else 'aguardando a posição dos dedos',
                fg=HEADER_FG)

        # Atualização do bargraph de forças
        for finger in _FINGERS:
            self._update_force_bar(
                finger, max(self._touch_values.get(finger, 0),
                            self._current_values.get(finger, 0))
                if self._eci_enabled else self._sim_force.get(finger, 0))

        self.root.after(400, self._poll_status)


def _spin(node):
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def main(args=None):
    # tk.Tk() MUST be called before rclpy.init() — rclpy starts FastDDS
    # threads cujas C-extensions corrompem o alocador do Tcl se Tcl for
    # iniciado depois.
    root = tk.Tk()
    root.withdraw()

    rclpy.init(args=args)
    node = ManualControlNode(root=root)
    signal.signal(signal.SIGINT, lambda *_: root.quit())
    thread = threading.Thread(target=_spin, args=(node,), daemon=True)
    thread.start()
    try:
        root.mainloop()
    finally:
        node._stop_hand_driver()    # o driver da mão não sobrevive ao painel
        rclpy.try_shutdown()
        thread.join()               # sair com o DDS ainda girando aborta


if __name__ == '__main__':
    main()
