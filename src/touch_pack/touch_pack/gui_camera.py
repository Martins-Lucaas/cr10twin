"""gui_camera.py — teleoperação da mão e do braço pela webcam (MediaPipe).

A câmera é um modo de ENTRADA alternativo: em vez dos sliders, a curvatura dos
dedos do operador vira ângulo de junta da COVVI. Com "Move the arm" ligado na
janela do vídeo, o braço também acompanha a mão dele.

Tudo aqui vive sob três regras que não são óbvias olhando o código:

  * o braço nasce desligado e só anda dentro de uma caixa pequena em volta de
    onde estava ao ligar, com a mão inclinando no máximo 45°. Um falso positivo
    do MediaPipe com autoridade sobre as seis juntas moveria o braço inteiro
    por causa de uma sombra; os limites moram em camera_arm.py;
  * `_cam_arm` existir é o que tira o braço dos outros comandos, e pô-lo em
    None basta para soltá-lo: é o que fazem o Stop e o E-STOP, sem depender do
    Tk. O CR10 real vai por ServoJ, no _mirror_poll_loop;
  * a janela de preview e o laço de polling são objetos Tk, e desligar o modo
    tem de derrubar os dois. Um `after` sobrevivente continua consumindo quadro
    depois que o operador achou que desligou a câmera.

Recortado de `palpation_gui.py` — os métodos operam sobre `self` como antes.
"""
from __future__ import annotations

import time
import tkinter as tk

import numpy as np

from .camera_arm import (
    BOX_HALF, LOST_S, PICK, RANGES_CM, CameraArm,
)
from .constants import HAND_JOINTS
from .gui_constants import (
    CAM_HAS_ARM, HAND_LIMITS_DEG, MANIP_TRAJ_DURATION_S,
)
from .ui_helpers import (
    BG, BTN_NEUTRAL, DANGER, FONT_HEAD, FONT_LBL, OK, PANEL, TEXT, TEXT_DIM,
    WARN, _shade, segmented,
)


class CameraMixin:
    """gui_camera.py — teleoperação da mão e do braço pela webcam."""

    _cam_arm: CameraArm | None = None     # o braço na câmera (ver o cabeçalho)
    _cam_arm_after: str | None = None
    # Escolhas da janela do vídeo: ficam ao fechá-la.
    _cam_range_cm = 5
    _cam_swap = False

    # ── Teleoperação da mão por câmera ───────────────────────────────
    # A webcam + MediaPipe (hand_camera_teleop) devolve flexão 0–1 por
    # junta; aqui isso vira grau (HAND_LIMITS_DEG) e entra nos
    # `hand_sliders` — daí em diante é o MESMO caminho do slider manual.
    # Ligar a câmera já move os dedos do SIM. A checkbox "→ real" só libera o
    # hardware: a mão COVVI real (SetDigitPosn, precisa do ECI) e, com o
    # braço ligado na janela do vídeo e o robô em MIRROR, o CR10.
    def _toggle_camera_control(self) -> None:
        """Liga/desliga o controle da mão COVVI pela câmera."""
        if self._cam_teleop is not None:
            self._stop_camera_control('Camera hand control disabled.')
            return
        if not getattr(self, 'hand_sliders', None):
            self._set_status(
                'Camera control needs the hand end-effector.', WARN)
            return
        try:
            from touch_pack.hand_camera_teleop import (
                HandCameraTeleop, CameraUnavailable)
        except ImportError as exc:
            self._set_status(
                f'Camera control unavailable — pip install mediapipe ({exc}).',
                DANGER)
            return
        cam_idx = self._camera_index
        try:
            self._cam_teleop = HandCameraTeleop(
                on_curl=self._on_camera_curl, camera_index=cam_idx,
                logger=self.get_logger())
            self._cam_teleop.start()
        except (CameraUnavailable, ImportError) as exc:
            self._cam_teleop = None
            self._cam_btn.set_state('📷', 'CAM OFF', BTN_NEUTRAL, TEXT)
            self._set_status(
                f'Camera not available (index {cam_idx}): {exc}', DANGER)
            return
        self._cam_btn.set_state('📷', 'CAM ON', OK, 'white')
        tail = '' if self._eci_enabled else '  (sim only — ECI is OFF)'
        self._set_status(f'Camera hand control active.{tail}', OK)
        self._cam_teleop_after = self.root.after(500, self._poll_camera_teleop)
        self._open_camera_preview()
    def _poll_camera_teleop(self) -> None:
        """Vigia o loop da câmera; se ele morreu sozinho, encerra limpo."""
        self._cam_teleop_after = None
        cam = self._cam_teleop
        if cam is None:
            return
        if cam.error:
            self._stop_camera_control(
                f'Camera hand control stopped: {cam.error}', color=DANGER)
            return
        self._cam_teleop_after = self.root.after(500, self._poll_camera_teleop)
    def _on_camera_curl(self, curl: dict) -> None:
        """Callback vindo da thread da câmera → volta ao thread Tk."""
        self.root.after(0, self._apply_camera_curl, curl)
    def _apply_camera_curl(self, curl: dict) -> None:
        if self._cam_teleop is None or not getattr(self, 'hand_sliders', None):
            return
        with self._suppress():
            for j in HAND_JOINTS:
                c = curl.get(j)
                if c is None:
                    continue
                lo, hi = HAND_LIMITS_DEG[j]
                deg = lo + max(0.0, min(1.0, float(c))) * (hi - lo)
                self.hand_sliders[j].set(round(deg, 1))
        # Horizonte curto, e não o do slider Speed: a 10 % ele é de 3 s, e a
        # mão simulada ficava segundos atrás dos dedos.
        self._publish_hand_from_sliders(
            allow_real=bool(self._cam_mirror_var and self._cam_mirror_var.get()),
            duration_s=MANIP_TRAJ_DURATION_S)

    # ── Braço pela câmera ────────────────────────────────────────────
    def _cam_arm_driver(self):
        """O CR10 que a câmera moveria agora, ou None: só o simulador."""
        return self._commanded_driver() if self._cam_mirror_var.get() else None

    def _cam_arm_problem(self) -> str:
        """Por que a câmera não pode mover o braço agora, ou ''."""
        for motivo in (self._movement_block_reason(),
                       self._manip_gate_reason()):
            if motivo not in ('', CAM_HAS_ARM):
                return motivo
        if self._imu_tracking:
            return 'IMU tracking is on'
        if self._manip_active:
            return 'the 3D view is moving it'
        return ''

    def _toggle_cam_arm(self) -> None:
        if self._cam_arm is None:
            self._cam_arm_on()
        else:
            self._cam_arm_off('The camera now moves only the fingers.')

    def _cam_arm_on(self) -> None:
        """Centra a caixa onde o braço está e espera a palma no círculo.

        Também ao trocar de faixa, de lado ou de braço no meio: quem vai
        seguir de outro jeito pega o círculo de novo."""
        drv, motivo, arm = self._cam_arm_driver(), self._cam_arm_problem(), None
        if not motivo:
            q = self._latest_joint_rad
            if drv is not None:
                q = self._arm_pose_deg()
                q = None if q is None else np.radians(q)
            if q is None:
                motivo = 'no reading of where the arm is'
            else:
                arm = CameraArm(q, self._manip_T_end(),
                                self._cam_range_cm / 100.0, self._cam_swap, drv)
                motivo = arm.problem()
        if motivo:
            self._cam_arm_off('')
            self._cam_arm_say(f'The camera cannot move the arm: {motivo}.',
                              WARN)
            return
        self._cam_arm, self._cam_arm_t = arm, time.monotonic()
        if drv is not None:
            # O CR10 vai seguir o simulador: os dois partem da mesma pose.
            self._publish_arm_q(arm.q, 1.0)
        if self._cam_arm_after is None:
            self._cam_arm_after = self.root.after(0, self._cam_arm_tick)

    def _cam_arm_off(self, msg: str, color: str = TEXT_DIM) -> None:
        """Solta o braço onde ele está."""
        if self._cam_arm is None:
            return
        self._mirror_mute_until = time.monotonic() + 0.2   # eco do último ponto
        self._cam_arm = None
        if self._cam_arm_after is not None:
            self.root.after_cancel(self._cam_arm_after)
            self._cam_arm_after = None
        self._arm_stopped()
        self._cam_arm_paint()
        if msg:
            self._cam_arm_say(msg, color)

    def _cam_arm_say(self, msg: str, color: str) -> None:
        self._set_status(msg, color)
        if self._cam_win is not None:
            self._cam_arm_lbl.config(text=msg, fg=color)

    def _cam_arm_tick(self) -> None:
        """30 Hz enquanto o braço está na câmera."""
        self._cam_arm_after = None
        arm = self._cam_arm
        if arm is None:                          # Stop ou E-STOP o soltaram
            if self._cam_win is not None:
                self._cam_arm_lbl.config(
                    text='Stopped: the camera moves only the fingers.', fg=WARN)
        else:
            motivo = self._cam_arm_problem()
            if motivo:
                self._cam_arm_off(f'The camera let go of the arm: {motivo}.',
                                  WARN)
            elif self._cam_arm_driver() is not arm.driver:
                self._cam_arm_on()
            else:
                self._cam_arm_step(arm)
        self._cam_arm_paint()
        if self._cam_arm is not None and self._cam_arm_after is None:
            self._cam_arm_after = self.root.after(33, self._cam_arm_tick)

    def _cam_arm_step(self, arm: CameraArm) -> None:
        agora = time.monotonic()
        dt, self._cam_arm_t = min(0.1, agora - self._cam_arm_t), agora
        if arm.driver is not None and not arm.real:
            # Só com o simulador na pose do CR10 o ServoJ sai sem degrau.
            real, sim = self._arm_pose_deg(), self._latest_joint_rad
            arm.real = (real is not None and sim is not None and float(np.max(
                np.abs(np.radians(real) - sim[:6]))) <= self._PREHOME_TOL_RAD)
            return
        palm = self._cam_teleop.palm
        mao = None
        if palm is not None and agora - palm[-1] < LOST_S:
            mao = (palm[0] / BOX_HALF, palm[1] / BOX_HALF, *palm[2:-1])
        antes = arm.q
        arm.update(mao, dt)
        if np.max(np.abs(arm.q - antes)) > 1e-6:
            self._publish_arm_q(arm.q, MANIP_TRAJ_DURATION_S)

    def _cam_arm_paint(self) -> None:
        """O botão, o aviso e o desenho no vídeo dizem o que o braço faz."""
        arm = self._cam_arm
        if self._cam_win is None:
            return
        cor, letra = BTN_NEUTRAL, TEXT
        if arm is None:
            self._cam_teleop.box = None
        else:
            real = arm.driver is not None
            cor, letra = (DANGER if real else OK), 'white'
            self._cam_teleop.box = {
                'half': BOX_HALF, 'pick': PICK, 'x': arm.x[0], 'y': arm.x[1],
                'angles': arm.x[2:], 'hold': arm.hold,
                'following': arm.following}
            if real and not arm.real:
                texto = 'Lining up the simulation with the real arm…'
            elif arm.following:
                texto = ('The arm cannot go further that way.' if arm.stuck
                         else 'Following your hand.')
            else:
                texto = 'Put your palm on the circle and hold it there.'
            texto += ('  Moves the REAL ARM.' if real
                      else '  Moves the simulation only.')
            self._cam_arm_lbl.config(
                text=texto, fg=OK if arm.following else WARN)
        self._cam_arm_btn.config(
            text=f'Move the arm: {"OFF" if arm is None else "ON"}', bg=cor,
            fg=letra, activebackground=_shade(cor, -0.08),
            activeforeground=letra)

    def _build_cam_arm_panel(self, win: tk.Toplevel) -> None:
        """Abaixo do vídeo: liga o braço, escolhe a faixa e para tudo."""
        card = tk.Frame(win, bg=PANEL, padx=10, pady=8)
        card.pack(fill='x', padx=6, pady=(0, 6))
        linha = tk.Frame(card, bg=PANEL)
        linha.pack(fill='x')
        self._cam_arm_btn = tk.Button(
            linha, command=self._toggle_cam_arm, font=FONT_HEAD, width=17,
            relief='flat', bd=0, pady=6, cursor='hand2')
        self._cam_arm_btn.pack(side='left', padx=(0, 14))
        faixa = tk.IntVar(value=self._cam_range_cm)
        lado = tk.BooleanVar(value=self._cam_swap)
        segmented(linha, faixa, [
            (cm, f'±{cm} cm' if cm else 'Turn only') for cm in RANGES_CM]
            ).pack(side='left')

        def mudou(*_a) -> None:
            self._cam_range_cm, self._cam_swap = faixa.get(), lado.get()
            if self._cam_arm is not None:
                self._cam_arm_on()

        faixa.trace_add('write', mudou)
        lado.trace_add('write', mudou)
        self._cam_arm_vars = (faixa, lado)
        baixo = tk.Frame(card, bg=PANEL)
        baixo.pack(fill='x', pady=(6, 0))
        for texto, var in (('→ real', self._cam_mirror_var),
                           ('I face the arm (swap sides)', lado)):
            tk.Checkbutton(
                baixo, text=texto, variable=var, bg=PANEL, fg=TEXT,
                activebackground=PANEL, font=FONT_LBL, relief='flat', bd=0,
                highlightthickness=0, cursor='hand2'
                ).pack(side='left', padx=(0, 14))
        tk.Button(
            baixo, text='■  Stop', command=self._on_stop_palpation, bg=DANGER,
            fg='white', activebackground=_shade(DANGER, -0.08),
            activeforeground='white', font=FONT_HEAD, relief='flat', bd=0,
            padx=16, pady=5, cursor='hand2').pack(side='right')
        self._cam_arm_lbl = tk.Label(
            card, text='The camera moves only the fingers.', bg=PANEL,
            fg=TEXT_DIM, font=FONT_LBL, anchor='w', justify='left',
            wraplength=620)
        self._cam_arm_lbl.pack(fill='x', pady=(6, 0))
        self._cam_arm_paint()

    def _open_camera_preview(self) -> None:
        """Janela Tk com o vídeo anotado da câmera. Quem desenha é a GUI
        (main thread) — `cv2.imshow` fora da main thread não funciona no Linux."""
        if self._cam_win is not None:
            return
        try:
            from PIL import Image, ImageTk  # noqa: F401
        except ImportError:
            self._set_status(
                'Camera active (no video preview — pip install pillow).', WARN)
            return
        win = tk.Toplevel(self.root)
        win.title('Camera Hand Control')
        win.configure(bg=BG)
        win.resizable(False, False)
        lbl = tk.Label(win, bg='black', bd=0)
        lbl.pack(padx=6, pady=6)
        win.protocol(
            'WM_DELETE_WINDOW',
            lambda: self._stop_camera_control('Camera hand control disabled.'))
        # O Esc da janela principal não ouve o teclado desta.
        win.bind('<Escape>', lambda _e: self._on_stop_palpation())
        self._cam_win = win
        self._cam_win_lbl = lbl
        self._build_cam_arm_panel(win)
        self._cam_preview_imgtk = None
        self._cam_preview_after = self.root.after(60, self._pump_camera_preview)
    def _pump_camera_preview(self) -> None:
        """Puxa o último quadro do teleop e mostra na janela (loop Tk `after`)."""
        self._cam_preview_after = None
        cam = self._cam_teleop
        if cam is None or self._cam_win is None:
            return
        frame = cam.get_latest_frame()
        if frame is not None:
            from PIL import Image, ImageTk
            imgtk = ImageTk.PhotoImage(Image.fromarray(frame))
            self._cam_win_lbl.configure(image=imgtk)
            self._cam_preview_imgtk = imgtk        # segura a referência
        self._cam_preview_after = self.root.after(33, self._pump_camera_preview)
    def _stop_camera_control(self, msg: str, *, color: str = TEXT_DIM) -> None:
        """Encerra o teleop por câmera: solta o braço, cancela o poll, para a
        thread, libera a câmera e destrói a janela de vídeo. Idempotente."""
        self._cam_arm_off('')
        if self._cam_teleop_after is not None:
            try:
                self.root.after_cancel(self._cam_teleop_after)
            except Exception:
                pass
            self._cam_teleop_after = None
        if self._cam_preview_after is not None:
            try:
                self.root.after_cancel(self._cam_preview_after)
            except Exception:
                pass
            self._cam_preview_after = None
        if self._cam_win is not None:
            try:
                self._cam_win.destroy()
            except Exception:
                pass
            self._cam_win = None
            self._cam_preview_imgtk = None
        cam = self._cam_teleop
        self._cam_teleop = None
        if cam is not None:
            try:
                cam.stop()
            except Exception:
                pass
        if getattr(self, '_cam_btn', None) is not None:
            self._cam_btn.set_state('📷', 'CAM OFF', BTN_NEUTRAL, TEXT)
        self._set_status(msg, color)
