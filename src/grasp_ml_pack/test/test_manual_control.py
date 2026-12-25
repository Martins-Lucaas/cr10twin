"""O painel manual de verdade, numa tela virtual, com um executor e uma mão real
falsos: o que cada gesto do operador manda ao braço, à mão e ao executor."""

import gc
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import pytest

pytest.importorskip('rclpy')
tk = pytest.importorskip('tkinter')

import rclpy                                            # noqa: E402
from control_msgs.msg import JointTrajectoryControllerState     # noqa: E402
from rclpy.executors import SingleThreadedExecutor     # noqa: E402
from rclpy.node import Node                             # noqa: E402
from sensor_msgs.msg import JointState                  # noqa: E402
from std_msgs.msg import String                         # noqa: E402
from std_srvs.srv import SetBool, Trigger               # noqa: E402

try:
    tk.Tk().destroy()
except tk.TclError:
    pytest.skip('sem tela', allow_module_level=True)

from grasp_ml_pack import grasp_strategy as strategy    # noqa: E402
from grasp_ml_pack import manual_control_node as mc     # noqa: E402
from grasp_ml_pack.collision import clearance           # noqa: E402
from grasp_ml_pack.hand_colliders import hand_points    # noqa: E402
from grasp_ml_pack.kinematics import HAND_LOWER         # noqa: E402

ABERTA = strategy.GRIPS['frasco'].open_hand
FECHADA = strategy.GRIPS['frasco'].close[-1]
DEDOS = mc.HAND_JOINTS
BRACO = [10.0, -30.0, 60.0, -40.0, -85.0, 5.0]
MAO = dict(zip(DEDOS, (20, 40, 40, 30, 30, 50)))


class Gravador:
    """No lugar de um publisher: guarda as 6 primeiras posições e a duração."""

    def __init__(self):
        self.msgs = []

    def publish(self, m):
        p = m.points[0]
        t = p.time_from_start
        self.msgs.append((list(p.positions)[:6], t.sec + t.nanosec / 1e9))


class Celula(Node):
    """O que o painel vê da célula: juntas, estado do executor e os serviços."""

    def __init__(self):
        super().__init__('grasp_executor')
        self.declare_parameter('extra_descent_mm', 0.0)
        self.pedidos = []
        nomes = ['/conveyor/retreat', '/conveyor/reset', '/cell/approach',
                 '/cell/hover', '/cell/pick', '/cell/close_hand', '/cell/deliver',
                 '/cell/go_home', '/cell/next_phase', '/cell/stop',
                 *(f'/conveyor/spawn_{o}' for o in ('frasco', 'tubo', 'ampola'))]
        for n in nomes:
            self.create_service(Trigger, n, lambda q, r, n=n: self._ok(r, n))
        self.create_service(SetBool, '/cell/step_by_step', lambda q, r:
                            self._ok(r, f'passo a passo {q.data}'))
        self._js = self.create_publisher(JointState, '/joint_states', 10)
        self._st = self.create_publisher(String, '/cell/status', 10)
        self.braco, self.mao = None, None
        self.estado = dict(state='IDLE', busy=False, waiting=False, holding=None,
                           seen=None, hand=None, hand_n=0)
        self.create_timer(0.03, self._publica)

    def _ok(self, r, n):
        self.pedidos.append(n)
        r.success, r.message = True, 'ok'
        return r

    def diz(self, **k):
        self.estado = {**self.estado, **k}
        self._st.publish(String(data=json.dumps(self.estado)))

    def _publica(self):
        if self.braco is not None:
            m = JointState(name=[*mc.ARM_JOINTS, *DEDOS])
            m.position = [math.radians(v) for v in self.braco] + [
                mc._hand_slider_to_rad(j, self.mao[j]) for j in DEDOS]
            self._js.publish(m)


class Tela:
    def __init__(self):
        root = tk.Tk()
        root.withdraw()
        root.geometry('1280x900+0+0')
        self.gui = mc.ManualControlNode(root=root)
        self.gui.arm_pub, self.gui.hand_pub = Gravador(), Gravador()
        self.root, self.nos = root, [self.gui]
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.gui)
        self.gira = threading.Thread(target=self.ex.spin, daemon=True)
        self.gira.start()
        self.abas = next(w for w in self._todos(root) if isinstance(w, mc.ttk.Notebook))
        self.celula = self.junta(Celula())

    def junta(self, no):
        self.nos.append(no)
        self.ex.add_node(no)
        return no

    def fecha(self):
        self.ex.shutdown()
        self.gira.join()
        self.root.destroy()
        for n in self.nos:
            n.destroy_node()
        # A janela morre aqui: coletada no teste seguinte por uma thread do
        # ROS, o Tcl aborta o processo.
        self.__dict__.clear()
        gc.collect()

    def _todos(self, w):
        yield w
        for c in w.winfo_children():
            yield from self._todos(c)

    def roda(self, s):
        fim = time.monotonic() + s
        while time.monotonic() < fim:
            self.root.update()
            time.sleep(0.005)

    def espera(self, cond, s=6.0):
        fim = time.monotonic() + s
        while not cond() and time.monotonic() < fim:
            self.roda(0.03)
        assert cond()

    def foca(self, w):
        """Insiste até o teclado chegar: outra janela pode estar com ele."""
        self.espera(lambda: self.root.focus_get() is w or w.focus_force())

    def aperta(self, texto, aba):
        self.abas.select(aba)
        self.roda(0.05)
        b = next(w for w in self._todos(self.root) if isinstance(w, tk.Button)
                 and w.winfo_ismapped() and w['text'].strip().endswith(texto))
        b.invoke()

    def liga(self, braco=BRACO, mao=MAO):
        """Põe o simulador no ar e espera os sliders irem até ele."""
        self.celula.braco, self.celula.mao = list(braco), dict(mao)
        g = self.gui
        self.espera(lambda: g._arm_target is not None and len(g._hand_base) == 6)
        self.roda(0.2)

    @property
    def barra(self):
        return self.gui.status_var.get()

    @property
    def braco(self):
        return [([math.degrees(v) for v in q], t) for q, t in self.gui.arm_pub.msgs]

    @property
    def mao(self):
        return [q for q, _ in self.gui.hand_pub.msgs]


@pytest.fixture
def tela():
    rclpy.init()
    t = Tela()
    yield t
    t.fecha()
    rclpy.try_shutdown()


def rad(vals):
    return [mc._hand_slider_to_rad(j, vals[j]) for j in DEDOS]


# ── comandos manuais ─────────────────────────────────────────────────────

def test_abrir_a_tela_nao_move_nada(tela):
    tela.liga()
    for aba in (1, 2, 0, 1):
        tela.abas.select(aba)
        tela.roda(0.3)
    assert tela.braco == [] and tela.mao == []


def test_sem_simulador_nada_e_enviado(tela):
    tela.roda(0.3)
    tela.gui.arm_sliders['joint1'].set(20)
    tela.roda(0.2)
    tela.aperta('Vertical', 0)
    tela.abas.select(1)
    tela.roda(0.1)
    tela.gui.hand_sliders['Index'].set(50)
    tela.roda(0.2)
    assert tela.braco == [] and tela.mao == []


def test_o_slider_tocado_nao_arrasta_os_outros(tela):
    tela.liga()
    assert [tela.gui.arm_sliders[j].get() for j in mc.ARM_JOINTS] == BRACO
    tela.gui.arm_sliders['joint1'].set(12)
    tela.roda(0.2)
    (q, _), = tela.braco
    assert q == pytest.approx([12.0] + BRACO[1:], abs=0.01)
    tela.abas.select(1)
    tela.roda(0.1)
    tela.gui.hand_sliders['Index'].set(45)
    tela.roda(0.2)
    h, = tela.mao
    assert h == pytest.approx(rad({**MAO, 'Index': 45}), abs=0.01)


def test_sair_de_um_campo_sem_digitar_nao_move(tela):
    tela.liga()
    ent = tela.gui.arm_entries['joint3']
    tela.foca(ent)
    tela.foca(tela.gui.arm_entries['joint4'])
    tela.roda(0.1)
    assert tela.braco == []
    tela.foca(ent)
    ent.delete(0, 'end')
    ent.insert(0, '70')
    ent.event_generate('<Return>')
    tela.roda(0.2)
    (q, _), = tela.braco
    assert q == pytest.approx(BRACO[:2] + [70.0] + BRACO[3:], abs=0.01)


def test_com_o_executor_ocupado_os_comandos_manuais_sao_recusados(tela):
    tela.liga()
    tela.celula.diz(state='LIFTING:tubo', busy=True, holding='tubo')
    tela.roda(0.2)
    tela.gui.arm_sliders['joint2'].set(-10)
    tela.roda(0.1)
    tela.aperta('Fechar tudo', 1)
    tela.roda(0.1)
    assert tela.braco == [] and tela.mao == []
    assert 'aborte' in tela.barra
    assert tela.gui.arm_sliders['joint2'].get() == BRACO[1]     # e o slider volta


def test_a_mao_que_o_executor_fechou_continua_apertando(tela):
    tela.liga()
    tela.abas.select(1)
    tela.celula.diz(hand=ABERTA, hand_n=1)
    tela.roda(0.1)
    tela.celula.diz(hand=FECHADA, hand_n=2)
    # Os dedos param no objeto, a meio caminho.
    tela.celula.mao = dict(zip(DEDOS, (90, 100, 110, 100, 95, 200)))
    tela.roda(2.2)
    tela.gui.hand_sliders['Thumb'].set(150)
    tela.roda(0.2)
    assert tela.mao[-1] == pytest.approx(rad(dict(zip(DEDOS, (150, *[200] * 4, 180)))))


# ── parada ───────────────────────────────────────────────────────────────

@pytest.mark.parametrize('botao, aba', [('E-STOP', 0), ('■ Abortar', 2)])
def test_parar_e_ficar_onde_esta(tela, botao, aba):
    tela.liga()
    tela.celula.diz(state='TRANSIT:tubo→box2', busy=True, holding='tubo')
    tela.roda(0.1)
    tela.aperta(botao, aba)
    tela.espera(lambda: '/cell/stop' in tela.celula.pedidos)
    tela.roda(1.0)
    (q, t), = tela.braco                # só segura a posição medida: nada de HOME
    assert q == pytest.approx(BRACO, abs=0.01) and t < 0.5
    assert tela.mao == []               # abrir a mão soltaria o objeto
    assert '/cell/go_home' not in tela.celula.pedidos


# ── executor ─────────────────────────────────────────────────────────────

def test_os_botoes_pedem_ao_executor(tela):
    tela.liga()
    tela.celula.diz(holding='frasco', waiting=True)
    tela.roda(0.2)
    for texto, aba, servico in (
            ('Home', 0, '/cell/go_home'), ('Acima do objeto', 0, '/cell/approach'),
            ('Pegar', 2, '/cell/pick'), ('Hover (desce sem fechar)', 2, '/cell/hover'),
            ('Close (após Hover)', 2, '/cell/close_hand'),
            ('Entregar na caixa correspondente', 2, '/cell/deliver'),
            ('Próxima fase', 2, '/cell/next_phase'),
            ('Remover objeto', 2, '/conveyor/retreat')):
        tela.aperta(texto, aba)
        tela.espera(lambda: servico in tela.celula.pedidos)
    tela.gui._descent_extra_var.set(-4)
    tela.gui._send_descent()
    tela.espera(lambda: tela.celula.get_parameter('extra_descent_mm').value == -4.0)
    assert tela.braco == [] and tela.mao == []


def test_um_so_botao_de_pegar_e_a_tela_diz_o_que_a_camera_ve(tela):
    botoes = [w['text'] for w in tela._todos(tela.root) if isinstance(w, tk.Button)]
    assert [t for t in botoes if 'peg' in t.lower() or 'pick' in t.lower()] == ['Pegar']
    rotulo = tela.gui._seen_lbl
    for obj, pega in (('frasco', 'Palm Grip'), ('tubo', 'Claw Grip'),
                      ('ampola', 'Fingertip Grip')):
        tela.celula.diz(seen=obj)
        tela.espera(lambda: obj in rotulo['text'] and pega in rotulo['text'])
    tela.celula.diz(seen=None)
    tela.espera(lambda: 'nenhum objeto' in rotulo['text'])


def test_a_fase_que_falhou_fica_vermelha(tela):
    cor = {}
    for fase, led in tela.gui._phase_leds.items():
        led.set_state = lambda c, f=fase: cor.update({f: c})
    for s in ('IDLE', 'APPROACH:tubo', 'DESCEND:tubo', 'ENGAGE:tubo', 'GRASPING:tubo',
              'LIFTING:tubo', 'FALHA:tubo: escapou', 'HOMING', 'FALHA:tubo: escapou'):
        tela.celula.diz(state=s)
    tela.roda(0.5)
    assert cor == {**dict.fromkeys(mc.PHASES, mc.OK), 'LIFTING': mc.DANGER,
                   'TRANSIT': mc.TEXT_MUTED, 'PLACING': mc.TEXT_MUTED}
    assert tela.barra == 'Falha: tubo: escapou'


def test_a_forca_simulada_vem_do_controlador(tela):
    m = JointTrajectoryControllerState(joint_names=['_index_distal_j01', 'Index'])
    m.error.positions = [0.33, 0.0]
    tela.gui._cb_hand_controller(m)
    assert tela.gui._sim_force['Index'] == 255 and tela.gui._sim_force['Ring'] == 0


# ── anticolisão ──────────────────────────────────────────────────────────

def test_col_on_para_antes_da_esteira(tela):
    acima = [math.degrees(v) for v in strategy.plan_pick('frasco', (0.75, 0, 0.851)).above]
    mao = dict.fromkeys(DEDOS, 0)
    pts = hand_points(HAND_LOWER)
    baixo = {'joint2': round(acima[1]) - 25}        # desce a mão contra a esteira
    alvo = np.radians([acima[0], baixo['joint2'], *acima[2:]])
    assert clearance(alvo, pts)[0] < 0

    tela.liga(acima, mao)
    tela.gui._toggle_collision()
    t = time.monotonic()
    tela.gui._move_arm(baixo)
    assert time.monotonic() - t < 0.5
    (q, _), = tela.braco
    livre = clearance(np.radians(q), pts)[0]
    assert 0.002 < livre < 0.03 and 'COL' in tela.barra

    tela.gui._toggle_collision()                    # desligado, vai aonde mandarem
    tela.gui._move_arm(baixo)
    assert tela.braco[-1][0][1] == pytest.approx(baixo['joint2'])


# ── mão real ─────────────────────────────────────────────────────────────

try:
    import covvi_interfaces.msg as eci_msg
    import covvi_interfaces.srv as eci_srv
except ImportError:
    eci_srv = None
pytest_eci = pytest.mark.skipif(eci_srv is None, reason='sem covvi_interfaces')
NS = '/covvi/hand'
POSICAO = dict(Thumb=60, Index=120, Middle=130, Ring=140, Little=150, Rotate=100)


class MaoFalsa(Node):
    """O que o covvi_hand_driver oferece ao painel."""

    def __init__(self):
        super().__init__('mao_falsa')
        self.recebidos, self.posicao, self.config = [], POSICAO, None
        for nome in ('SetDigitPosn', 'SetCurrentGrip', 'SetDigitPosnStop',
                     'SetDirectControlStop', 'SetRealtimeCfg'):
            self.create_service(getattr(eci_srv, nome), f'{NS}/{nome}',
                                lambda q, r, n=nome: self._recebe(n, q, r))
        self._pub = self.create_publisher(
            eci_msg.DigitPosnAllMsg, f'{NS}/DigitPosnAllMsg', 10)
        self.create_timer(0.05, self._publica)

    def _recebe(self, nome, q, r):
        if nome == 'SetRealtimeCfg':
            self.config = q
        elif nome == 'SetDigitPosn':
            self.recebidos.append((nome, {j: getattr(q, j.lower()) for j in DEDOS}))
        elif nome == 'SetCurrentGrip':
            self.recebidos.append((nome, q.grip_id.value))
        else:
            self.recebidos.append((nome, None))
        return r

    def _publica(self):
        if self.config and self.config.digit_posn:
            self._pub.publish(eci_msg.DigitPosnAllMsg(
                **{f'{j.lower()}_pos': v for j, v in self.posicao.items()}))


@pytest.fixture
def com_mao(tela):
    tela.liga()
    tela.abas.select(1)
    mao = tela.junta(MaoFalsa())
    tela.gui._toggle_eci()
    tela.espera(lambda: len(tela.gui._hand_base) == 6 and tela.gui._eci_posn)
    tela.roda(0.3)
    assert mao.recebidos == []              # ligar não manda nada
    return tela, mao


@pytest_eci
def test_a_mao_real_so_recebe_o_dedo_tocado(com_mao):
    tela, mao = com_mao
    tela.gui.hand_sliders['Index'].set(200)
    tela.espera(lambda: mao.recebidos)
    (nome, m), = mao.recebidos
    assert nome == 'SetDigitPosn' and m['Index'] == 198     # fechado, na escala dela
    for j in set(DEDOS) - {'Index'}:
        assert abs(m[j] - POSICAO[j]) <= 1, (j, m[j])


@pytest_eci
def test_a_preensao_de_fabrica_vai_sozinha(com_mao):
    tela, mao = com_mao
    tela.gui.hand_sliders['Index'].set(150)     # uma posição ainda por enviar
    tela.root.update()
    tela.aperta('Palm Grip (frasco)', 1)
    tela.roda(1.0)
    assert mao.recebidos[-1] == ('SetCurrentGrip', 8)
    assert [n for n, _ in mao.recebidos].count('SetDigitPosn') <= 1
    assert len(tela.mao) >= 1                   # e a simulada fecha junto


@pytest_eci
def test_a_mao_real_repete_o_executor(com_mao):
    tela, mao = com_mao
    tela.celula.diz(hand=FECHADA, hand_n=3)     # de antes do painel
    tela.roda(0.4)
    assert mao.recebidos == []
    tela.celula.diz(hand=ABERTA, hand_n=4)
    tela.celula.diz(hand=ABERTA, hand_n=4)
    tela.espera(lambda: mao.recebidos)
    tela.roda(0.3)
    (nome, m), = mao.recebidos
    assert nome == 'SetDigitPosn' and {j: mc._eci_to_slider(j, m[j]) for j in DEDOS} \
        == pytest.approx({j: mc._hand_rad_to_slider(j, ABERTA[j]) for j in DEDOS}, abs=2)


@pytest_eci
def test_estop_para_a_mao_real(com_mao):
    tela, mao = com_mao
    tela.celula.diz(hand_n=3)
    tela.roda(0.2)
    tela.celula.diz(hand=FECHADA, hand_n=4)
    tela.espera(lambda: tela.gui._eci_posn_after)       # fechamento por enviar
    tela.gui._estop()
    tela.roda(0.6)
    assert {n for n, _ in mao.recebidos} == {'SetDigitPosnStop', 'SetDirectControlStop'}


# ── saída ────────────────────────────────────────────────────────────────

@pytest.mark.parametrize('sinal', [signal.SIGINT, signal.SIGTERM])
def test_ctrl_c_fecha_a_janela(sinal):
    p = subprocess.Popen(
        [sys.executable, '-c', 'from grasp_ml_pack import manual_control_node as m; '
         'print("pronto", flush=True); m.main()'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=dict(os.environ))
    try:
        assert p.stdout.readline().strip() == 'pronto'
        time.sleep(2.0)
        p.send_signal(sinal)
        _, err = p.communicate(timeout=5)
        assert p.returncode == 0, err
        assert 'Traceback' not in err
    finally:
        if p.poll() is None:
            p.kill()
            p.wait()
