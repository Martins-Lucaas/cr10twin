"""O executor de verdade, com braço, mão, câmera, Gazebo e esteira falsos: o que
ele faz quando tudo dá certo, quando o objeto escapa e quando alguém manda parar.
A esteira mente sobre o objeto: quem decide o que é, e com que pega, é a câmera."""

import json
import threading
import time
from collections import deque

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('gazebo_msgs')
pytest.importorskip('control_msgs')

from control_msgs.action import FollowJointTrajectory   # noqa: E402
from gazebo_msgs.msg import ModelStates                 # noqa: E402
from geometry_msgs.msg import Pose                      # noqa: E402
from rclpy.action import ActionServer, CancelResponse   # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup        # noqa: E402
from rclpy.executors import MultiThreadedExecutor      # noqa: E402
from rclpy.node import Node                             # noqa: E402
from sensor_msgs.msg import JointState                  # noqa: E402
from std_msgs.msg import Bool, String                   # noqa: E402
from std_srvs.srv import SetBool, Trigger               # noqa: E402
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose  # noqa: E402

from grasp_ml_pack import grasp_executor as E           # noqa: E402
from grasp_ml_pack import grasp_strategy as S           # noqa: E402
from grasp_ml_pack.collision import BIN_BBOX, PICK_OBJ_BBOX     # noqa: E402
from grasp_ml_pack.grasp_executor import (              # noqa: E402
    _HAND_PRIMARY, _make_hand_goal, GraspExecutorNode)
from grasp_ml_pack.kinematics import HAND_LOWER         # noqa: E402

BRACO = [f'joint{i}' for i in range(1, 7)]
FASES = ['APPROACH', 'DESCEND', 'GRASPING', 'LIFTING', 'TRANSIT', 'PLACING', 'HOMING']
FASES_TUBO = [*FASES[:2], 'ENGAGE', *FASES[2:]]         # só ele é pego de lado
RAPIDEZ = 30            # quantas vezes o relógio da simulação corre


def juntas_da_mao(cfg):
    traj = _make_hand_goal(cfg, 1.0).trajectory
    return dict(zip(traj.joint_names, traj.points[0].positions))


class Celula(Node):
    """Braço e mão vão aonde mandam. O objeto que estiver no ponto da pega DELE
    quando a mão fecha com a pega DELE segura os dedos e sobe com ela."""

    def __init__(self, obj='frasco'):
        super().__init__('celula_falsa')
        g = ReentrantCallbackGroup()
        self.obj, self.pos = obj, np.array(PICK_OBJ_BBOX[obj][:3], float)
        self.q, self.mao = S.HOME_Q.copy(), juntas_da_mao(HAND_LOWER)
        self.preso = None               # objeto no frame da mão
        self.solto = None               # onde a mão o largou
        self.segura = True              # False: a mão fecha sem tocar em nada
        self.escapes = 0                # quantas vezes ainda vai escapar ao subir
        self.assumido = None            # como outro programa toma o braço: goal ou tópico
        self.gazebo = True
        self.tombo = 0.0                # inclinação do objeto (graus)
        self.camera = True              # False: muda. 'vazia', 'tubo'…: o que ela diz ver
        self.atraso = 0.0               # s de simulação entre a foto e a detecção
        self._fotos = deque()
        self.sensor = None              # /grasp/holding da mão real
        self.goals, self.cancelados, self.retiradas = [], 0, 0
        self.estados, self._marca = [], 0
        self._js = self.create_publisher(JointState, '/joint_states', 10)
        self._ms = self.create_publisher(ModelStates, '/gazebo/model_states', 10)
        self._cs = self.create_publisher(String, '/conveyor/status', 10)
        self._det = self.create_publisher(Detection2DArray, '/detected_objects', 10)
        self._hold = self.create_publisher(Bool, '/grasp/holding', 10)
        self.create_subscription(
            String, '/cell/status', lambda m: self.estados.append(json.loads(m.data)), 50,
            callback_group=g)
        self.create_service(Trigger, '/conveyor/retreat', self._retira, callback_group=g)
        for nome, fn in (('cr10_group', self._anda), ('hand_position', self._fecha)):
            ActionServer(self, FollowJointTrajectory,
                         f'/{nome}_controller/follow_joint_trajectory', fn,
                         cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=g)
        self._clis = {}
        self._grupo = g
        self._mundo = threading.Lock()  # quem move o objeto: a mão ou o relógio
        self._t0 = time.monotonic()
        self.create_timer(0.004, self._publica, callback_group=g)

    # O mundo
    def _publica(self):
        t = (time.monotonic() - self._t0) * RAPIDEZ
        m = JointState(name=[*BRACO, *self.mao],
                       position=[*map(float, self.q), *self.mao.values()])
        m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(t % 1 * 1e9)
        self._js.publish(m)
        with self._mundo:
            if self.preso is not None:
                R, p = S.hand_pose(self.q)
                self.pos = R @ self.preso + p
        if self.gazebo and self.obj:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, self.pos)
            meio = np.radians(self.tombo) / 2
            pose.orientation.x, pose.orientation.w = map(float, (np.sin(meio), np.cos(meio)))
            self._ms.publish(ModelStates(name=['pick_object_7'], pose=[pose]))
        self._cs.publish(String(data=json.dumps(        # e a esteira mente
            {'has_object': not self.obj,
             'current_obj': 'tubo' if self.obj == 'frasco' else 'frasco'})))
        if self.camera:
            vista = Detection2DArray(header=m.header)
            na_estacao = self.obj if self.preso is None and self.solto is None else None
            classe = na_estacao if self.camera is True else self.camera
            if classe in S.GRIPS:
                det = Detection2D(results=[ObjectHypothesisWithPose()])
                h = det.results[0]
                h.hypothesis.class_id, h.hypothesis.score = classe, 0.9
                p = h.pose.pose.position
                p.x, p.y, p.z = *map(float, self.pos[:2]), PICK_OBJ_BBOX[classe][2]
                vista.detections.append(det)
            self._fotos.append((t, vista))
            while self._fotos and self._fotos[0][0] <= t - self.atraso:
                self._det.publish(self._fotos.popleft()[1])
        if self.sensor is not None:
            self._hold.publish(Bool(data=self.sensor))

    def _retira(self, _q, r):
        self.retiradas += 1
        self.obj = None
        r.success = True
        return r

    def _segue(self, g, aplica):
        traj, antes = g.request.trajectory, 0.0
        self.goals.append(traj.joint_names[0])
        for p in traj.points:
            t = p.time_from_start.sec + p.time_from_start.nanosec / 1e9
            time.sleep((t - antes) / RAPIDEZ)
            antes = t
            if g.is_cancel_requested:
                self.cancelados += 1
                g.canceled()
                return FollowJointTrajectory.Result()
            with self._mundo:
                aplica(dict(zip(traj.joint_names, p.positions)))
        time.sleep(0.03)                # a última posição chega antes do resultado
        g.succeed()
        return FollowJointTrajectory.Result()

    def _anda(self, g):
        assumido, self.assumido = self.assumido, None
        if assumido == 'goal':
            g.abort()
            return FollowJointTrajectory.Result()
        if assumido == 'tópico':        # o controlador dá o goal por cumprido
            self.q = self.q + np.radians([0, 0, 5, 0, 0, 0])
            time.sleep(0.03)
            g.succeed()
            return FollowJointTrajectory.Result()

        def aplica(q):
            subiu = self.preso is not None and S.hand_pose(self.q)[1][2] > self._z_pega + 0.03
            if subiu and self.escapes:
                self.escapes -= 1
                self.preso = None       # cai de volta na esteira, 1 cm ao lado
                self.pos = np.array([self.pos[0] + 0.01, self.pos[1],
                                     PICK_OBJ_BBOX[self.obj][2]])
            self.q = np.array([q[j] for j in BRACO])
        return self._segue(g, aplica)

    def _fecha(self, g):
        traj = g.request.trajectory
        pedido = dict(zip(traj.joint_names, traj.points[-1].positions))

        def eh(cfg):
            return all(abs(pedido[j] - cfg[j]) < 1e-6 for j in _HAND_PRIMARY)

        grip = S.GRIPS[self.obj or 'frasco']

        def aplica(alvo):
            R, p = S.hand_pose(self.q)
            if not any(eh(passo) for passo in grip.close):
                if self.preso is not None:      # cai reto no fundo da caixa
                    self.solto, self.preso = self.pos.copy(), None
                    self.pos = np.array([*self.pos[:2], BIN_BBOX['box1'][2]])
            elif (eh(grip.close[-1]) and self.segura and self.obj and self.preso is None
                    and np.abs(R.T @ (self.pos - p) - grip.grasp).max() < 0.004):
                self.preso, self._z_pega = R.T @ (self.pos - p), p[2]
            folga = 0.05 if self.preso is not None else 0.0
            self.mao = {j: v - folga * j.endswith(('proximal_j01', 'distal_j01'))
                        for j, v in alvo.items()}
        return self._segue(g, aplica)

    # O operador
    def pede(self, nome, req=None):
        tipo = SetBool if req is not None else Trigger
        cli = self._clis.get(nome) or self._clis.setdefault(nome, self.create_client(
            tipo, f'/cell/{nome}', callback_group=self._grupo))
        assert cli.wait_for_service(5.0)
        self._marca = len(self.estados)
        fut = cli.call_async(req or Trigger.Request())
        espera(fut.done)
        return fut.result()

    @property
    def ultimo(self):
        return self.estados[-1] if self.estados else {}

    def fases(self):
        out = []
        for e in self.estados:
            f = e['state'].split(':')[0]
            if f in FASES_TUBO and (not out or out[-1] != f):
                out.append(f)
        return out

    def terminou(self, s=30.0):
        """Espera o último pedido acabar e devolve o estado final."""
        espera(lambda: any(e['busy'] for e in self.estados[self._marca:])
               and not self.ultimo['busy'], s)
        return self.ultimo


def espera(cond, s=10.0):
    fim = time.monotonic() + s
    while not cond():
        assert time.monotonic() < fim, 'não aconteceu no prazo'
        time.sleep(0.003)


@pytest.fixture
def celula(request):
    rclpy.init()
    no = Celula(getattr(request, 'param', 'frasco'))
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(no)
    roda = threading.Thread(target=ex.spin, daemon=True)
    roda.start()
    no.executor_ = GraspExecutorNode()
    ex.add_node(no.executor_)
    espera(lambda: no.ultimo)
    time.sleep(0.1)
    yield no
    ex.shutdown()
    roda.join(5.0)
    no.executor_.destroy_node()
    no.destroy_node()
    rclpy.try_shutdown()


def na_home(c):
    return np.abs(c.q - S.HOME_Q).max() < 0.02


@pytest.mark.parametrize('celula', ['frasco', 'tubo', 'ampola'], indirect=True)
def test_a_camera_decide_a_pega_e_o_ciclo_entrega_na_caixa(celula):
    obj = celula.obj
    grip = S.GRIPS[obj]
    assert celula.pede('execute_grasp').success
    fim = celula.terminou()
    assert any(e['state'] == f'APPROACH:{obj} com {grip.name}' for e in celula.estados)
    assert fim['state'] == 'IDLE' and fim['cycles'] == 1 and fim['holding'] is None
    assert fim['last_cycle'] == {'object': obj, 'success': True, 'reason': '',
                                 'grip': grip.name, 'box': S.OBJ_BIN[obj]}
    assert celula.fases() == (FASES_TUBO if obj == 'tubo' else FASES)
    assert celula.solto[:2] == pytest.approx(BIN_BBOX[S.OBJ_BIN[obj]][:2], abs=0.01)
    assert celula.retiradas == 1 and na_home(celula)
    # abre, fecha (o tubo em dois passos), solta
    assert fim['hand'] == grip.open_hand and fim['hand_n'] == 2 + len(grip.close)


def test_o_objeto_que_escapa_e_visto_e_pego_de_novo_onde_caiu(celula):
    celula.escapes = 1
    celula.pede('execute_grasp')
    fim = celula.terminou()
    assert fim['last_cycle']['success'] is True
    # Sai da frente da câmera antes de tentar de novo.
    assert celula.fases()[:9] == [*FASES[:4], 'HOMING', *FASES[:4]]


def test_falha_diz_o_motivo_e_volta_a_home(celula):
    celula.segura = False
    celula.pede('execute_grasp')
    fim = celula.terminou()
    assert fim['state'].startswith('FALHA:')
    assert fim['last_cycle']['success'] is False and fim['cycles'] == 1
    assert '2 tentativas: nenhum dedo encostou' in fim['last_cycle']['reason']
    assert na_home(celula) and fim['stops'] == 0
    assert fim['hand'] == S.GRIPS['frasco'].open_hand
    # O motivo aparece na hora, antes de o braço voltar à HOME.
    estados = [e['state'].split(':')[0] for e in celula.estados]
    assert 'HOMING' in estados[estados.index('FALHA'):]
    assert celula.pede('go_home').success               # e aceita novos pedidos
    assert celula.terminou()['state'] == 'IDLE'


def test_sem_ver_objeto_na_estacao_nada_se_move(celula):
    celula.camera = 'vazia'
    espera(lambda: celula.ultimo['seen'] is None)
    for pedido in ('pick', 'hover', 'approach', 'execute_grasp'):
        celula.pede(pedido)
        assert 'não vê objeto' in celula.terminou()['state']
    r = celula.pede('deliver')
    assert not r.success and 'Nada na mão' in r.message
    assert celula.goals == [] and celula.ultimo['cycles'] == 1


@pytest.mark.parametrize('mao_na_frente', [False, True])
def test_camera_muda_nao_vale_pelo_que_viu(celula, monkeypatch, mao_na_frente):
    monkeypatch.setattr(E, 'CAMERA_TIMEOUT', 0.5)
    if mao_na_frente:
        celula.pede('approach')
        celula.terminou()
    espera(lambda: celula.ultimo['seen'] == 'frasco')
    celula.camera = False                               # o detector caiu
    espera(lambda: celula.ultimo['seen'] is None, 2.0)
    celula.pede('pick')
    assert 'o detector está no ar' in celula.terminou()['state']
    assert 'DESCEND' not in celula.fases() and na_home(celula)


def test_objeto_recem_posto_pode_faltar_nas_primeiras_imagens(celula, monkeypatch):
    monkeypatch.setattr(E, 'LOOK_TIME', 60.0, raising=False)    # 2 s de parede
    celula.camera = 'vazia'
    espera(lambda: celula.ultimo['seen'] is None)
    celula.pede('pick')
    time.sleep(0.2)
    celula.camera = True
    assert celula.terminou()['holding'] == 'frasco'


def test_o_que_esta_na_mao_nao_esta_na_estacao(celula):
    celula.pede('pick')
    celula.terminou()
    celula.camera = 'frasco'            # ela o vê passar, na mão
    celula.pede('deliver')
    celula.terminou()
    assert {e['seen'] for e in celula.estados if e['holding']} == {None}


def test_vale_a_imagem_tirada_depois_do_pedido(celula):
    celula.atraso = 9.0                 # 0,3 s: a detecção que chega é do frasco
    time.sleep(0.4)
    celula.obj = 'tubo'
    celula.pos[2] = PICK_OBJ_BBOX['tubo'][2]
    celula.pede('pick')
    assert celula.terminou()['holding'] == 'tubo' and celula.preso is not None


def test_com_algo_na_mao_nao_pega_outro_nem_o_larga(celula):
    celula.pede('pick')
    assert celula.terminou()['holding'] == 'frasco'
    for pedido in ('pick', 'execute_grasp'):
        r = celula.pede(pedido)
        assert not r.success and 'já segura frasco' in r.message
    assert celula.preso is not None and celula.ultimo['holding'] == 'frasco'


def test_a_mao_na_frente_da_camera_nao_faz_esquecer_o_objeto(celula):
    celula.pede('hover')
    celula.terminou()
    assert celula.fases() == FASES[:2] and celula.preso is None
    celula.camera = 'vazia'             # a mão o esconde
    time.sleep(0.1)
    assert celula.ultimo['seen'] == 'frasco'
    assert celula.pede('close_hand').success            # fecha com a pega dele
    assert celula.terminou()['holding'] == 'frasco' and celula.preso is not None


@pytest.mark.parametrize('celula', ['tubo'], indirect=True)
def test_objeto_trocado_embaixo_da_mao_e_olhado_de_novo(celula):
    celula.pede('approach')
    celula.terminou()
    celula.obj = 'ampola'
    celula.pos[2] = PICK_OBJ_BBOX['ampola'][2]
    espera(lambda: celula.ultimo['seen'] is None, 1.0)
    celula.estados.clear()
    celula.pede('pick')
    assert celula.terminou()['holding'] == 'ampola' and celula.preso is not None
    assert celula.fases() == ['HOMING', *FASES[:4]]


def test_objeto_tombado_nao_e_pego(celula):
    celula.tombo = 60.0
    time.sleep(0.1)
    celula.pede('pick')
    assert 'tombado' in celula.terminou()['state'] and celula.goals == []


def test_stop_para_no_lugar_e_a_entrega_continua_dali(celula):
    celula.pede('execute_grasp')
    espera(lambda: celula.ultimo['state'].startswith('TRANSIT'))
    q = celula.q.copy()
    espera(lambda: np.abs(celula.q - q).max() > 0.1)
    assert celula.pede('stop').success
    espera(lambda: celula.cancelados == 1, 0.5)
    parado, n = celula.q.copy(), len(celula.goals)
    fim = celula.terminou()
    assert fim['state'] == 'PARADO:pelo operador' and fim['stops'] == 1
    assert fim['holding'] == 'frasco' and celula.preso is not None
    time.sleep(0.3)
    assert np.array_equal(celula.q, parado) and len(celula.goals) == n
    assert celula.pede('deliver').success
    assert celula.terminou()['holding'] is None and na_home(celula)


@pytest.mark.parametrize('como', ['goal', 'tópico'])
def test_quem_assume_o_braco_fica_com_ele(celula, como):
    celula.pede('execute_grasp')
    espera(lambda: celula.ultimo['state'].startswith('LIFTING'))
    celula.assumido = como
    fim = celula.terminou()
    assert fim['state'].startswith('PARADO:') and 'outro programa' in fim['state']
    assert fim['stops'] == 1 and fim['holding'] == 'frasco'
    assert celula.preso is not None and not na_home(celula)     # não solta nem foge


@pytest.mark.parametrize('celula', ['tubo'], indirect=True)
def test_passo_a_passo_espera_o_operador(celula):
    celula.pede('step_by_step', SetBool.Request(data=True))
    celula.pede('pick')
    for i in range(1, 5):
        espera(lambda: celula.ultimo['waiting'])
        n = len(celula.goals)
        time.sleep(0.15)
        assert len(celula.goals) == n and celula.fases() == FASES_TUBO[:i]
        assert celula.pede('next_phase').success
        espera(lambda: len(celula.fases()) > i)
    assert celula.terminou()['holding'] == 'tubo'
    assert not celula.pede('next_phase').success


def test_na_celula_real_vale_o_sensor_da_mao(celula):
    celula.gazebo = False
    time.sleep(0.1)
    celula.executor_._world_obj = None
    celula.pos[1] = 0.03
    celula.sensor = True
    time.sleep(0.1)
    assert celula.pede('pick').success
    assert celula.terminou()['holding'] == 'frasco' and celula.preso is not None
    celula.sensor = False               # cai no caminho
    time.sleep(0.1)
    celula.pede('deliver')
    fim = celula.terminou()
    assert 'escapou no caminho' in fim['state'] and fim['holding'] is None
    assert na_home(celula)
