"""O executor de verdade, com braço, mão, Gazebo e esteira falsos: o que ele faz
quando tudo dá certo, quando o objeto escapa e quando alguém manda parar."""

import json
import threading
import time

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

from grasp_ml_pack import grasp_strategy as S           # noqa: E402
from grasp_ml_pack.collision import BIN_BBOX, PICK_OBJ_BBOX     # noqa: E402
from grasp_ml_pack.grasp_executor import GraspExecutorNode      # noqa: E402

BRACO = [f'joint{i}' for i in range(1, 7)]
FASES = ['APPROACH', 'DESCEND', 'ENGAGE', 'GRASPING', 'LIFTING',
         'TRANSIT', 'PLACING', 'HOMING']
RAPIDEZ = 30            # quantas vezes o relógio da simulação corre


class Celula(Node):
    """Braço e mão vão aonde mandam. O objeto que estiver no ponto da pega
    quando a mão fecha segura os dedos e sobe com ela."""

    def __init__(self, obj='frasco'):
        super().__init__('celula_falsa')
        g = ReentrantCallbackGroup()
        self.obj, self.pos = obj, np.array(PICK_OBJ_BBOX[obj][:3], float)
        self.q, self.mao = S.HOME_Q.copy(), {}
        self.preso = None               # objeto no frame da mão
        self.solto = None               # onde a mão o largou
        self.segura = True              # False: a mão fecha sem tocar em nada
        self.escapes = 0                # quantas vezes ainda vai escapar ao subir
        self.assumido = None            # como outro programa toma o braço: goal ou tópico
        self.gazebo = True
        self.camera = None              # (classe, x, y, z) publicado pela câmera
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
            pose.orientation.w = 1.0
            self._ms.publish(ModelStates(name=['pick_object'], pose=[pose]))
        self._cs.publish(String(data=json.dumps(
            {'has_object': bool(self.obj), 'current_obj': self.obj or 'none'})))
        if self.camera:
            det = Detection2D(results=[ObjectHypothesisWithPose()])
            h = det.results[0]
            h.hypothesis.class_id = self.camera[0]
            p = h.pose.pose.position
            p.x, p.y, p.z = self.camera[1:]
            self._det.publish(Detection2DArray(detections=[det]))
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
        fechando = g.request.trajectory.points[-1].positions[1] > 0.5     # Index

        def aplica(alvo):
            R, p = S.hand_pose(self.q)
            if not fechando:
                if self.preso is not None:      # cai reto no fundo da caixa
                    self.solto, self.preso = self.pos.copy(), None
                    self.pos = np.array([*self.pos[:2], BIN_BBOX['box1'][2]])
            elif (self.segura and self.obj and self.preso is None and np.abs(
                    S.in_hand(self.q, self.pos) - S.GRASP[self.obj]).max() < 0.004):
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
            if f in FASES and (not out or out[-1] != f):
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
def test_o_ciclo_entrega_na_caixa_do_objeto(celula):
    obj = celula.obj
    assert celula.pede('execute_grasp').success
    fim = celula.terminou()
    assert fim['state'] == 'IDLE' and fim['cycles'] == 1 and fim['holding'] is None
    assert fim['last_cycle'] == {'object': obj, 'success': True, 'reason': '',
                                 'grip': fim['last_cycle']['grip'],
                                 'box': S.OBJ_BIN[obj]}
    assert celula.fases() == FASES
    assert celula.solto[:2] == pytest.approx(BIN_BBOX[S.OBJ_BIN[obj]][:2], abs=0.01)
    assert celula.retiradas == 1 and na_home(celula)
    assert fim['hand'] == S.OPEN_HAND and fim['hand_n'] == 3    # abre, fecha, solta


def test_o_objeto_que_escapa_e_pego_de_novo_onde_caiu(celula):
    celula.escapes = 1
    celula.pede('execute_grasp')
    fim = celula.terminou()
    assert fim['last_cycle']['success'] is True
    assert celula.fases()[:10] == [*FASES[:5], *FASES[:5]]


def test_falha_diz_o_motivo_e_volta_a_home(celula):
    celula.segura = False
    celula.pede('execute_grasp')
    fim = celula.terminou()
    assert fim['state'].startswith('FALHA:')
    assert fim['last_cycle']['success'] is False and fim['cycles'] == 1
    assert '2 tentativas: nenhum dedo encostou' in fim['last_cycle']['reason']
    assert na_home(celula) and fim['hand'] == S.OPEN_HAND and fim['stops'] == 0
    # O motivo aparece na hora, antes de o braço voltar à HOME.
    estados = [e['state'].split(':')[0] for e in celula.estados]
    assert estados.index('FALHA') < estados.index('HOMING')
    assert celula.pede('go_home').success               # e aceita novos pedidos
    assert celula.terminou()['state'] == 'IDLE'


def test_pedido_impossivel_e_recusado_na_hora(celula):
    r = celula.pede('pick_tubo')
    assert not r.success and 'há frasco, não tubo' in r.message
    r = celula.pede('deliver')
    assert not r.success and 'Nada na mão' in r.message
    celula.obj = None
    time.sleep(0.1)
    r = celula.pede('execute_grasp')
    assert not r.success and 'Estação vazia' in r.message
    assert celula.goals == [] and not celula.ultimo['busy']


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


def test_passo_a_passo_espera_o_operador(celula):
    celula.pede('step_by_step', SetBool.Request(data=True))
    celula.pede('pick_frasco')
    for i in range(1, 5):
        espera(lambda: celula.ultimo['waiting'])
        n = len(celula.goals)
        time.sleep(0.15)
        assert len(celula.goals) == n and celula.fases() == FASES[:i]
        assert celula.pede('next_phase').success
        espera(lambda: len(celula.fases()) > i)
    assert celula.terminou()['holding'] == 'frasco'
    assert not celula.pede('next_phase').success


def test_na_celula_real_vale_a_camera_e_o_sensor_da_mao(celula):
    celula.gazebo = False
    celula.executor_.set_parameters([rclpy.parameter.Parameter('sim_only', value=False)])
    time.sleep(0.1)
    celula.executor_._world_obj = None
    r = celula.pede('execute_grasp')
    assert not r.success and 'detectado' in r.message           # sem câmera não anda
    celula.pos[1] = 0.03
    celula.camera = ('frasco', *map(float, celula.pos))
    celula.sensor = True
    time.sleep(0.1)
    assert celula.pede('pick_frasco').success
    assert celula.terminou()['holding'] == 'frasco' and celula.preso is not None
    celula.sensor = False               # cai no caminho
    time.sleep(0.1)
    celula.pede('deliver')
    fim = celula.terminou()
    assert 'escapou no caminho' in fim['state'] and fim['holding'] is None
    assert na_home(celula)
    celula.camera = None                # câmera muda: o que ela viu não vale mais
    time.sleep(2.1)
    assert not celula.pede('execute_grasp').success
