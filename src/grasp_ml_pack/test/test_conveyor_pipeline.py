"""A esteira traz os três objetos em ordem, e a fila autônoma segue até o fim: um
ciclo que falha não a trava, e uma parada do operador a encerra."""

import json
import re
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip('rclpy')

from std_msgs.msg import String                         # noqa: E402
from std_srvs.srv import Trigger                        # noqa: E402

from grasp_ml_pack.collision import PICK_OBJ_BBOX       # noqa: E402
from grasp_ml_pack.conveyor_controller import _SPAWN_SDF, ConveyorControllerNode    # noqa: E402
from grasp_ml_pack.pipeline import AutoState, PipelineNode      # noqa: E402


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


@pytest.fixture
def esteira():
    no = ConveyorControllerNode()
    no.postos = []
    no._spawn_object = lambda o: no.postos.append(o) or True
    no._delete_object = lambda: True
    no.estados = []
    no._pub_status = SimpleNamespace(
        publish=lambda m: no.estados.append(json.loads(m.data)))
    yield no
    no.destroy_node()


def test_a_esteira_traz_os_tres_em_ordem(esteira):
    for _ in range(4):
        assert esteira._cb_advance(None, Trigger.Response()).success
        assert esteira.estados[-1]['has_object']        # avisa na hora, não em 1 s
        assert esteira._cb_retreat(None, Trigger.Response()).success
        assert not esteira.estados[-1]['has_object']
    assert esteira.postos == ['frasco', 'tubo', 'ampola', 'frasco']


def test_cada_objeto_nasce_com_um_nome_so_dele():
    """Com o nome do anterior, o Gazebo às vezes apaga o visual do novo junto com
    o do antigo: ele está lá, e a câmera não o vê."""
    no, pedidos = ConveyorControllerNode(), []

    def cliente(acao):
        def call(req):
            pedidos.append((acao, req.name))
            r = SimpleNamespace(success=True)
            return SimpleNamespace(done=lambda: True, result=lambda: r)
        return SimpleNamespace(wait_for_service=lambda timeout_sec: True, call_async=call)

    no._sim_only, no._spawn_cli, no._delete_cli = True, cliente('põe'), cliente('tira')
    for obj in ('frasco', 'tubo', 'tubo'):
        assert no._cb_spawn_specific(obj, None, Trigger.Response()).success
    (_, a), tira_a, (_, b), tira_b, (_, c) = pedidos
    assert tira_a == ('tira', a) and tira_b == ('tira', b)
    assert len({a, b, c}) == 3 and all(n.startswith('pick_object') for n in (a, b, c))
    no.destroy_node()


@pytest.mark.parametrize('obj', list(_SPAWN_SDF))
def test_as_medidas_do_objeto_sao_as_do_que_nasce_na_esteira(obj):
    r, h = map(float, re.search(r'<radius>(.+?)</radius><length>(.+?)</length>',
                                _SPAWN_SDF[obj]).groups())
    assert PICK_OBJ_BBOX[obj][3:] == pytest.approx((2 * r, 2 * r, h))


class Celula:
    """Esteira, câmera e executor falsos em volta do PipelineNode."""

    def __init__(self, resultados):
        self.p = PipelineNode()
        self.p._auto = True
        self.resultados = list(resultados)
        self.cel = {'busy': False, 'cycles': 0, 'stops': 0, 'last_cycle': None}
        self.objeto, self.avancos, self.retiradas = False, 0, 0
        self.p._adv_cli = self._cliente(self._avanca)
        self.p._ret_cli = self._cliente(self._retira)
        self.p._gsp_cli = self._cliente(self._pega)

    @staticmethod
    def _cliente(fn):
        def call(_req):
            r = Trigger.Response(success=True)
            fn(r)
            return SimpleNamespace(done=lambda: True, result=lambda: r)
        return SimpleNamespace(service_is_ready=lambda: True, call_async=call)

    def _avanca(self, r):
        r.success, self.objeto = not self.objeto, True
        self.avancos += 1

    def _retira(self, _r):
        self.objeto = False
        self.retiradas += 1

    def _pega(self, _r):
        ok = self.resultados.pop(0)
        if ok is None:                                  # o operador apertou E-STOP
            self.cel['stops'] += 1
        self.cel['cycles'] += 1
        self.cel['last_cycle'] = {'success': bool(ok), 'reason': '' if ok else 'escapou'}
        if ok:
            self.objeto = False                         # o executor o retira da caixa

    def passo(self):
        self.p._cb_conv(String(data=json.dumps({'has_object': self.objeto})))
        self.p._last_det = 'frasco' if self.objeto else None
        self.p._cb_cell(String(data=json.dumps(self.cel)))
        self.p._step()


def test_ciclo_que_falha_nao_trava_a_fila():
    c = Celula([True, False, True])
    for _ in range(60):
        c.passo()
    assert c.p._auto_state is AutoState.DONE
    assert (c.p._cycle, c.p._ok) == (3, 2)
    assert (c.avancos, c.retiradas) == (3, 1)   # o objeto da falha saiu da esteira


def test_parada_encerra_a_fila():
    c = Celula([True, None, True, True])
    for _ in range(60):
        c.passo()
    assert c.p._auto_state is AutoState.DONE
    assert c.avancos == 2 and c.resultados == [True, True]  # nada voltou a andar
