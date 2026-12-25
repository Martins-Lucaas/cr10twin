"""A esteira traz os três objetos em ordem, e a fila autônoma segue até o fim: um
ciclo que falha não a trava, e uma parada do operador a encerra."""

import json
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip('rclpy')

from std_msgs.msg import String                         # noqa: E402
from std_srvs.srv import Trigger                        # noqa: E402

from grasp_ml_pack.conveyor_controller import ConveyorControllerNode    # noqa: E402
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
