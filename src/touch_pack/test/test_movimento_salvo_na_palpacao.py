"""Movimento salvo e palpação nunca rodam juntos: os dois movem o braço.

Um ▶ Run ou ↻ Loop com a palpação em curso mandava MovJ no meio do run: o
braço saía da descida e ia para as poses salvas (junta 1 a 60° da home na
célula simulada). Nenhum dos dois lados olhava para o outro, então a recusa
tem de valer nas duas ordens.

Dois estados enganam. Do clique em Start até o primeiro status do explorer o
braço já vai para a home e a tela ainda diz IDLE. E a tela manda as poses mais
depressa do que o braço as cumpre: dado o movimento por encerrado, a fila do
CR10 ainda anda.
"""
import time

import pytest

pytest.importorskip('rclpy')

from test_salto_para_zeros import _aperta_start, _gui        # noqa: E402


class _CR10:
    """Só o que o movimento salvo usa. RobotMode 7 = executando a fila."""

    def __init__(self):
        self.modo, self.movj = 7, 0

    def robot_mode(self):
        return f'0,{{{self.modo}}},RobotMode();'

    def mov_j_joint_deg(self, _q):
        self.movj += 1

    def stop_motion(self):
        self.modo = 5

    def _send_dash(self, _cmd):
        return '0,{},;'


def _tela(cr10, **estado):
    """GUI com um movimento salvo de uma pose e 0,1 s."""
    return _gui(
        cr10, _poses=[{'id': 1, 'name': 'a', 'q_deg': [30.0] * 6}],
        _movements=[{'id': 1, 'name': 'm', 'pose_ids': [1],
                     'dur_s': 0.1, 'speed_pct': 10}],
        **estado)


def _aperta_run(cr10=None, loop=False, **estado):
    g = _tela(cr10, **estado)
    g._start_movement(1, loop)
    return g


# ── 1. Run e Loop recusados com a palpação em curso ───────────────────

@pytest.mark.parametrize('estado, motivo', [
    ({'_latest_phase': 'DESCENDING'}, 'DESCENDING'),
    ({'_latest_phase': 'SLIDING'}, 'SLIDING'),
    ({'_starting_palpation': True}, 'starting'),        # tara e ida à home
    ({'_start_published_t': None}, 'starting'),         # publicado agora
    ({'_latest_phase': 'FROZEN', '_estop_latched': True}, 'E-STOP'),
    ({'_estop_latched': True}, 'E-STOP'),
], ids=['descendo', 'slide', 'start_clicado', 'start_publicado',
        'estop_no_run', 'estop_parado'])
def test_movimento_salvo_recusado(estado, motivo):
    if '_start_published_t' in estado:
        estado = {'_start_published_t': time.time()}
    cr10 = _CR10()
    g = _aperta_run(cr10, **estado)
    assert g._exec_thread is None and g._exec_movement_id is None
    assert cr10.movj == 0 and not g._arm_pub.msgs, 'o movimento salvo saiu'
    assert motivo in g.status[-1], 'a tela não disse por quê'


@pytest.mark.parametrize('fase', ['IDLE', 'DONE', 'ABORTED'])
def test_movimento_salvo_livre_fora_da_palpacao(fase):
    cr10 = _CR10()
    cr10.modo = 5
    g = _aperta_run(cr10, _latest_phase=fase)
    g._exec_thread.join(5.0)
    assert cr10.movj == 1 and not g._exec_thread.is_alive()


# ── 2. Start recusado até o braço cumprir o movimento salvo ───────────

def test_start_espera_a_fila_do_cr10():
    cr10 = _CR10()
    g = _aperta_run(cr10)
    time.sleep(0.6)                      # os 0,1 s da única pose já passaram
    assert g._exec_movement_id is None and cr10.movj == 1
    tela, passou = _aperta_start(_exec_thread=g._exec_thread)
    assert not passou, 'a palpação começaria com o braço a caminho da pose'
    assert 'saved motion' in tela.status[-1]
    assert tela._starting_palpation is False, 'o botão Start ficaria travado'
    assert time.monotonic() - g._last_robot_cmd_t < 0.5, (
        'o heartbeat tomaria o movimento por alguém empurrando o braço')
    cr10.modo = 5                                       # o braço chegou
    g._exec_thread.join(5.0)
    _, passou = _aperta_start(_exec_thread=g._exec_thread)
    assert passou


# ── 3. Os dois botões de Stop encerram o movimento salvo ──────────────

DOIS_STOPS = pytest.mark.parametrize('parar', [
    lambda g: g._on_stop_palpation(), lambda g: g._stop_execution()],
    ids=['stop_palpation', 'stop_do_movimento'])


@DOIS_STOPS
def test_stop_encerra_o_loop_e_libera_o_start(parar):
    """O Stop Palpation só esvaziava a fila do CR10: o braço parava um
    instante e a thread do loop o mandava para a pose seguinte."""
    cr10 = _CR10()
    g = _aperta_run(cr10, loop=True)
    time.sleep(0.3)
    parar(g)
    enviados = cr10.movj
    g._exec_thread.join(1.0)
    assert not g._exec_thread.is_alive() and cr10.movj == enviados > 0
    _, passou = _aperta_start(_exec_thread=g._exec_thread)
    assert passou


@DOIS_STOPS
def test_movj_que_ja_ia_sair_nao_sobrevive_ao_stop(parar):
    """O Stop() chega ao controlador entre a checagem da thread e o MovJ."""
    cr10 = _CR10()
    g = _tela(cr10)

    def movj(_q):
        parar(g)
        cr10.modo = 7                    # só então o MovJ chega, e o braço anda

    cr10.mov_j_joint_deg = movj
    g._start_movement(1)
    g._exec_thread.join(1.0)
    assert cr10.modo == 5, 'o braço seguiu para a pose depois do Stop'
