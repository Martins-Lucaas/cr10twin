"""O que as medições de latência levam ao artigo: a curva deslocada cai sobre a do
gêmeo, e os rótulos das tabelas vêm dos dados."""
import csv
import json
import math

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
matplotlib = pytest.importorskip('matplotlib')
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                 # noqa: E402

from touch_pack import hand_latency_probe, latency_probe        # noqa: E402
from touch_pack.constants import ARM_JOINTS, HAND_JOINTS        # noqa: E402
from touch_pack.latency_report import analyze_capture, write_outputs    # noqa: E402


@pytest.fixture(params=[latency_probe.LatencyProbe,
                        hand_latency_probe.HandLatencyProbe], ids=['braço', 'mão'])
def medidor(request, tmp_path, monkeypatch):
    for m in (latency_probe, hand_latency_probe):
        monkeypatch.setattr(m, 'LATENCY_DIR', str(tmp_path))
    rclpy.init()
    n = request.param()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def captura(n, atraso):
    """O REAL repete o SIM `atraso` segundos depois."""
    def q(t):
        return [0.3 * math.sin(2 * math.pi * 0.4 * t)] + [0.0] * 5
    ts = np.arange(0.0, 10.0, 0.01)
    n._sim = [(1000 + t, q(t)) for t in ts]
    n._real = [(1000 + t, q(t - atraso)) for t in ts]
    return n.analyze()


@pytest.mark.parametrize('atraso', [0.2, -0.2])
def test_a_curva_deslocada_cai_sobre_a_do_gemeo(medidor, monkeypatch, atraso):
    monkeypatch.setattr(plt, 'close', lambda *_: None)
    medidor.report_and_save(captura(medidor, atraso))
    sim, _, deslocada = plt.gca().get_lines()
    x, y = deslocada.get_data()
    meio = (x > 1) & (x < 8)
    assert np.abs(np.interp(x[meio], *sim.get_data()) - y[meio]).max() < 0.5


def test_atraso_alem_da_busca_avisa(medidor, monkeypatch):
    avisos = []

    class Log:
        def info(self, m): pass
        def warning(self, m): avisos.append(m)

    monkeypatch.setattr(medidor, 'get_logger', Log)
    medidor.report_and_save(captura(medidor, 0.2))
    assert not any('max_lag_s' in a for a in avisos)
    medidor.report_and_save(captura(medidor, 0.9))
    assert any('max_lag_s' in a for a in avisos)


def grava(pasta, nome, juntas, amp_deg, **meta):
    """Uma captura com a primeira junta em movimento e o SIM 72 ms atrás."""
    raw = pasta / f'{nome}_raw.csv'
    with open(raw, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['t_mono_s', 'source'] + [f'{j}_rad' for j in juntas])
        for fonte, dt in (('sim', 0.072), ('real', 0.0)):
            for t in np.arange(0.0, 20.0, 0.008):
                q = math.radians(amp_deg) * math.sin(2 * math.pi * 0.25 * (t - dt))
                w.writerow([f'{t:.6f}', fonte, f'{q:.6f}'] + ['0.0'] * 5)
    (pasta / f'{nome}_result.json').write_text(json.dumps(meta))
    return analyze_capture(str(raw), 0.3)


def test_as_faixas_e_a_contagem_vem_das_capturas(tmp_path):
    rows = (grava(tmp_path, 'a', ARM_JOINTS, 2.0, direction_requested='real_to_sim')
            + grava(tmp_path, 'b', ARM_JOINTS, 20.0, direction_requested='real_to_sim')
            + grava(tmp_path, 'c', ARM_JOINTS, 5.0, direction_requested='sim_to_real'))
    tex = open(write_outputs(rows, str(tmp_path))[1]).read()
    assert 'Drag-teach (1.4--14.1 deg) & 2 &' in tex      # desvio padrão: amp/√2
    assert 'GUI jog (3.5--3.5 deg) & 1 &' in tex
    assert '3 das 3 capturas' in tex


def test_a_mao_so_se_move_pela_gui(tmp_path):
    rows = grava(tmp_path, 'm', HAND_JOINTS, 20.0, subsystem='hand',
                 direction_requested='auto')
    tex = open(write_outputs(rows, str(tmp_path))[1]).read()
    assert 'GUI jog (14.1--14.1 deg) & 1 &' in tex
    assert 'rag-teach' not in tex
