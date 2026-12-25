"""Tara e rotação da força de load_cell_link para o world."""
import numpy as np
import pytest

from rehab_pack.force_source import SOURCES, Tare, rot_z6


def test_tare_subtracts_window_mean():
    t = Tare()
    t.begin()
    for w in 10 * ([0, 1, 2, 0, 0, 0], [2, 1, 0, 0, 0, 0]):
        t.feed(w)
    assert t.finish() == ''
    assert np.allclose(t.apply([1, 1, 1, 0, 0, 0]), 0)
    assert np.allclose(t.apply([4, 1, 1, 0, 0, 1])[[0, 5]], [3, 1])


def test_tare_without_samples_fails_and_keeps_offset():
    t = Tare()
    t.offset = np.ones(6)
    t.begin()
    assert t.finish()
    assert np.allclose(t.offset, 1)


@pytest.mark.parametrize('fx', [np.linspace(0, 3, 40), np.full(40, np.nan)])
def test_tare_recusa_mao_no_mastro_e_nan(fx):
    t = Tare()
    t.begin()
    for v in fx:
        t.feed([v, 0, 0, 0, 0, 0])
    assert t.finish() and np.allclose(t.offset, 0)


def _tara(t, fz):
    t.begin()
    for v in fz + 0.05 * np.sin(np.arange(40)):         # tremor da mão
        t.feed([0, 0, v, 0, 0, 0])
    return t.finish()


def test_tara_recusa_mao_apoiada_e_parada():
    """8 N constantes não têm deriva: a tara os engolia, e ao soltar o mastro o
    braço andava 15 cm sozinho."""
    t = Tare()
    assert 'solte o mastro' in _tara(t, 8.0) and np.allclose(t.offset, 0)
    assert _tara(t, 0.77) == ''                          # só o peso do mastro
    assert _tara(t, -0.77) == ''                         # célula de cabeça para baixo
    assert _tara(t, 7.0) and t.offset[2] == pytest.approx(-0.77, abs=0.05)


def test_sources_frames():
    assert set(SOURCES) == {'sim', 'real'}
    assert SOURCES['sim'][1] == SOURCES['real'][1] == 'load_cell_link'


def test_load_cell_force_rotated_to_world():
    ament = pytest.importorskip('ament_index_python.packages')
    pytest.importorskip('xacro')
    try:
        cra = ament.get_package_share_directory('cra_description')
        rehab = ament.get_package_share_directory('rehab_pack')
    except Exception:
        pytest.skip('pacotes não instalados')
    from rehab_pack.constants import HOME_Q_RAD
    from rehab_pack.kinematics import Chain
    from rehab_pack.urdf_builder import build_robot_urdf
    ch = Chain(build_robot_urdf(cra, rehab)[1], tip='load_cell_link')
    R = ch.fk(HOME_Q_RAD)[:3, :3]
    # em HOME o eixo z da célula aponta para cima no world
    assert (R @ [0, 0, 1])[2] > 0.95
    f_w = R @ np.array([0, 0, 5.0])
    assert np.allclose(f_w, [0, 0, 5.0], atol=0.3)
    assert np.linalg.norm(f_w) == pytest.approx(5.0)


def test_giro_da_montagem_gira_forca_e_torque():
    w = rot_z6(np.pi / 2) @ [1, 0, 5, 0, 2, 3]
    assert np.allclose(w, [0, 1, 5, -2, 0, 3])
