"""Nenhum teste lê ou grava o plano salvo da bancada (~/.config/touch_pack), nem
fala com o robô, a mão ou a simulação que estiverem ligados: domínio ROS próprio."""
import os

import pytest

os.environ['ROS_DOMAIN_ID'] = str(215 + os.getpid() % 17)


@pytest.fixture(autouse=True)
def _plano_salvo_isolado(tmp_path, monkeypatch):
    try:
        import touch_pack.explorer_attack  # noqa: F401 — precisa de std_msgs
    except Exception:
        return
    monkeypatch.setattr('touch_pack.explorer_attack._SURFACE_PLANE_FILE',
                        str(tmp_path / 'surface_plane.json'))
