"""Work-table layouts: the default (300 mm, 12-05/12-06 runs) and the real one of PLAN.md 3.5 (270 mm)."""
import numpy as np
import pytest

from omx_sim import scene
from omx_sim.kin import arms_from_guard


def test_default_layout_unchanged(monkeypatch):
    monkeypatch.delenv('OMX_SIM_LAYOUT', raising=False)
    cfg = scene.SceneConfig(mesh_dir=None)
    assert (cfg.towel_width, cfg.towel_depth, cfg.towel_mass_g) == (300.0, 200.0, 24.0)
    assert cfg.towel_spacing_x == 12.5 and cfg.towel_spacing_y == 12.5
    assert scene.layout_name() == scene.DEFAULT_LAYOUT_NAME
    kin = arms_from_guard(cfg.guard_file)
    assert kin['right'].axis_xy[0] - kin['left'].axis_xy[0] == pytest.approx(0.300)


def test_real_layout_matches_plan(monkeypatch):
    monkeypatch.setenv('OMX_SIM_LAYOUT', 'sim/layouts/real_270.yaml')
    cfg = scene.SceneConfig(mesh_dir=None)
    assert (cfg.towel_width, cfg.towel_depth, cfg.towel_near_y) == (300.0, 215.0, 150.0)
    nx, ny = cfg.grid()
    assert (nx - 1) * cfg.towel_spacing_x == pytest.approx(300.0)
    assert (ny - 1) * cfg.towel_spacing_y == pytest.approx(215.0)       # the grid spans the whole towel
    kin = arms_from_guard(cfg.guard_file)
    assert np.allclose([kin['left'].axis_xy[0], kin['right'].axis_xy[0]], [-0.135, 0.135])   # joint-1 axes 270 mm
    assert cfg.cameras['top_left'].pos_mm[1] == pytest.approx(257.5)                       # over the towel centre
    assert cfg.leader_bases[0][0] == -135.0
    assert 'real_270' in scene.layout_name()
    assert 'configs' not in cfg.guard_file.replace('\\', '/').split('/sim/')[-1]           # never the real arm's file


def test_unknown_layout_key_refused(tmp_path, monkeypatch):
    p = tmp_path / 'bad.yaml'
    p.write_text('towel_dept: 215\n')
    monkeypatch.setenv('OMX_SIM_LAYOUT', str(p))
    with pytest.raises(ValueError):
        scene.layout()
