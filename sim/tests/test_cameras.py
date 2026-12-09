"""sim/cameras.yaml: one place for camera position, angle, image size and fps."""
import math

import numpy as np
import pytest

from omx_sim.env import Cameras, TowelSim
from omx_sim.record import features
from omx_sim.scene import SceneConfig, load_cameras


def write(tmp_path, top, side, fps=15):
    p = tmp_path / 'cams.yaml'
    import yaml
    p.write_text(yaml.safe_dump({'fps': fps, 'cameras': {'top': top, 'side': side}}))
    return str(p)


def test_default_file_is_two_top_views_over_the_towel_centre():
    fps, cams = load_cameras()
    assert fps == 15 and list(cams) == ['top_left', 'top_right']
    assert cams['top_left'].pos_mm == (-50, 250, 750) and cams['top_right'].pos_mm == (50, 250, 750)
    for c in cams.values():                 # straight down, +Y at the top of the image, same lens
        right, up = c.axes()
        assert np.allclose(right, [1, 0, 0]) and np.allclose(up, [0, 1, 0])
        assert (c.fovy_deg, c.width, c.height) == (55, 320, 240)


def test_previous_top_side_file_is_the_plan_layout():
    import os
    fps, cams = load_cameras(os.path.join(os.path.dirname(__file__), '..', 'cameras_top_side.yaml'))
    assert fps == 15
    assert cams['top'].pos_mm == (0, 250, 750) and cams['side'].pos_mm == (500, 250, 250)
    right, up = cams['top'].axes()          # straight down, +Y at the top of the image
    assert np.allclose(right, [1, 0, 0]) and np.allclose(up, [0, 1, 0])
    right, up = cams['side'].axes()         # looking to -X, 20 deg down
    s, c = math.sin(math.radians(20)), math.cos(math.radians(20))
    assert np.allclose(right, [0, 1, 0]) and np.allclose(up, [-s, 0, c])


def test_look_at_equals_yaw_pitch(tmp_path):
    side = {'pos_mm': [500, 250, 250], 'look_at_mm': [500 - 250 / math.tan(math.radians(20)), 250, 0]}
    _, cams = load_cameras(write(tmp_path, {'pos_mm': [0, 250, 750], 'yaw_deg': 90, 'pitch_deg': 90}, side))
    assert cams['side'].yaw_deg == pytest.approx(180) and cams['side'].pitch_deg == pytest.approx(20)


def test_bad_files_are_refused(tmp_path):
    top = {'pos_mm': [0, 250, 750], 'pitch_deg': 90}
    with pytest.raises(ValueError):
        load_cameras(write(tmp_path, top, {'yaw_deg': 180}))                    # no position
    with pytest.raises(ValueError):
        load_cameras(write(tmp_path, top, {'pos_mm': [1, 2, 3], 'zoom': 2}))    # unknown key
    with pytest.raises(ValueError):
        load_cameras(write(tmp_path, top, {'pos_mm': [1, 2, 3]}, fps=0))


def test_sizes_and_fps_reach_the_scene_images_and_dataset(tmp_path):
    path = write(tmp_path, {'pos_mm': [0, 250, 750], 'yaw_deg': 90, 'pitch_deg': 90, 'width': 160, 'height': 120},
                 {'pos_mm': [500, 250, 250], 'yaw_deg': 180, 'pitch_deg': 20, 'width': 200, 'height': 100}, fps=30)
    cfg = SceneConfig(cameras_file=path, mesh_dir=None)
    assert cfg.fps == 30
    sim = TowelSim(cfg)
    cams = Cameras(sim)
    assert cams.grab('top').shape == (120, 160, 3) and cams.grab('side').shape == (100, 200, 3)
    cams.close()
    f = features(cfg.cameras)
    assert f['observation.images.side']['shape'] == (100, 200, 3)
    # the top image sees the towel (yellow) in its middle
    cams = Cameras(sim)
    mid = cams.grab('top')[50:70, 70:90].reshape(-1, 3).mean(0)
    cams.close()
    assert min(mid[0], mid[1]) > mid[2] + 50     # yellow, not the green mat


def test_camera_names_and_count_come_from_the_file(tmp_path):
    import yaml
    p = tmp_path / 'two_top.yaml'
    p.write_text(yaml.safe_dump({'fps': 30, 'cameras': {
        'top_left': {'pos_mm': [-150, 250, 750], 'look_at_mm': [-75, 250, 0], 'width': 160, 'height': 120},
        'top_right': {'pos_mm': [150, 250, 750], 'look_at_mm': [75, 250, 0], 'width': 160, 'height': 120},
        'wrist': {'pos_mm': [0, 0, 300], 'pitch_deg': 60, 'yaw_deg': 90, 'width': 80, 'height': 60},
    }}, sort_keys=False))
    cfg = SceneConfig(cameras_file=str(p), mesh_dir=None)
    assert list(cfg.cameras) == ['top_left', 'top_right', 'wrist']
    f = features(cfg.cameras)
    assert [k for k in f if k.startswith('observation.images.')] == [
        'observation.images.top_left', 'observation.images.top_right', 'observation.images.wrist']
    sim = TowelSim(cfg)
    cams = Cameras(sim)
    assert cams.grab('wrist').shape == (60, 80, 3) and cams.grab('top_right').shape == (120, 160, 3)
    cams.close()
    from omx_sim.rollout import run_trial
    got = []
    run_trial(sim, lambda t, s: None, 0.1, cams=Cameras(sim), on_frame=lambda s, im: got.append(list(im)))
    assert got[0] == ['top_left', 'top_right', 'wrist'] and len(got) == 3     # 30 fps for 0.1 s


def test_bad_camera_name_is_refused(tmp_path):
    import yaml
    p = tmp_path / 'bad.yaml'
    p.write_text(yaml.safe_dump({'fps': 15, 'cameras': {'Top-Left': {'pos_mm': [0, 0, 700]}}}))
    with pytest.raises(ValueError):
        load_cameras(str(p))
