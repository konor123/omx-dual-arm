"""Leader adapter: name-based selection and replay of a recorded leader file (no ROS)."""
import json

import numpy as np

from omx_sim.env import TowelSim
from omx_sim.ros_leader import LeaderStream, run_replay, topic
from omx_sim.scene import START_POSE, SceneConfig

NAMES = ['gripper_joint_1', 'joint3', 'joint1', 'joint2', 'joint5', 'joint4', 'gripper_joint_2']


def test_topics_are_the_launch_leader_topics():
    assert topic('left', 'trajectory') == '/left/leader/joint_trajectory'
    assert topic('right', 'states') == '/right/leader/joint_states'


def test_stream_orders_by_name_and_drops_bad_messages():
    s = LeaderStream()
    assert s.targets() is None
    assert s.feed('left', NAMES, [0.6, 0.3, 0.1, 0.2, 0.5, 0.4, -0.6])
    assert not s.feed('right', ['joint1'], [0.0])
    assert s.dropped == 1
    assert s.feed('right', NAMES, [0.0] * 7)
    assert np.allclose(s.targets()[:6], [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])


def test_replay_moves_followers(tmp_path):
    sim = TowelSim(SceneConfig(cloth_spacing=25.0, cloth_selfcollide='none'))
    path = tmp_path / 'leaders.jsonl'
    from omx_sim.kin import arms_from_guard
    from omx_sim.leader_input import ready_pose
    target = ready_pose(arms_from_guard(sim.cfg.guard_file))[:6]
    target[0] += 0.1
    target[5] = 0.6
    order = [5, 2, 0, 1, 4, 3]          # JOINTS index of each name in NAMES
    with open(path, 'w') as f:
        for k in range(100):
            t = 0.02 * k
            q = np.array(START_POSE) + (target - np.array(START_POSE)) * min(1.0, k / 60)
            for arm in ('left', 'right'):
                f.write(json.dumps({'t': t, 'arm': arm, 'name': NAMES,
                                    'position': [float(q[i]) for i in order] + [-float(q[5])]}) + '\n')
    run_replay(sim, str(path))
    sim.advance(100, lambda s: s.leader_q())
    assert np.abs(sim.follower_q()[:6] - target).max() < 0.05
    assert np.abs(sim.follower_q()[6:] - target).max() < 0.05
