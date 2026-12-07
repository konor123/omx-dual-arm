"""learning/ 의 순수 로직 시험. LeRobot·torch·ROS 없이 돈다(SPEC-000의 U 시험과 같은 방식)."""
import json
import math
import os
import sys
import unittest

LEARNING = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, LEARNING)

import export_cyclo  # noqa: E402
import make_synthetic_dataset as synth  # noqa: E402
import make_towel300_dataset as towel300  # noqa: E402
from omx_lerobot import (  # noqa: E402
    DOF,
    DUAL_JOINTS,
    JOINTS,
    PRESETS,
    check_feature_names,
    observation_state,
    split_action,
    train_command,
)

import numpy as np  # noqa: E402
import yaml  # noqa: E402

REPO = os.path.dirname(LEARNING)


class FeatureOrder(unittest.TestCase):

    def test_names_match_dual_joints(self):
        check_feature_names(list(DUAL_JOINTS), 'action')
        check_feature_names(list(JOINTS) * 2, 'action')

    def test_wrong_order_rejected(self):
        names = list(DUAL_JOINTS)
        names[0], names[6] = names[6], names[0]  # 왼팔·오른팔 1번 관절이 뒤바뀜
        with self.assertRaises(ValueError):
            check_feature_names(names, 'action')
        with self.assertRaises(ValueError):
            check_feature_names(list(DUAL_JOINTS)[:6], 'observation.state')

    def test_observation_state_orders_by_name(self):
        lnames = ['gripper_joint_1', 'joint5', 'joint4', 'joint3', 'joint2', 'joint1']
        rnames = [f'right_{j}' for j in JOINTS]
        state = observation_state((lnames, [6, 5, 4, 3, 2, 1]), (rnames, [7, 8, 9, 10, 11, 12]))
        self.assertEqual(state, [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12])

    def test_split_action(self):
        arms = split_action(list(range(12)))
        self.assertEqual(arms['left'], [0, 1, 2, 3, 4, 5])
        self.assertEqual(arms['right'], [6, 7, 8, 9, 10, 11])
        with self.assertRaises(ValueError):
            split_action([0.0] * 11)
        bad = [0.0] * 12
        bad[7] = math.nan
        with self.assertRaises(ValueError):
            split_action(bad)


class TrainCommand(unittest.TestCase):

    def test_act_uses_type_and_chunk(self):
        cmd = train_command('act', '/data/ds', '/out/act_t1')
        self.assertIn('--policy.type=act', cmd)
        self.assertIn('--policy.chunk_size=50', cmd)
        self.assertIn('--job_name=act_t1', cmd)
        self.assertNotIn('--policy.path=lerobot/smolvla_base', cmd)

    def test_smolvla_starts_from_pretrained(self):
        cmd = train_command('smolvla', '/data/ds', '/out/vla', steps=10, batch_size=2, extra=['--x=1'])
        self.assertIn('--policy.path=lerobot/smolvla_base', cmd)
        self.assertIn('--steps=10', cmd)
        self.assertIn('--batch_size=2', cmd)
        self.assertEqual(cmd[-1], '--x=1')

    def test_unknown_policy(self):
        with self.assertRaises(ValueError):
            train_command('nope', 'a', 'b')
        self.assertIn('act', PRESETS)


class ExportCyclo(unittest.TestCase):
    PRE = {'steps': [
        {'registry_name': 'rename_observations_processor',
         'config': {'rename_map': {'observation.images.top': 'observation.images.camera1',
                                   'observation.images.side': 'observation.images.camera2'}}},
        {'registry_name': 'normalizer_processor', 'config': {'features': {
            'observation.state': {'type': 'STATE', 'shape': [6]},
            'observation.images.camera1': {}, 'observation.images.camera2': {}, 'observation.images.camera3': {}}}},
    ]}

    def test_plan_inverts_rename_map(self):
        plan = export_cyclo.rename_plan(self.PRE)
        self.assertEqual(plan, {'observation.images.camera1': 'observation.images.top',
                                'observation.images.camera2': 'observation.images.side'})

    def test_unused_cameras_dropped(self):
        plan = export_cyclo.rename_plan(self.PRE)
        feats = export_cyclo.convert_features(self.PRE['steps'][1]['config']['features'], plan)
        self.assertEqual(sorted(feats), ['observation.images.side', 'observation.images.top', 'observation.state'])

    def test_check_rejects_unmatched_or_empty_camera(self):
        ok = {'input_features': {'observation.images.top': {}}, 'output_features': {'action': {'shape': [DOF]}}}
        export_cyclo.check_exported(ok)
        with self.assertRaises(SystemExit):
            export_cyclo.check_exported({'input_features': {'observation.images.camera1': {}}})
        with self.assertRaises(SystemExit):
            export_cyclo.check_exported({**ok, 'empty_cameras': 1})
        with self.assertRaises(SystemExit):
            export_cyclo.check_exported({**ok, 'output_features': {'action': {'shape': [6]}}})


class SyntheticDemos(unittest.TestCase):
    """시험용 시연이 정책 명령 관문의 관절 범위(configs/dual_arm.example.yaml) 안에 있는지 본다."""

    def test_rollouts_reachable_and_within_gate_limits(self):
        with open(os.path.join(REPO, 'configs', 'dual_arm.example.yaml'), encoding='utf-8') as f:
            limits = yaml.safe_load(f)['limits']
        rng = np.random.default_rng(0)
        for task in ('T1', 'T2'):
            for _ in range(5):
                frames, _ = synth.rollout(task, rng)
                for f in frames:
                    for arm in ('left', 'right'):
                        q = synth.ik(arm, *f[arm])
                        for joint, v in zip(JOINTS, q):
                            lo, hi = limits[joint]
                            self.assertTrue(lo <= v <= hi, f'{task} {arm} {joint}={v:.3f} 범위 [{lo}, {hi}] 밖')

    def test_half_fold_moves_far_edge_to_near_edge(self):
        frames, info = synth.rollout('T1', np.random.default_rng(1))
        towel = synth.Towel(info['cx'], info['cy'])
        for f in frames:
            towel.step(f)
        self.assertLess(abs(towel.far - towel.near), 20)

    def test_tasks_text_is_stable(self):
        # 지시문이 바뀌면 학습한 VLA와 녹화한 데이터의 언어 입력이 어긋난다.
        from omx_lerobot import TASKS
        self.assertEqual(json.dumps(TASKS, sort_keys=True), json.dumps({
            'T1': 'fold the towel in half with both arms',
            'T2': 'fold the towel in half with both arms, then fold it in thirds'}, sort_keys=True))


class Towel300Demos(unittest.TestCase):
    """300 x 300 수건 시험용 시연: 관문 범위, 관절 속도, 두 팔 간격, 접힌 결과."""

    @classmethod
    def setUpClass(cls):
        with open(os.path.join(REPO, 'configs', 'dual_arm.example.yaml'), encoding='utf-8') as f:
            cls.gate = yaml.safe_load(f)
        rng = np.random.default_rng(0)
        cls.eps = [(task, *towel300.episode(task, rng)) for task in ('T1', 'T2', 'T2')]

    def test_within_gate_limits_and_speed(self):
        limits, step = self.gate['limits'], self.gate['max_step']
        for task, cmds, _, _, _ in self.eps:
            speed = np.abs(np.diff(cmds, axis=0)).max(0) * towel300.FPS
            for j in range(12):
                joint = JOINTS[j % 6]
                lo, hi = limits[joint]
                self.assertTrue(lo <= cmds[:, j].min() and cmds[:, j].max() <= hi, f'{task} {j} {joint} 범위 밖')
                # 관문 max_step은 100 Hz 한 스텝 상한이다. 초당으로 바꿔 비교한다.
                self.assertLessEqual(speed[j], step[joint] * 100, f'{task} {j} {joint} {speed[j]:.2f} rad/s')

    def test_arms_keep_guard_clearance(self):
        from omx_collision_guard.distance import clearance
        lay = towel300.LAYOUT
        for task, cmds, _, seg, _ in self.eps:
            q = cmds.astype(float)
            gaps = [clearance(lay.arms['L'], q[i:i + 1, :6], lay.arms['R'], q[i:i + 1, 6:])[0] * 1000
                    for i in range(0, len(q), 2)]
            self.assertGreater(min(gaps), 20.0, f'{task} 두 팔 간격 {min(gaps):.1f} mm')

    def test_no_own_base_contact_with_real_gripper(self):
        from towel_layout import base_gap
        for task, cmds, _, seg, _ in self.eps:
            for i in range(0, len(cmds), 3):
                for o in (0, 6):
                    q = [float(v) for v in cmds[i, o:o + 6]]
                    self.assertGreaterEqual(base_gap(q), 0, f'{task} {seg[i]} {o} 자기 베이스 충돌')

    def test_towel_ends_folded(self):
        for task, _, frames, seg, info in self.eps:
            t = towel300.Towel(info['cx0'], info['n0'], info['cx'], info['n1'])
            for f, name in zip(frames, seg):
                t.step(f, name)
            self.assertLess(abs(t.e - t.n), 10)                       # 먼 변이 가까운 변 위에
            self.assertAlmostEqual(t.crease() - t.n, towel300.TOWEL / 2, delta=10)
            self.assertLess(abs(t.L0 + t.R0) / 2, 5)                   # 당긴 뒤 가운데
            if task == 'T2':
                self.assertAlmostEqual(t.xl - t.L0, 2 * towel300.TOWEL / 3, delta=10)
                self.assertAlmostEqual(t.R0 - t.xr, 2 * towel300.TOWEL / 3, delta=10)


if __name__ == '__main__':
    unittest.main()
