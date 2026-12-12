import math
import os
import sys
import tempfile
import unittest

import yaml

SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, SCRIPTS)

from dual_arm import JOINTS, prefixed_joints  # noqa: E402
from policy_gate import (  # noqa: E402
    INFERENCE_COMMAND_SERVICE,
    INFERENCE_STOP_COMMAND,
    LeftApproach,
    PolicyGate,
    load_config,
    smooth_step,
    split_step,
    trial_summary,
)

JOINT_LIMITS = {
    'joint1': (-1.57, 1.57),
    'joint2': (-1.87, 1.66),
    'joint3': (-1.57, 1.68),
    'joint4': (-1.75, 1.75),
    'joint5': (-1.57, 1.57),
    'gripper_joint_1': (-0.01, 0.02),
}

MAX_STEP = {
    'joint1': 0.10,
    'joint2': 0.10,
    'joint3': 0.10,
    'joint4': 0.12,
    'joint5': 0.15,
    'gripper_joint_1': 0.005,
}


def make_gate(output_prefixed=False, left_approach=None):
    return PolicyGate(
        joint_limits=JOINT_LIMITS,
        max_step=MAX_STEP,
        state_timeout_s=0.5,
        image_timeout_s=0.5,
        monitor_timeout_s=3.0,
        output_prefixed=output_prefixed,
        left_approach=left_approach,
    )


def feed_ready(gate, now, left_pose=None, right_pose=None):
    left = list(left_pose if left_pose is not None else [0.0, -0.5, 0.5, 0.4, 0.0, 0.0])
    right = list(right_pose if right_pose is not None else [0.0, -0.5, 0.5, 0.4, 0.0, 0.0])
    assert gate.update_joint_state('left', JOINTS, left, now)
    assert gate.update_joint_state('right', JOINTS, right, now)
    gate.update_image('top', now)
    gate.update_image('side', now)
    gate.update_motor_status(now, ok=True)


class PolicyGateTest(unittest.TestCase):

    def test_left_opening_boost_stops_at_first_closing_command(self):
        start = (0.0, -0.5, 0.5, 0.4, 0.0, 0.014)
        gate = make_gate(left_approach=LeftApproach(start, 0.03, 1.5))
        gate.start_trial(0.0)
        feed_ready(gate, 0.0, start, start)
        right = (JOINTS, [*start[:5], 0.010])

        def send(now, opening):
            left = (JOINTS, [*start[:5], opening])
            result = gate.submit_step(left, right, now)
            self.assertTrue(result.accepted)
            self.assertEqual(result.targets['left'][1][:5], list(start[:5]))
            self.assertAlmostEqual(result.targets['right'][1][5], 0.010)
            return result.targets['left'][1][5]

        self.assertAlmostEqual(send(0.01, 0.008), 0.012)
        self.assertAlmostEqual(send(0.02, 0.010), 0.014)
        self.assertAlmostEqual(send(0.03, -0.005), 0.009)
        self.assertAlmostEqual(send(0.04, -0.005), 0.004)
        self.assertAlmostEqual(send(0.05, -0.005), -0.001)
        self.assertAlmostEqual(send(0.06, -0.005), -0.005)
        self.assertAlmostEqual(send(0.07, 0.008), 0.0)
        self.assertAlmostEqual(send(0.08, 0.008), 0.005)
        self.assertAlmostEqual(send(0.09, 0.008), 0.008)

        gate.start_trial(1.0)
        feed_ready(gate, 1.0, start, start)
        self.assertAlmostEqual(send(1.01, 0.008), 0.012)

    def test_left_opening_boost_requires_start_with_gripper_open(self):
        start = (0.0, -0.5, 0.5, 0.4, 0.0, 0.014)
        approach = LeftApproach(start, 0.03, 1.5)
        for measured, opening in (((0.1, *start[1:]), 0.010), ((*start[:5], 0.0), 0.004)):
            with self.subTest(measured=measured):
                gate = make_gate(left_approach=approach)
                gate.start_trial(0.0)
                feed_ready(gate, 0.0, measured, start)
                left = (JOINTS, [*measured[:5], opening])
                result = gate.submit_step(left, (JOINTS, start), 0.01)
                self.assertTrue(result.accepted)
                self.assertAlmostEqual(result.targets['left'][1][5], opening)

    def test_tc_dua_007_01_step_validation_and_limits(self):
        """TC-DUA-007-01: reject out-of-range, non-finite, or missing-arm steps without output."""
        # Undecided parameters must not have fabricated defaults.
        with self.assertRaises(TypeError):
            PolicyGate()

        gate = make_gate()
        gate.start_trial(0.0)
        feed_ready(gate, 0.0)

        valid_left = (JOINTS, [0.05, -0.45, 0.55, 0.45, 0.0, 0.005])
        valid_right = (JOINTS, [-0.05, -0.45, 0.55, 0.45, 0.0, 0.005])

        # Normal combined 12-DOF split and acceptance
        l_split, r_split = split_step(
            list(prefixed_joints('left')) + list(prefixed_joints('right')),
            valid_left[1] + valid_right[1],
        )
        ok_decision = gate.submit_step(l_split, r_split, 0.1)
        self.assertTrue(ok_decision.accepted)
        self.assertEqual(set(ok_decision.targets), {'left', 'right'})

        # Upper bound exceeded on arm joint (right joint2 > 1.66) — checked before clamping
        bad_upper = (JOINTS, [-0.05, 1.70, 0.55, 0.45, 0.0, 0.005])
        res = gate.submit_step(valid_left, bad_upper, 0.12)
        self.assertFalse(res.accepted)
        self.assertIsNone(res.targets)
        self.assertIsNone(res.stop_action)

        # Lower bound exceeded on gripper (left gripper_joint_1 < -0.01)
        bad_gripper_low = (JOINTS, [0.05, -0.45, 0.55, 0.45, 0.0, -0.02])
        res = gate.submit_step(bad_gripper_low, valid_right, 0.14)
        self.assertFalse(res.accepted)
        self.assertIsNone(res.targets)

        # Upper bound exceeded on gripper (right gripper_joint_1 > 0.02)
        bad_gripper_high = (JOINTS, [-0.05, -0.45, 0.55, 0.45, 0.0, 0.03])
        res = gate.submit_step(valid_left, bad_gripper_high, 0.16)
        self.assertFalse(res.accepted)
        self.assertIsNone(res.targets)

        # Non-finite values on either arm
        for bad_num in (math.nan, math.inf, -math.inf):
            with self.subTest(bad_num=bad_num):
                bad_pos = list(valid_left[1])
                bad_pos[2] = bad_num
                res = gate.submit_step((JOINTS, bad_pos), valid_right, 0.18)
                self.assertFalse(res.accepted)
                self.assertIsNone(res.targets)

        # Missing one arm bundle (all-or-nothing: neither arm receives output)
        for pair in ((valid_left, None), (None, valid_right)):
            with self.subTest(pair=pair):
                res = gate.submit_step(pair[0], pair[1], 0.2)
                self.assertFalse(res.accepted)
                self.assertIsNone(res.targets)

    def test_tc_dua_008_01_step_limit_and_new_trial_reference(self):
        """TC-DUA-008-01: clamp step deltas per joint and reset reference on a new trial."""
        gate = make_gate()
        gate.start_trial(0.0)
        start_left = [0.0, -0.5, 0.5, 0.4, 0.0, 0.0]
        start_right = [0.0, -0.5, 0.5, 0.4, 0.0, 0.0]
        feed_ready(gate, 0.0, start_left, start_right)

        # Large positive jump on left, large negative jump on right (all within JOINT_LIMITS)
        target_left = [1.0, 1.0, 1.5, 1.4, 1.0, 0.02]
        target_right = [-1.0, -1.5, -1.0, -1.0, -1.0, -0.01]

        d1 = gate.submit_step((JOINTS, target_left), (JOINTS, target_right), 0.1)
        self.assertTrue(d1.accepted)
        out_l1 = d1.targets['left'][1]
        out_r1 = d1.targets['right'][1]
        for idx, joint in enumerate(JOINTS):
            self.assertAlmostEqual(out_l1[idx] - start_left[idx], MAX_STEP[joint], places=12)
            self.assertAlmostEqual(out_r1[idx] - start_right[idx], -MAX_STEP[joint], places=12)

        # Even if measured pose lags behind, step 2 clamps relative to step 1's accepted target
        feed_ready(gate, 0.2, start_left, start_right)
        d2 = gate.submit_step((JOINTS, target_left), (JOINTS, target_right), 0.2)
        self.assertTrue(d2.accepted)
        out_l2 = d2.targets['left'][1]
        out_r2 = d2.targets['right'][1]
        for idx, joint in enumerate(JOINTS):
            self.assertAlmostEqual(out_l2[idx] - out_l1[idx], MAX_STEP[joint], places=12)
            self.assertAlmostEqual(out_r2[idx] - out_r1[idx], -MAX_STEP[joint], places=12)

        # New trial must start from its newly received current pose, not previous trial's target
        gate.start_trial(10.0)
        new_left = [0.5, -0.2, 0.3, -0.1, 0.2, 0.01]
        new_right = [-0.5, -0.2, 0.3, -0.1, -0.2, 0.01]
        feed_ready(gate, 10.1, new_left, new_right)
        d3 = gate.submit_step((JOINTS, target_left), (JOINTS, target_right), 10.2)
        self.assertTrue(d3.accepted)
        out_l3 = d3.targets['left'][1]
        out_r3 = d3.targets['right'][1]
        for idx, joint in enumerate(JOINTS):
            self.assertLessEqual(abs(out_l3[idx] - new_left[idx]), MAX_STEP[joint] + 1e-12)
            self.assertLessEqual(abs(out_r3[idx] - new_right[idx]), MAX_STEP[joint] + 1e-12)
        self.assertAlmostEqual(out_l3[0], new_left[0] + MAX_STEP['joint1'], places=12)
        self.assertAlmostEqual(out_r3[0], new_right[0] - MAX_STEP['joint1'], places=12)

    def test_tc_dua_009_01_stop_conditions_and_reject_only(self):
        """TC-DUA-009-01: stop both arms on hold/stop/motor/stale conditions; reject-only continues."""
        valid_step = ((JOINTS, [0.0, -0.5, 0.5, 0.4, 0.0, 0.0]), (JOINTS, [0.0, -0.5, 0.5, 0.4, 0.0, 0.0]))

        # Must not emit before initial valid state, both images, and normal motor status
        gate = make_gate()
        gate.start_trial(0.0)
        gate.update_joint_state('left', JOINTS, [0.0] * 6, 0.05)
        gate.update_image('top', 0.05)
        gate.update_motor_status(0.05, ok=True)
        pre = gate.submit_step(*valid_step, 0.1)
        self.assertFalse(pre.accepted)
        self.assertIsNone(pre.stop_action)

        # Reject-only collision guard event does NOT stop the trial, but records the event
        feed_ready(gate, 0.2)
        reject_payload = '{"time": 0.25, "arms": ["left"], "kind": "reject", "reason": "too close"}'
        self.assertIsNone(gate.on_guard_event(reject_payload, 0.25))
        self.assertFalse(gate.stopped)
        self.assertEqual(len(gate.trial_events), 1)
        self.assertEqual(gate.trial_events[0]['kind'], 'reject')
        self.assertTrue(gate.submit_step(*valid_step, 0.3).accepted)

        # Each stop trigger independently halts both arms
        scenarios = (
            'guard_hold',
            'guard_stop',
            'motor_alarm_topic',
            'motor_status_alarm',
            'motor_status_stale',
            'left_state_stale',
            'side_image_stale',
        )
        for scenario in scenarios:
            with self.subTest(scenario=scenario):
                g = make_gate()
                g.start_trial(0.0)
                feed_ready(g, 0.1)
                self.assertTrue(g.submit_step(*valid_step, 0.15).accepted)

                if scenario == 'guard_hold':
                    stop = g.on_guard_event(
                        '{"time": 0.2, "arms": ["left"], "kind": "hold", "reason": "would hit"}',
                        0.2,
                    )
                    self.assertIsNotNone(stop)
                elif scenario == 'guard_stop':
                    stop = g.on_guard_event(
                        '{"time": 0.2, "arms": ["left", "right"], "kind": "stop", "reason": "closing"}',
                        0.2,
                    )
                    self.assertIsNotNone(stop)
                elif scenario == 'motor_alarm_topic':
                    stop = g.on_motor_alarm('{"reason": "overheat"}', 0.2)
                    self.assertIsNotNone(stop)
                elif scenario == 'motor_status_alarm':
                    stop = g.update_motor_status_json('{"alarm_active": true, "reason": "hw_error"}', 0.2)
                    self.assertIsNotNone(stop)
                elif scenario == 'motor_status_stale':
                    g.update_joint_state('left', JOINTS, [0.0] * 6, 3.0)
                    g.update_joint_state('right', JOINTS, [0.0] * 6, 3.0)
                    g.update_image('top', 3.0)
                    g.update_image('side', 3.0)
                    res = g.submit_step(*valid_step, 3.1)
                    self.assertFalse(res.accepted)
                    self.assertIsNotNone(res.stop_action)
                elif scenario == 'left_state_stale':
                    g.update_joint_state('right', JOINTS, [0.0] * 6, 0.55)
                    g.update_image('top', 0.55)
                    g.update_image('side', 0.55)
                    g.update_motor_status(0.55, ok=True)
                    res = g.submit_step(*valid_step, 0.6)
                    self.assertFalse(res.accepted)
                    self.assertIsNotNone(res.stop_action)
                elif scenario == 'side_image_stale':
                    g.update_joint_state('left', JOINTS, [0.0] * 6, 0.55)
                    g.update_joint_state('right', JOINTS, [0.0] * 6, 0.55)
                    g.update_image('top', 0.55)
                    g.update_motor_status(0.55, ok=True)
                    res = g.submit_step(*valid_step, 0.6)
                    self.assertFalse(res.accepted)
                    self.assertIsNotNone(res.stop_action)

                self.assertTrue(g.stopped)
                self.assertTrue(g.trial_failed)
                late = g.submit_step(*valid_step, 4.0)
                self.assertFalse(late.accepted)
                self.assertIsNone(late.targets)

    def test_req_dua_010_stop_clears_queue_holds_gripper_and_requires_confirmations(self):
        """REQ-DUA-010: drop queued steps, emit STOP + 6-joint holds, block late targets & unconfirmed restart."""
        gate = make_gate(output_prefixed=True)
        gate.start_trial(0.0)
        pose_l = [0.1, -0.4, 0.4, 0.3, 0.0, 0.015]
        pose_r = [-0.1, -0.4, 0.4, 0.3, 0.0, 0.012]
        feed_ready(gate, 0.0, pose_l, pose_r)

        step = ((JOINTS, pose_l), (JOINTS, pose_r))
        self.assertTrue(gate.enqueue_step(*step))
        self.assertTrue(gate.enqueue_step(*step))
        self.assertEqual(gate.pending_count, 2)

        stop = gate.on_motor_alarm('{"reason": "overheat"}', 0.1)
        self.assertIsNotNone(stop)
        self.assertTrue(stop.request_stop_service)
        self.assertEqual(stop.service_name, INFERENCE_COMMAND_SERVICE)
        self.assertEqual(stop.command, 'STOP')
        self.assertEqual(stop.command_code, INFERENCE_STOP_COMMAND)
        self.assertEqual(stop.dropped_steps, 2)
        self.assertEqual(gate.pending_count, 0)

        # Hold targets include all 6 joints including gripper_joint_1
        self.assertEqual(stop.hold_targets['left'], (prefixed_joints('left'), pose_l))
        self.assertEqual(stop.hold_targets['right'], (prefixed_joints('right'), pose_r))

        # Clearing motor alarm does not auto-resume a failed trial
        self.assertIsNone(gate.update_motor_status(0.2, ok=True))
        self.assertTrue(gate.stopped)
        self.assertFalse(gate.enqueue_step(*step))
        self.assertFalse(gate.submit_step(*step, 0.25).accepted)

        # Cannot start next trial until STOP service AND both arm stops are confirmed
        gate.record_stop_service_result(True)
        gate.record_arm_stop_result('left', True)
        gate.record_arm_stop_result('right', False, 'still moving')
        self.assertFalse(gate.stop_confirmed())
        self.assertEqual(len(gate.unconfirmed_reasons()), 1)
        with self.assertRaises(RuntimeError):
            gate.start_trial(1.0)

        gate.record_arm_stop_result('right', True)
        self.assertTrue(gate.stop_confirmed())
        gate.start_trial(1.0)
        self.assertFalse(gate.stopped)


class TrialSummaryTest(unittest.TestCase):
    def test_no_trial_yet(self):
        self.assertEqual(trial_summary(None, None), {})

    def test_running_and_finished(self):
        record = {'trial': 1, 'accepted': 3, 'rejected': 2, 'reject_reasons': {'left joint2': 2},
                  'late_messages': 0, 'guard_events': []}
        s = trial_summary(record, 'left joint2: 범위 밖')
        self.assertEqual((s['trial_running'], s['accepted'], s['rejected'], s['last_reject']),
                         (True, 3, 2, 'left joint2: 범위 밖'))
        record.update(result='stopped', stop_reason='alarm')
        s = trial_summary(record, None)
        self.assertEqual((s['trial_running'], s['result'], s['stop_reason']), (False, 'stopped', 'alarm'))
        s['reject_reasons']['x'] = 1
        self.assertNotIn('x', record['reject_reasons'])


class SmoothStepTest(unittest.TestCase):

    def test_smooth_step_filters_arms_leaves_gripper_and_scales_with_dt(self):
        ref = {'left': [0.0, -0.5, 0.5, 0.4, 0.0, 0.1], 'right': [0.0, -0.5, 0.5, 0.4, 0.0, 0.2]}
        tgt = {'left': [0.4, -0.1, 0.9, 0.8, 0.3, -0.01], 'right': [-0.4, -0.1, 0.9, 0.8, -0.3, 0.02]}
        s_fast = smooth_step(tgt, ref, dt=0.01, arm_cutoff_hz=4.0)
        s_slow = smooth_step(tgt, ref, dt=0.05, arm_cutoff_hz=4.0)

        self.assertEqual(s_fast['left'][5], -0.01)
        self.assertEqual(s_fast['right'][5], 0.02)
        for i in range(5):
            self.assertGreater(abs(s_slow['left'][i] - ref['left'][i]), abs(s_fast['left'][i] - ref['left'][i]))
            self.assertLess(abs(s_fast['left'][i] - ref['left'][i]), abs(tgt['left'][i] - ref['left'][i]))

        # 100 Hz 5회와 20 Hz 1회(총 0.05 s)의 응답이 비슷한 크기다(주기 독립성)
        cur = dict(ref)
        for _ in range(5):
            cur = smooth_step(tgt, cur, dt=0.01, arm_cutoff_hz=2.0)
        s_slow2 = smooth_step(tgt, ref, dt=0.05, arm_cutoff_hz=2.0)
        self.assertAlmostEqual(cur['left'][0], s_slow2['left'][0], delta=0.04)

    def test_policy_gate_smoothing_reduces_acc_and_keeps_validation_and_max_step(self):
        base = [0.0, -0.5, 0.5, 0.4, 0.0, 0.01]
        g_raw = PolicyGate(joint_limits=JOINT_LIMITS, max_step=MAX_STEP,
                           state_timeout_s=0.5, image_timeout_s=0.5, monitor_timeout_s=3.0)
        g_sm = PolicyGate(joint_limits=JOINT_LIMITS, max_step=MAX_STEP,
                          state_timeout_s=0.5, image_timeout_s=0.5, monitor_timeout_s=3.0, arm_cutoff_hz=3.0)
        for g in (g_raw, g_sm):
            g.start_trial(0.0)
            feed_ready(g, 0.0, base, base)

        # 한계 바깥 목표는 평활화 전에 거부된다
        bad = (JOINTS, [2.0, -0.5, 0.5, 0.4, 0.0, 0.01])
        self.assertFalse(g_sm.submit_step(bad, (JOINTS, base), 0.01).accepted)

        raw_seq, sm_seq = [], []
        for k in range(1, 30):
            t = k * 0.01
            feed_ready(g_raw, t, base, base)
            feed_ready(g_sm, t, base, base)
            osc = 0.04 if k % 2 else -0.04
            step = (JOINTS, [osc, -0.5, 0.5, 0.4, 0.0, 0.015])
            dr = g_raw.submit_step(step, (JOINTS, base), t)
            ds = g_sm.submit_step(step, (JOINTS, base), t)
            self.assertTrue(dr.accepted and ds.accepted)
            self.assertEqual(ds.targets['left'][1][5], dr.targets['left'][1][5])  # 그리퍼는 필터 전후 동일
            raw_seq.append(dr.targets['left'][1][0])
            sm_seq.append(ds.targets['left'][1][0])

        acc_raw = sum(abs(raw_seq[i + 2] - 2 * raw_seq[i + 1] + raw_seq[i]) for i in range(len(raw_seq) - 2))
        acc_sm = sum(abs(sm_seq[i + 2] - 2 * sm_seq[i + 1] + sm_seq[i]) for i in range(len(sm_seq) - 2))
        self.assertLess(acc_sm, acc_raw * 0.5)

        # 새 시도에서는 필터 시각 기준이 초기화된다
        g_sm.start_trial(10.0)
        self.assertIsNone(g_sm.last_step_time)

    def test_load_config_optional_smooth_section(self):
        example = os.path.join(os.path.dirname(SCRIPTS), 'configs', 'dual_arm.example.yaml')
        base = load_config(example)
        self.assertNotIn('smooth', base)

        with open(example, encoding='utf-8') as f:
            raw = yaml.safe_load(f)
        with tempfile.TemporaryDirectory() as tmp:
            p = os.path.join(tmp, 'dual_arm.yaml')
            raw['smooth'] = {'arm_cutoff_hz': 4.0}
            with open(p, 'w', encoding='utf-8') as f:
                yaml.safe_dump(raw, f)
            loaded = load_config(p)
            self.assertEqual(loaded['smooth'], {'arm_cutoff_hz': 4.0})

            for bad in ({'arm_cutoff_hz': 0.0}, {'arm_cutoff_hz': 4.0, 'extra': 1}, {}):
                raw['smooth'] = bad
                with open(p, 'w', encoding='utf-8') as f:
                    yaml.safe_dump(raw, f)
                with self.assertRaises(ValueError):
                    load_config(p)


if __name__ == '__main__':
    unittest.main()
