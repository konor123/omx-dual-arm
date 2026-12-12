#!/usr/bin/env python3
"""두 팔로워를 충돌 방지 캡슐 거리 검사 뒤 간격이 넓은 순서로 한 팔씩 시작 자세로 되돌린다.

충돌 방지 없이 켠 경우(--no-leader, 기본)에도 실행 전에 두 순서(오른팔 먼저, 왼팔 먼저)의
캡슐 최소 간격을 계산해 25 mm 이상인 순서로만 60 Hz 5차 다항식 궤적을 보낸다.

    python3 scripts/return_start.py --pose start --dry-run
    python3 scripts/return_start.py --pose start --confirm
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from collections.abc import Sequence
from typing import Any

import numpy as np

SCRIPTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SCRIPTS)
for _path in (SCRIPTS, REPO, os.path.join(REPO, 'omx_collision_guard')):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from dual_arm import ARMS, JOINTS, get_pose, load_poses  # noqa: E402
from dual_relay import command_input  # noqa: E402
from omx_collision_guard.distance import clearance  # noqa: E402
from omx_collision_guard.layout import Layout, load as load_layout  # noqa: E402
from omx_collision_guard.model import Arm  # noqa: E402
from policy_gate import DEFAULT_CONFIG, GATE_STATE_TOPIC, POSE_ACTIVE_TOPIC, load_config  # noqa: E402

DEFAULT_POSES = os.path.join(REPO, 'configs', 'poses.yaml')
DEFAULT_GUARD = os.path.join(REPO, 'configs', 'guard.yaml')
DEFAULT_SPACING_M = 0.270
DEFAULT_FPS = 15
STREAM_HZ = 60
MIN_GAP_MM = 25.0
TRACK_RAD = 0.45
STATE_STALE_S = 0.3
HEARTBEAT_S = 0.2
GUARD_EVENTS_TOPIC = '/collision_guard/events'


def quintic(u: float) -> float:
    """양 끝 속도·가속도가 0인 5차 다항식 시간 비율 [0, 1]."""
    x = min(max(float(u), 0.0), 1.0)
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x))


def quintic_plan(
    q_from: Sequence[float],
    q_to: Sequence[float],
    speed: float,
    fps: int = DEFAULT_FPS,
) -> np.ndarray:
    """두 12관절 자세 사이 5차 다항식 궤적 (T, 12). 최대 속도가 speed(rad/s)를 넘지 않는다."""
    q0 = np.asarray(q_from, dtype=np.float64)
    q1 = np.asarray(q_to, dtype=np.float64)
    if q0.shape != (12,) or q1.shape != (12,):
        raise ValueError(f'12관절 자세가 필요합니다: {q0.shape}, {q1.shape}')
    if not (np.isfinite(q0).all() and np.isfinite(q1).all()):
        raise ValueError('유한한 관절 값이 필요합니다.')
    if not math.isfinite(speed) or speed <= 0.0:
        raise ValueError(f'speed는 0보다 커야 합니다: {speed}')
    if fps <= 0:
        raise ValueError(f'fps는 1 이상이어야 합니다: {fps}')

    max_delta = float(np.abs(q1 - q0).max())
    # 10u^3 - 15u^4 + 6u^5 의 최대 기울기는 u=0.5에서 1.875
    dur = max(1.0, max_delta * 1.875 / float(speed))
    n = max(2, math.ceil(dur * fps))
    return np.array([q0 + (q1 - q0) * quintic(i / n) for i in range(n + 1)], dtype=np.float64)


def default_layout(spacing_m: float = DEFAULT_SPACING_M) -> Layout:
    """guard.yaml이 없을 때 실측 축 간격(270 mm) 기준 기본 두 팔 배치."""
    half = float(spacing_m) / 2.0
    arms = {
        'left': Arm('left', (-half, 0.0, 0.0), 90.0),
        'right': Arm('right', (half, 0.0, 0.0), 90.0),
    }
    return Layout(arms, clearance=0.020, stop_clearance=0.010, lookahead=0.15)


def load_guard_layout(guard_file: str | None = None) -> Layout:
    """guard.yaml을 읽고, 파일이 없으면 기본 270 mm 배치를 돌려준다."""
    if guard_file and os.path.isfile(guard_file):
        return load_layout(guard_file, list(ARMS))
    return default_layout()


def min_clearance_mm(plan: np.ndarray, layout: Layout) -> float:
    """궤적 전체에서 두 팔 캡슐 표면 사이의 최소 거리(mm)."""
    q = np.atleast_2d(np.asarray(plan, dtype=np.float64))
    arm_l = layout.arms['left']
    arm_r = layout.arms['right']
    best_m = math.inf
    for i in range(len(q)):
        gap_m = clearance(arm_l, q[i:i + 1, :6], arm_r, q[i:i + 1, 6:12])[0]
        if gap_m < best_m:
            best_m = gap_m
    return float(best_m * 1000.0)


def plan_return(
    current_q12: Sequence[float],
    target_q12: Sequence[float],
    speed: float,
    *,
    min_gap_mm: float = MIN_GAP_MM,
    tolerance_rad: float = 0.035,
    layout: Layout | None = None,
    fps: int = DEFAULT_FPS,
) -> tuple[list[str], float, list[tuple[str, np.ndarray]]]:
    """한 팔씩 목표 자세로 옮기는 순서와 각 팔의 궤적을 만든다.

    이미 허용 오차 안인 팔은 건너뛰고, 두 팔 모두 움직여야 하면 두 순서 중
    최소 캡슐 간격이 더 넓은 쪽을 고른다. 최소 간격이 min_gap_mm 미만이면 ValueError.
    """
    cur = np.asarray(current_q12, dtype=np.float64)
    tgt = np.asarray(target_q12, dtype=np.float64)
    if cur.shape != (12,) or tgt.shape != (12,):
        raise ValueError(f'12관절 자세가 필요합니다: {cur.shape}, {tgt.shape}')
    if layout is None:
        layout = default_layout()

    need_left = float(np.abs(cur[:6] - tgt[:6]).max()) > tolerance_rad
    need_right = float(np.abs(cur[6:12] - tgt[6:12]).max()) > tolerance_rad
    if not need_left and not need_right:
        return [], math.inf, []

    if need_left and not need_right:
        orders: list[tuple[str, ...]] = [('left',)]
    elif need_right and not need_left:
        orders = [('right',)]
    else:
        orders = [('right', 'left'), ('left', 'right')]

    best: tuple[float, list[str], list[tuple[str, np.ndarray]]] | None = None
    for order in orders:
        state = cur.copy()
        phases: list[tuple[str, np.ndarray]] = []
        gaps: list[float] = []
        for arm in order:
            nxt = state.copy()
            sl = slice(0, 6) if arm == 'left' else slice(6, 12)
            nxt[sl] = tgt[sl]
            pl = quintic_plan(state, nxt, speed, fps=fps)
            gaps.append(min_clearance_mm(pl, layout))
            phases.append((arm, pl))
            state = nxt
        worst_gap = min(gaps)
        if best is None or worst_gap > best[0]:
            best = (worst_gap, list(order), phases)

    assert best is not None
    if best[0] < min_gap_mm:
        raise ValueError(
            f'두 순서 모두 두 팔 최소 간격({best[0]:.1f} mm)이 {min_gap_mm:.1f} mm보다 좁습니다. '
            '손으로 팔을 떼어 주세요.'
        )
    return best[1], best[0], best[2]


def gate_ready_for_return(text: str | None) -> tuple[bool, str | None]:
    """/policy_gate/state JSON이 자세 복귀를 시작해도 되는 대기 상태인지 검사한다."""
    if text is None:
        return False, '정책 명령 관문의 상태를 받지 못했습니다'
    try:
        state = json.loads(text)
    except ValueError:
        return False, f'정책 명령 관문의 상태를 읽지 못했습니다: {text}'
    if not isinstance(state, dict):
        return False, '정책 명령 관문의 상태 형식이 올바르지 않습니다'
    if state.get('blocked'):
        return False, f'정책 명령 관문이 정지 미확인으로 막혀 있습니다: {state["blocked"]}'
    if state.get('active') or state.get('stopping'):
        return False, '정책이 아직 실행 중이거나 정지 확인 중입니다'
    return True, None


def arrival_errors(
    end_q6: Sequence[float],
    target_q6: Sequence[float],
    arm_tol_rad: float,
    gripper_tol_rad: float,
) -> list[tuple[str, float]]:
    """도착 판정에서 허용 오차를 넘긴 (관절 이름, 오차 rad) 목록을 돌려준다."""
    out = []
    for idx, (joint, cur, tgt) in enumerate(zip(JOINTS, end_q6, target_q6)):
        tol = gripper_tol_rad if idx == 5 else arm_tol_rad
        diff = float(cur) - float(tgt)
        if abs(diff) > tol:
            out.append((joint, diff))
    return out


class _ReturnRunner:  # pragma: no cover - needs ROS

    def __init__(self, node, state_timeout_s: float) -> None:
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        self.node = node
        self.String = String
        self.JT = JointTrajectory
        self.JTP = JointTrajectoryPoint
        self.state_timeout_s = max(float(state_timeout_s), STATE_STALE_S)
        self.q: dict[str, np.ndarray | None] = {arm: None for arm in ARMS}
        self.qt: dict[str, float] = {arm: 0.0 for arm in ARMS}
        self.gate_state: str | None = None
        self.events: list[tuple[float, str]] = []
        self.out = {arm: node.create_publisher(JointTrajectory, command_input(arm), 10) for arm in ARMS}
        self.active_pub = node.create_publisher(String, POSE_ACTIVE_TOPIC, 10)
        for arm in ARMS:
            node.create_subscription(JointState, f'/{arm}/joint_states', lambda m, a=arm: self.on_state(a, m), 20)
        node.create_subscription(String, GATE_STATE_TOPIC, lambda m: setattr(self, 'gate_state', m.data), 10)
        node.create_subscription(String, GUARD_EVENTS_TOPIC,
                                 lambda m: self.events.append((time.monotonic(), m.data)), 50)
        node.create_timer(HEARTBEAT_S, self.heartbeat)
        self.heartbeat()

    def heartbeat(self) -> None:
        self.active_pub.publish(self.String(data=json.dumps({'node': self.node.get_name()})))

    def on_state(self, arm: str, msg) -> None:
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(j in idx for j in JOINTS):
            self.q[arm] = np.array([float(msg.position[idx[j]]) for j in JOINTS], dtype=np.float64)
            self.qt[arm] = time.monotonic()

    def spin(self, seconds: float, until=None) -> bool:
        import rclpy

        end = time.monotonic() + seconds
        while True:
            rclpy.spin_once(self.node, timeout_sec=0.005)
            if until is not None and until():
                return True
            if time.monotonic() >= end:
                return until is not None and until()

    def state12(self) -> np.ndarray:
        now = time.monotonic()
        for arm in ARMS:
            if self.q[arm] is None or now - self.qt[arm] > self.state_timeout_s:
                raise RuntimeError(f'{arm} 팔로워의 새 관절 상태가 없습니다')
        return np.r_[self.q['left'], self.q['right']]

    def send(self, q12: np.ndarray) -> None:
        self.heartbeat()
        for i, arm in enumerate(ARMS):
            msg = self.JT(joint_names=list(JOINTS))
            msg.points = [self.JTP(positions=[float(v) for v in q12[6 * i:6 * i + 6]])]
            self.out[arm].publish(msg)

    def hold(self) -> None:
        try:
            self.send(self.state12())
        except RuntimeError:
            pass

    def stream_plan(self, plan: np.ndarray, *, gate_watched: bool, fps: int = DEFAULT_FPS) -> str | None:
        self.spin(0.1)
        cur = self.state12()
        arm_cols = [0, 1, 2, 3, 4, 6, 7, 8, 9, 10]
        if float(np.abs(cur[arm_cols] - plan[0][arm_cols]).max()) > 0.12:
            return '현재 자세가 계획의 첫 자세에서 0.12 rad 넘게 떨어져 있습니다'
        t0 = time.monotonic()
        ev0 = len(self.events)
        far = 0.0
        T = len(plan)
        while True:
            t = time.monotonic() - t0
            k = t * fps
            i0 = min(int(k), T - 1)
            a = min(1.0, k - int(k)) if i0 < T - 1 else 0.0
            q = plan[i0] * (1.0 - a) + plan[min(i0 + 1, T - 1)] * a
            self.send(q)
            self.spin(0.0)
            if gate_watched and self.gate_state is not None:
                ok, reason = gate_ready_for_return(self.gate_state)
                if not ok:
                    self.hold()
                    return reason
            try:
                st = self.state12()
            except RuntimeError as exc:
                self.hold()
                return str(exc)
            for _, text in self.events[ev0:]:
                try:
                    ev = json.loads(text)
                except ValueError:
                    continue
                if ev.get('kind') in ('hold', 'stop', 'reject'):
                    self.hold()
                    return f'충돌 방지 {ev.get("kind")}: {ev.get("reason")}'
            err = float(np.abs(st[arm_cols] - q[arm_cols]).max())
            far = far + 1.0 / STREAM_HZ if err > TRACK_RAD else 0.0
            if far > 0.6:
                self.hold()
                return f'팔이 목표를 따라가지 못합니다({math.degrees(err):.0f}°)'
            if k >= T - 1 + 0.4 * fps:
                return None
            time.sleep(max(0.0, 1.0 / STREAM_HZ - (time.monotonic() - t0 - t)))


def main(argv: Sequence[str] | None = None) -> int:  # pragma: no cover - needs ROS
    import rclpy
    from omx_collision_guard.joint1 import REASONS, check as check_joint1
    from pose import command_sources, confirmed, gate_running

    args_in = rclpy.utilities.remove_ros_args(sys.argv if argv is None else ['return_start', *argv])[1:]
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--pose', default='start')
    ap.add_argument('--poses-file', default=DEFAULT_POSES)
    ap.add_argument('--config', default=DEFAULT_CONFIG)
    ap.add_argument('--guard-file', default=DEFAULT_GUARD)
    ap.add_argument('--min-gap-mm', type=float, default=MIN_GAP_MM)
    ap.add_argument('--wait-gate-s', type=float, default=5.0)
    ap.add_argument('--confirm', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args(args_in)

    try:
        poses = load_poses(a.poses_file, require_standard=False)
        target_map = get_pose(poses, a.pose, radians=True)
        config = load_config(a.config)
        layout = load_guard_layout(a.guard_file)
    except ValueError as error:
        print(f'복귀 준비 실패: {error}', file=sys.stderr)
        return 1

    target_q12 = np.array(target_map['left'] + target_map['right'], dtype=np.float64)
    speed = min(float(config['pose']['speed']), 0.4)
    tolerance = math.radians(float(config['pose']['tolerance_deg']))

    rclpy.init(args=sys.argv if argv is None else None)
    node = rclpy.create_node('omx_return_start')
    runner = _ReturnRunner(node, config['timeouts']['state_s'])
    rc = 1
    try:
        runner.spin(5.0, lambda: all(runner.q[arm] is not None for arm in ARMS))
        try:
            cur = runner.state12()
        except RuntimeError as error:
            print(f'복귀 실패: {error}', file=sys.stderr)
            return 1

        for arm in ARMS:
            sources = command_sources(
                [i.node_name for i in node.get_publishers_info_by_topic(command_input(arm))],
                node.get_name(),
            )
            if sources:
                print(
                    f'{command_input(arm)} 에 다른 명령이 들어옵니다({", ".join(sources)}). '
                    '리더나 다른 자세 명령을 멈춘 뒤 다시 실행하세요.',
                    file=sys.stderr,
                )
                return 1

        gate_watched = gate_running(node)
        if gate_watched:
            runner.spin(
                max(0.0, float(a.wait_gate_s)),
                lambda: runner.gate_state is not None and gate_ready_for_return(runner.gate_state)[0],
            )
            ok, reason = gate_ready_for_return(runner.gate_state)
            if not ok:
                print(f'정책 명령 관문이 대기 상태가 아니라 복귀하지 않습니다: {reason}', file=sys.stderr)
                return 1

        for idx, arm in ((0, 'left'), (6, 'right')):
            reason = check_joint1(float(cur[idx]))
            if reason:
                print(
                    f'{arm} 팔로워 1번 관절 검사 실패({math.degrees(cur[idx]):.1f}°): {REASONS[reason]}',
                    file=sys.stderr,
                )
                return 1

        try:
            order, gap_mm, phases = plan_return(
                cur, target_q12, speed,
                min_gap_mm=a.min_gap_mm, tolerance_rad=tolerance, layout=layout,
            )
        except ValueError as error:
            print(f'복귀 계획 실패: {error}', file=sys.stderr)
            return 1

        if not phases:
            print(f'두 팔로워가 이미 {a.pose} 자세에 있습니다.')
            rc = 0
            return 0

        print(f'복귀 계획: 순서 {" -> ".join(order)}, 두 팔 최소 간격 {gap_mm:.1f} mm', flush=True)
        if a.dry_run:
            print('--dry-run: 팔을 움직이지 않습니다.')
            rc = 0
            return 0

        if a.confirm:
            print(f'두 팔로워가 {a.pose} 자세로 한 팔씩 복귀합니다. 팔로워 주변을 비우세요.')
            print('계속하려면 60초 안에 Enter, 그만두려면 Ctrl + C', flush=True)
            if not confirmed(sys.stdin):
                print('\n확인 입력을 받지 못해 그만둡니다.', file=sys.stderr)
                return 1

        for arm, pl in phases:
            print(f'  {arm}: {(len(pl) - 1) / DEFAULT_FPS:.1f}초 궤적을 보냅니다.', flush=True)
            err = runner.stream_plan(pl, gate_watched=gate_watched)
            if err:
                print(f'복귀 중 멈춤({arm}): {err}', file=sys.stderr)
                return 1

        runner.spin(0.3)
        end = runner.state12()
        arm_tol = max(tolerance, math.radians(3.5))
        gripper_tol = max(tolerance, math.radians(15.0))
        for idx, arm in ((slice(0, 6), 'left'), (slice(6, 12), 'right')):
            misses = arrival_errors(end[idx], target_q12[idx], arm_tol, gripper_tol)
            if misses:
                worst = ', '.join(f'{j} {math.degrees(d):+.1f}°' for j, d in misses)
                print(f'{arm} 팔로워가 목표 허용 오차 안에 닿지 않았습니다({worst})', file=sys.stderr)
                return 1
        print(f'두 팔로워가 {a.pose} 자세에 도착했습니다.')
        rc = 0
    except KeyboardInterrupt:
        runner.hold()
        print('\n복귀를 중단했습니다.', file=sys.stderr)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
