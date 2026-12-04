#!/usr/bin/env python3
"""Pure command-gate core between dual-arm policy outputs and collision guard inputs."""

from __future__ import annotations

import argparse
import collections
import json
import math
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

try:
    from dual_arm import (
        ARMS,
        CAMERAS,
        JOINTS,
        order_arm_values,
        pack_dual_values,
        prefixed_joints,
        unpack_dual_values,
    )
except ImportError:  # pragma: no cover - package import fallback
    from scripts.dual_arm import (
        ARMS,
        CAMERAS,
        JOINTS,
        order_arm_values,
        pack_dual_values,
        prefixed_joints,
        unpack_dual_values,
    )

STATE_TOPICS: dict[str, str] = {
    'left': '/left/joint_states',
    'right': '/right/joint_states',
}
IMAGE_TOPICS: dict[str, str] = {
    'top': '/top/image_raw/compressed',
    'side': '/side/image_raw/compressed',
}
GUARD_INPUT_TOPICS: dict[str, str] = {
    'left': '/left/leader/joint_trajectory',
    'right': '/right/leader/joint_trajectory',
}
GUARD_EVENTS_TOPIC = '/collision_guard/events'
MONITOR_ALARM_TOPIC = '/dxl_monitor/alarm'
MONITOR_STATUS_TOPIC = '/dxl_monitor/status'
INFERENCE_COMMAND_SERVICE = '/policy/inference_command'
INFERENCE_STOP_COMMAND = 4

_EVENT_KINDS = frozenset(('reject', 'hold', 'stop'))
_STOP_EVENT_KINDS = frozenset(('hold', 'stop'))


@dataclass(frozen=True)
class StopAction:
    """Outputs and requests produced when the gate halts an inference trial."""

    reason: str
    request_stop_service: bool
    service_name: str
    command: str
    command_code: int
    hold_targets: dict[str, tuple[tuple[str, ...], list[float]] | None]
    dropped_steps: int


@dataclass(frozen=True)
class StepDecision:
    """Outcome of evaluating one dual-arm policy step."""

    accepted: bool
    targets: dict[str, tuple[tuple[str, ...], list[float]]] | None
    reason: str | None = None
    stop_action: StopAction | None = None


def _finite_float(value: Any, label: str) -> float:
    if isinstance(value, bool) or value is None:
        raise ValueError(f'{label} 값이 유한한 숫자가 아닙니다: {value!r}')
    try:
        num = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{label} 값이 유한한 숫자가 아닙니다: {value!r}') from exc
    if not math.isfinite(num):
        raise ValueError(f'{label} 값이 유한한 숫자가 아닙니다: {value!r}')
    return num


def _positive_float(value: Any, label: str) -> float:
    num = _finite_float(value, label)
    if num <= 0.0:
        raise ValueError(f'{label} 값은 0보다 커야 합니다: {num}')
    return num


def normalize_joint_limits(
    joint_limits: Mapping[str, Any],
) -> dict[str, list[tuple[float, float]]]:
    """Normalize per-joint (min, max) rad bounds for both arms without inventing defaults."""
    if not isinstance(joint_limits, Mapping) or not joint_limits:
        raise ValueError('joint_limits는 비어 있지 않은 매핑이어야 합니다.')

    if set(joint_limits.keys()) == set(ARMS):
        per_arm = {arm: joint_limits[arm] for arm in ARMS}
    else:
        per_arm = {arm: joint_limits for arm in ARMS}

    normalized: dict[str, list[tuple[float, float]]] = {}
    for arm in ARMS:
        mapping = per_arm[arm]
        if not isinstance(mapping, Mapping):
            raise ValueError(f'{arm} 관절 한도가 매핑이 아닙니다.')
        extra = [k for k in mapping.keys() if k not in JOINTS]
        if extra:
            raise ValueError(f'{arm} 관절 한도에 알 수 없는 관절이 있습니다: {", ".join(map(str, extra))}')
        missing = [j for j in JOINTS if j not in mapping]
        if missing:
            raise ValueError(f'{arm} 관절 한도에 빠진 관절이 있습니다: {", ".join(missing)}')
        arm_bounds: list[tuple[float, float]] = []
        for joint in JOINTS:
            pair = mapping[joint]
            if isinstance(pair, (str, bytes)) or not isinstance(pair, Sequence) or len(pair) != 2:
                raise ValueError(f'{arm}.{joint} 한도는 (하한, 상한) 쌍이어야 합니다: {pair!r}')
            low = _finite_float(pair[0], f'{arm}.{joint}.min')
            high = _finite_float(pair[1], f'{arm}.{joint}.max')
            if low > high:
                raise ValueError(f'{arm}.{joint} 하한({low})이 상한({high})보다 큽니다.')
            arm_bounds.append((low, high))
        normalized[arm] = arm_bounds
    return normalized


def normalize_max_step(max_step: Mapping[str, Any]) -> dict[str, list[float]]:
    """Normalize per-joint rad/step limits for both arms without inventing defaults."""
    if not isinstance(max_step, Mapping) or not max_step:
        raise ValueError('max_step은 비어 있지 않은 매핑이어야 합니다.')

    if set(max_step.keys()) == set(ARMS):
        per_arm = {arm: max_step[arm] for arm in ARMS}
    else:
        per_arm = {arm: max_step for arm in ARMS}

    normalized: dict[str, list[float]] = {}
    for arm in ARMS:
        mapping = per_arm[arm]
        if not isinstance(mapping, Mapping):
            raise ValueError(f'{arm} 이동량 상한이 매핑이 아닙니다.')
        extra = [k for k in mapping.keys() if k not in JOINTS]
        if extra:
            raise ValueError(f'{arm} 이동량 상한에 알 수 없는 관절이 있습니다: {", ".join(map(str, extra))}')
        missing = [j for j in JOINTS if j not in mapping]
        if missing:
            raise ValueError(f'{arm} 이동량 상한에 빠진 관절이 있습니다: {", ".join(missing)}')
        normalized[arm] = [
            _positive_float(mapping[joint], f'{arm}.{joint}.max_step')
            for joint in JOINTS
        ]
    return normalized


def split_step(
    names: Sequence[str],
    positions: Sequence[Any],
) -> tuple[tuple[tuple[str, ...], list[float]], tuple[tuple[str, ...], list[float]]]:
    """Split a combined 12-DOF dual-arm step into (left, right) canonical bundles."""
    packed = pack_dual_values(names, positions)
    unpacked = unpack_dual_values(packed, prefixed=False)
    return unpacked['left'], unpacked['right']


def validate_step(
    left: tuple[Sequence[str], Sequence[Any]] | None,
    right: tuple[Sequence[str], Sequence[Any]] | None,
    joint_limits: Mapping[str, Sequence[tuple[float, float]]],
) -> tuple[dict[str, list[float]] | None, str | None]:
    """Validate both arms of a policy step against joint names, finiteness, and limits."""
    if left is None or right is None:
        missing = [arm for arm, bundle in (('left', left), ('right', right)) if bundle is None]
        return None, f'양팔 목표 중 누락된 묶음이 있습니다: {", ".join(missing)}'

    bundles = {'left': left, 'right': right}
    parsed: dict[str, list[float]] = {}

    for arm in ARMS:
        bundle = bundles[arm]
        if not isinstance(bundle, tuple) or len(bundle) != 2:
            return None, f'{arm} 목표는 (관절 이름, 값) 쌍이어야 합니다.'
        names, positions = bundle
        try:
            ordered = order_arm_values(names, positions, arm=arm)
        except ValueError as exc:
            return None, f'{arm} 목표 오류: {exc}'

        limits = joint_limits[arm]
        for idx, (val, (low, high)) in enumerate(zip(ordered, limits)):
            joint = JOINTS[idx]
            if val < low or val > high:
                return (
                    None,
                    f'{arm} {joint} 목표({val:.4f} rad)가 허용 범위 [{low:.4f}, {high:.4f}]를 벗어났습니다.',
                )
        parsed[arm] = ordered

    return parsed, None


def clamp_step(
    targets: Mapping[str, Sequence[float]],
    reference: Mapping[str, Sequence[float]],
    max_step: Mapping[str, Sequence[float]],
) -> dict[str, list[float]]:
    """Clamp per-joint target deltas from reference within max_step."""
    clamped: dict[str, list[float]] = {}
    for arm in ARMS:
        arm_targets = targets[arm]
        arm_ref = reference[arm]
        arm_limits = max_step[arm]
        out: list[float] = []
        for target, ref, limit in zip(arm_targets, arm_ref, arm_limits):
            delta = target - ref
            if delta > limit:
                delta = limit
            elif delta < -limit:
                delta = -limit
            out.append(ref + delta)
        clamped[arm] = out
    return clamped


def parse_guard_event_json(payload: str) -> dict[str, Any]:
    """Parse and validate a /collision_guard/events JSON payload."""
    if not isinstance(payload, str):
        raise ValueError('충돌 방지 사건 페이로드는 JSON 문자열이어야 합니다.')
    try:
        data = json.loads(payload)
    except ValueError as exc:
        raise ValueError(f'충돌 방지 사건 JSON을 해석하지 못했습니다: {exc}') from exc
    if not isinstance(data, Mapping):
        raise ValueError('충돌 방지 사건 JSON은 객체여야 합니다.')
    for key in ('time', 'arms', 'kind', 'reason'):
        if key not in data:
            raise ValueError(f'충돌 방지 사건에 {key} 키가 없습니다.')

    event_time = _finite_float(data['time'], 'event.time')
    arms = data['arms']
    if isinstance(arms, (str, bytes)) or not isinstance(arms, Sequence) or not arms:
        raise ValueError(f'충돌 방지 사건 arms 형식이 올바르지 않습니다: {arms!r}')
    if any(not isinstance(a, str) or not a.strip() for a in arms):
        raise ValueError(f'충돌 방지 사건 arms 항목이 올바르지 않습니다: {arms!r}')

    kind = data['kind']
    if kind not in _EVENT_KINDS:
        raise ValueError(f'알 수 없는 충돌 방지 사건 종류입니다: {kind!r}')
    reason = data['reason']
    if not isinstance(reason, str) or not reason.strip():
        raise ValueError(f'충돌 방지 사건 reason이 비어 있습니다: {reason!r}')

    return {
        'time': event_time,
        'arms': [a.strip() for a in arms],
        'kind': kind,
        'reason': reason.strip(),
    }


def parse_motor_status_json(payload: str) -> tuple[bool, str | None]:
    """Interpret /dxl_monitor/status JSON conservatively (fail-safe on unknown format)."""
    if not isinstance(payload, str):
        return False, '모터 상태 페이로드가 문자열이 아닙니다.'
    try:
        data = json.loads(payload)
    except ValueError as exc:
        return False, f'모터 상태 JSON을 해석하지 못했습니다: {exc}'
    if not isinstance(data, Mapping):
        return False, '모터 상태 JSON은 객체여야 합니다.'

    recognized = False
    detail = data.get('reason')
    detail_str = str(detail).strip() if detail else ''

    for key in ('alarm_active', 'alarm'):
        if key in data:
            recognized = True
            if bool(data[key]):
                return False, detail_str or f'모터 경보 상태({key}=true)'

    if 'alarms' in data:
        recognized = True
        alarms = data['alarms']
        if alarms:
            return False, detail_str or f'모터 경보 목록 활성: {alarms!r}'

    if 'ok' in data:
        recognized = True
        if data['ok'] is not True:
            return False, detail_str or f'모터 상태 비정상(ok={data["ok"]!r})'

    if 'status' in data:
        recognized = True
        status_val = str(data['status']).strip().lower()
        if status_val not in ('ok', 'normal', 'healthy'):
            return False, detail_str or f'모터 상태 비정상(status={data["status"]!r})'

    if not recognized:
        return False, '모터 상태 필드를 확인할 수 없습니다.'
    return True, None


class PolicyGate:
    """Pure state machine for dual-arm policy command validation, clamping, and halt."""

    def __init__(
        self,
        *,
        joint_limits: Mapping[str, Any],
        max_step: Mapping[str, Any],
        state_timeout_s: float,
        image_timeout_s: float,
        monitor_timeout_s: float,
        output_prefixed: bool = False,
    ) -> None:
        self.joint_limits = normalize_joint_limits(joint_limits)
        self.max_step = normalize_max_step(max_step)
        self.state_timeout_s = _positive_float(state_timeout_s, 'state_timeout_s')
        self.image_timeout_s = _positive_float(image_timeout_s, 'image_timeout_s')
        self.monitor_timeout_s = _positive_float(monitor_timeout_s, 'monitor_timeout_s')
        self.output_prefixed = bool(output_prefixed)

        self.active = False
        self.stopped = False
        self.stop_reason: str | None = None
        self.trial_failed = False
        self.trial_start_time: float | None = None

        self.current_pose: dict[str, list[float] | None] = {arm: None for arm in ARMS}
        self.prev_target: dict[str, list[float]] | None = None
        self.last_state_time: dict[str, float | None] = {arm: None for arm in ARMS}
        self.last_image_time: dict[str, float | None] = {cam: None for cam in CAMERAS}
        self.last_motor_status_time: float | None = None
        self.motor_alarm_active = False

        self.trial_events: list[dict[str, Any]] = []
        self._pending: collections.deque[
            tuple[tuple[Sequence[str], Sequence[Any]] | None, tuple[Sequence[str], Sequence[Any]] | None]
        ] = collections.deque()

        self._stop_action_emitted = False
        self.stop_service_ok: bool | None = None
        self.stop_service_detail: str | None = None
        self.arm_stop_ok: dict[str, bool | None] = {arm: None for arm in ARMS}
        self.arm_stop_detail: dict[str, str | None] = {arm: None for arm in ARMS}

    @property
    def pending_count(self) -> int:
        """Number of policy steps waiting in the gate queue."""
        return len(self._pending)

    def _output_names(self, arm: str) -> tuple[str, ...]:
        return prefixed_joints(arm) if self.output_prefixed else JOINTS

    def stop_confirmed(self) -> bool:
        """True only when STOP service and both arms' stop/hold checks succeeded."""
        return (
            self.stop_service_ok is True
            and all(self.arm_stop_ok[arm] is True for arm in ARMS)
        )

    def unconfirmed_reasons(self) -> list[str]:
        """Describe every stop confirmation step that has not succeeded."""
        reasons: list[str] = []
        if self.stop_service_ok is not True:
            detail = f' ({self.stop_service_detail})' if self.stop_service_detail else ''
            state = '실패' if self.stop_service_ok is False else '미확인'
            reasons.append(f'{INFERENCE_COMMAND_SERVICE} STOP {state}{detail}')
        for arm in ARMS:
            if self.arm_stop_ok[arm] is not True:
                detail = f' ({self.arm_stop_detail[arm]})' if self.arm_stop_detail[arm] else ''
                state = '실패' if self.arm_stop_ok[arm] is False else '미확인'
                reasons.append(f'{arm} 정지 {state}{detail}')
        return reasons

    def reset_after_operator_check(self) -> None:
        """Clear a latched unconfirmed-stop state after explicit operator verification."""
        self.active = False
        self.stopped = False
        self.stop_reason = None
        self._pending.clear()
        self._stop_action_emitted = False
        self.stop_service_ok = None
        self.stop_service_detail = None
        self.arm_stop_ok = {arm: None for arm in ARMS}
        self.arm_stop_detail = {arm: None for arm in ARMS}

    def start_trial(self, now: float) -> None:
        """Start a new inference trial, requiring fresh current poses and inputs."""
        now_f = _finite_float(now, 'now')
        if self.stopped and not self.stop_confirmed():
            missing = ', '.join(self.unconfirmed_reasons())
            raise RuntimeError(f'이전 정지가 확인되지 않아 차단을 유지합니다: {missing}')

        self.active = True
        self.stopped = False
        self.stop_reason = None
        self.trial_failed = False
        self.trial_start_time = now_f

        self.current_pose = {arm: None for arm in ARMS}
        self.prev_target = None
        self.last_state_time = {arm: None for arm in ARMS}
        self.last_image_time = {cam: None for cam in CAMERAS}
        self.last_motor_status_time = None
        self.motor_alarm_active = False

        self.trial_events = []
        self._pending.clear()

        self._stop_action_emitted = False
        self.stop_service_ok = None
        self.stop_service_detail = None
        self.arm_stop_ok = {arm: None for arm in ARMS}
        self.arm_stop_detail = {arm: None for arm in ARMS}

    def _trigger_stop(self, reason: str) -> StopAction | None:
        if not self.active:
            return None
        self.stopped = True
        if self.stop_reason is None:
            self.stop_reason = reason
        self.trial_failed = True
        dropped = len(self._pending)
        self._pending.clear()

        if self._stop_action_emitted:
            return None
        self._stop_action_emitted = True

        hold_targets: dict[str, tuple[tuple[str, ...], list[float]] | None] = {}
        for arm in ARMS:
            pose = self.current_pose[arm]
            hold_targets[arm] = (self._output_names(arm), list(pose)) if pose is not None else None

        return StopAction(
            reason=self.stop_reason,
            request_stop_service=True,
            service_name=INFERENCE_COMMAND_SERVICE,
            command='STOP',
            command_code=INFERENCE_STOP_COMMAND,
            hold_targets=hold_targets,
            dropped_steps=dropped,
        )

    def update_joint_state(
        self,
        arm: str,
        names: Sequence[str],
        positions: Sequence[Any],
        now: float,
    ) -> bool:
        """Record a valid current pose for arm; invalid states are ignored."""
        if arm not in ARMS:
            raise ValueError(f'알 수 없는 팔 이름입니다: {arm!r}')
        now_f = _finite_float(now, 'now')
        try:
            ordered = order_arm_values(names, positions, arm=arm)
        except ValueError:
            return False
        self.current_pose[arm] = ordered
        self.last_state_time[arm] = now_f
        return True

    def update_image(self, camera: str, now: float) -> None:
        """Record receipt of a fresh frame timestamp for top or side camera."""
        if camera not in CAMERAS:
            raise ValueError(f'알 수 없는 카메라 이름입니다: {camera!r}')
        now_f = _finite_float(now, 'now')
        self.last_image_time[camera] = now_f

    def update_motor_status(
        self,
        now: float,
        *,
        ok: bool,
        reason: str | None = None,
    ) -> StopAction | None:
        """Record a /dxl_monitor/status update; alarms immediately stop an active trial."""
        now_f = _finite_float(now, 'now')
        if ok:
            self.motor_alarm_active = False
            self.last_motor_status_time = now_f
            return None
        self.motor_alarm_active = True
        detail = reason.strip() if isinstance(reason, str) and reason.strip() else '모터 상태 경보'
        return self._trigger_stop(detail)

    def update_motor_status_json(self, payload: str, now: float) -> StopAction | None:
        """Parse /dxl_monitor/status JSON and update motor status."""
        ok, reason = parse_motor_status_json(payload)
        return self.update_motor_status(now, ok=ok, reason=reason)

    def on_motor_alarm(self, payload: str, now: float) -> StopAction | None:
        """Handle a /dxl_monitor/alarm message and immediately stop an active trial."""
        _finite_float(now, 'now')
        self.motor_alarm_active = True
        detail = '모터 경보(/dxl_monitor/alarm)'
        if isinstance(payload, str) and payload.strip():
            try:
                parsed = json.loads(payload)
                if isinstance(parsed, Mapping):
                    reason = parsed.get('reason')
                    if reason:
                        detail = f'모터 경보: {reason}'
            except ValueError:
                detail = f'모터 경보: {payload.strip()}'
        return self._trigger_stop(detail)

    def on_guard_event(self, payload: str, now: float) -> StopAction | None:
        """Record a /collision_guard/events JSON message; stop on hold/stop, keep going on reject."""
        _finite_float(now, 'now')
        try:
            event = parse_guard_event_json(payload)
        except ValueError as exc:
            return self._trigger_stop(f'충돌 방지 사건 해석 실패: {exc}')

        self.trial_events.append(event)
        if event['kind'] in _STOP_EVENT_KINDS:
            return self._trigger_stop(f'충돌 방지 {event["kind"]}: {event["reason"]}')
        return None

    def enqueue_step(
        self,
        left: tuple[Sequence[str], Sequence[Any]] | None,
        right: tuple[Sequence[str], Sequence[Any]] | None,
    ) -> bool:
        """Queue a policy step for evaluation unless the trial is inactive or stopped."""
        if not self.active or self.stopped:
            return False
        self._pending.append((left, right))
        return True

    def _stale_reason(self, now: float) -> str | None:
        assert self.trial_start_time is not None
        if self.last_motor_status_time is None:
            if now - self.trial_start_time >= self.monitor_timeout_s:
                return f'모터 상태 수신 중단 ({self.monitor_timeout_s} s 초과)'
        elif now - self.last_motor_status_time >= self.monitor_timeout_s:
            return f'모터 상태 갱신 중단 ({self.monitor_timeout_s} s 초과)'

        for arm in ARMS:
            ts = self.last_state_time[arm]
            if ts is None:
                if now - self.trial_start_time >= self.state_timeout_s:
                    return f'{arm} 관절 상태 수신 중단 ({self.state_timeout_s} s 초과)'
            elif now - ts >= self.state_timeout_s:
                return f'{arm} 관절 상태 갱신 중단 ({self.state_timeout_s} s 초과)'

        for cam in CAMERAS:
            ts = self.last_image_time[cam]
            if ts is None:
                if now - self.trial_start_time >= self.image_timeout_s:
                    return f'{cam} 영상 수신 중단 ({self.image_timeout_s} s 초과)'
            elif now - ts >= self.image_timeout_s:
                return f'{cam} 영상 갱신 중단 ({self.image_timeout_s} s 초과)'
        return None

    def check_stop(self, now: float) -> StopAction | None:
        """Evaluate stop conditions (alarm, monitor timeout, arm state or camera timeout)."""
        now_f = _finite_float(now, 'now')
        if not self.active or self.stopped:
            return None
        if self.motor_alarm_active:
            return self._trigger_stop('모터 경보 상태가 활성입니다.')
        stale = self._stale_reason(now_f)
        if stale is not None:
            return self._trigger_stop(stale)
        return None

    def ready(self, now: float) -> tuple[bool, list[str]]:
        """Check whether valid states for both arms, both cameras, and motor status have arrived."""
        now_f = _finite_float(now, 'now')
        if not self.active or self.stopped:
            return False, ['관문 비활성 또는 정지됨']
        missing: list[str] = []
        for arm in ARMS:
            ts = self.last_state_time[arm]
            if self.current_pose[arm] is None or ts is None or now_f - ts >= self.state_timeout_s:
                missing.append(f'{arm} 관절 상태')
        for cam in CAMERAS:
            ts = self.last_image_time[cam]
            if ts is None or now_f - ts >= self.image_timeout_s:
                missing.append(f'{cam} 영상')
        if (
            self.last_motor_status_time is None
            or self.motor_alarm_active
            or now_f - self.last_motor_status_time >= self.monitor_timeout_s
        ):
            missing.append('정상 모터 상태')
        return len(missing) == 0, missing

    def submit_step(
        self,
        left: tuple[Sequence[str], Sequence[Any]] | None,
        right: tuple[Sequence[str], Sequence[Any]] | None,
        now: float,
    ) -> StepDecision:
        """Validate and step-clamp one dual-arm policy step."""
        now_f = _finite_float(now, 'now')
        if not self.active:
            return StepDecision(False, None, '시도가 시작되지 않았습니다.')
        if self.stopped:
            return StepDecision(False, None, f'관문이 닫혀 있습니다: {self.stop_reason}')

        stop_action = self.check_stop(now_f)
        if stop_action is not None:
            return StepDecision(False, None, stop_action.reason, stop_action=stop_action)

        is_ready, missing = self.ready(now_f)
        if not is_ready:
            return StepDecision(False, None, f'초기 입력 대기 중: {", ".join(missing)}')

        parsed, err = validate_step(left, right, self.joint_limits)
        if parsed is None:
            return StepDecision(False, None, err)

        if self.prev_target is None:
            reference = {arm: list(self.current_pose[arm]) for arm in ARMS}
        else:
            reference = self.prev_target

        clamped = clamp_step(parsed, reference, self.max_step)
        self.prev_target = clamped
        formatted = {
            arm: (self._output_names(arm), list(clamped[arm]))
            for arm in ARMS
        }
        return StepDecision(True, formatted)

    def process_next(self, now: float) -> StepDecision | None:
        """Check stop conditions and evaluate the oldest queued step if any."""
        now_f = _finite_float(now, 'now')
        stop_action = self.check_stop(now_f)
        if stop_action is not None:
            return StepDecision(False, None, stop_action.reason, stop_action=stop_action)
        if not self._pending:
            return None
        left, right = self._pending.popleft()
        return self.submit_step(left, right, now_f)

    def record_stop_service_result(self, ok: bool, detail: str | None = None) -> None:
        """Record the /policy/inference_command STOP service response separately."""
        self.stop_service_ok = bool(ok)
        self.stop_service_detail = detail.strip() if isinstance(detail, str) and detail.strip() else None

    def record_arm_stop_result(self, arm: str, ok: bool, detail: str | None = None) -> None:
        """Record stop/hold verification result separately for left or right follower."""
        if arm not in ARMS:
            raise ValueError(f'알 수 없는 팔 이름입니다: {arm!r}')
        self.arm_stop_ok[arm] = bool(ok)
        self.arm_stop_detail[arm] = detail.strip() if isinstance(detail, str) and detail.strip() else None


def main(argv: Sequence[str] | None = None) -> int:
    """CLI entry point reserved for ROS 2 node wiring once topic pairing is fixed."""
    parser = argparse.ArgumentParser(
        description='OMX dual-arm policy command gate (ROS node wiring pending Stage 3 step 2/4).'
    )
    parser.add_argument('--limits-file', required=True, help='YAML file with joint limits and max_step')
    parser.add_argument('--state-timeout', type=float, required=True, help='Joint state timeout in seconds')
    parser.add_argument('--image-timeout', type=float, required=True, help='Camera image timeout in seconds')
    parser.add_argument('--monitor-timeout', type=float, required=True, help='Motor monitor timeout in seconds')
    parser.add_argument('--left-action-topic', required=True, help='Policy output topic for left arm')
    parser.add_argument('--right-action-topic', required=True, help='Policy output topic for right arm')
    args = parser.parse_args(argv)

    try:
        import rclpy  # noqa: F401
    except ImportError:
        print('rclpy를 불러올 수 없어 정책 명령 관문 ROS 노드를 시작할 수 없습니다.', file=sys.stderr)
        return 1

    print(
        f'정책 명령 관문 ROS 노드 연결은 3단계 2·4번 토픽 짝짓기 확정 후 활성화됩니다 '
        f'(입력: {args.left_action_topic}, {args.right_action_topic}).',
        file=sys.stderr,
    )
    return 1


if __name__ == '__main__':
    sys.exit(main())
