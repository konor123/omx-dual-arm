#!/usr/bin/env python3
"""Compute the wok tossing motion that loads the OMX-F motors least.

The wok arm repeats one sinusoid per joint:

    q_i(t) = base_i + A_i * sin(2*pi*f*t + phase_i)      i = joint 2, 3, 4

The search picks f, A_i and phase_i so that a piece in the wok
  - leaves the wok floor and rises at least --gap above it,
  - lands within --max-shift of where it started, so repeated tosses do not
    walk the pieces to one side,
  - lands at least --rim-margin inside the rim,
while the wok stays above the stand and tilts no more than --max-tilt.
Among the motions that do this, the best one has the smallest motor load,
where load = joint torque / torque the motor can give at that joint speed.

Model: the arm moves in a vertical plane (joints 2 to 4), link masses sit at
their centres of mass, the wok is a spherical bowl fixed to the gripper, and a
piece rides on the bowl until the bowl stops pushing it, then flies freely.

    python3 examples/wok_motion.py
    python3 examples/wok_motion.py --mass 0.08 --distance 0.135
"""
import argparse
import math

import numpy as np

G = 9.81

# OMX-F arm in its vertical plane, metres and kilograms (x forward, z up).
# Each joint turns about +y, so a positive angle moves the link tip down.
JOINT2 = np.array([0.0, 0.0975])          # joint 2 axis above the table
LINK2 = np.array([0.0415, 0.11315])       # joint 2 -> joint 3
LINK3 = np.array([0.162, 0.0])            # joint 3 -> joint 4
JOINT5 = np.array([0.0287, 0.0])          # joint 4 -> joint 5
FINGERS = np.array([0.0582, 0.0])         # joint 4 -> finger axes
MASS2, COM2 = 0.08722, np.array([0.01809, 0.09901])
MASS3, COM3 = 0.08376, np.array([0.08740, -0.00358])
MASS4, COM4 = 0.02998, np.array([0.02323, 0.00598])
MASS5, COM5 = 0.04381, np.array([0.02807, 0.01353])
MASS_FINGERS, COM_FINGERS = 2 * 0.01209, np.array([0.01616, 0.0])

# Motors of joints 2, 3, 4: XL430-W250 (12 V) twice, XL330-M288 (6 V).
STALL_TORQUE = np.array([1.5, 1.5, 0.60])                       # N*m
NO_LOAD_SPEED = np.array([61.0, 61.0, 123.0]) * 2 * math.pi / 60  # rad/s
JOINT_MIN = np.radians([-107.0, -90.0, -180.0])
JOINT_MAX = np.radians([95.0, 96.0, 180.0])

# Wok: a ladle bowl. The rim centre is on the gripper axis.
RIM_RADIUS = 0.044
BOWL_DEPTH = 0.028
BOWL_RADIUS = (RIM_RADIUS**2 + BOWL_DEPTH**2) / (2 * BOWL_DEPTH)   # sphere radius
RIM_ANGLE = math.asin(RIM_RADIUS / BOWL_RADIUS)
# Where the pieces start, as horizontal offsets from the bowl centre.
PIECE_OFFSETS = (-RIM_RADIUS / 2, 0.0, RIM_RADIUS / 2)

SAMPLES = 160   # time steps per cycle
FLOCK = 96      # candidates kept by the search
ROUNDS = 400    # search rounds at most


def rotate(angle, vector):
    """Turn a link-frame (x, z) vector by the summed joint angle."""
    c, s = np.cos(angle)[..., None], np.sin(angle)[..., None]
    x, z = vector[..., 0:1], vector[..., 1:2]
    return np.concatenate([c * x + s * z, -s * x + c * z], axis=-1)


def arm_points(q, distance):
    """Joint positions, mass positions and wok tilt for joint angles q[..., 3]."""
    a2 = q[..., 0]
    a3 = a2 + q[..., 1]
    a4 = a3 + q[..., 2]
    p3 = JOINT2 + rotate(a2, LINK2)
    p4 = p3 + rotate(a3, LINK3)
    wok = p4 + rotate(a4, np.array([distance, 0.0]))
    masses = np.stack([
        JOINT2 + rotate(a2, COM2),
        p3 + rotate(a3, COM3),
        p4 + rotate(a4, COM4),
        p4 + rotate(a4, JOINT5 + COM5),
        p4 + rotate(a4, FINGERS + COM_FINGERS),
        wok,
    ], axis=-2)
    return p3, p4, wok, masses, a4


def base_pose(x, z, distance):
    """Joint angles that hold the wok level with its centre at (x, z)."""
    wrist = np.array([x - distance, z]) - JOINT2
    upper = math.hypot(*LINK2)
    upper_angle = math.atan2(LINK2[1], LINK2[0])
    fore = LINK3[0]
    cos_elbow = (wrist @ wrist - upper**2 - fore**2) / (2 * upper * fore)
    if abs(cos_elbow) > 1:
        raise ValueError('웍 중심이 팔이 닿는 범위 밖입니다.')
    elbow = -math.acos(cos_elbow)   # elbow above the line from joint 2 to joint 4
    shoulder = math.atan2(wrist[1], wrist[0]) - math.atan2(
        fore * math.sin(elbow), upper + fore * math.cos(elbow))
    q2 = upper_angle - shoulder
    q3 = -elbow - upper_angle
    return np.array([q2, q3, -q2 - q3])


def second_difference(values, dt):
    return (np.roll(values, -1, axis=1) - 2 * values + np.roll(values, 1, axis=1)) / dt**2


def evaluate(params, base, mass, distance):
    """Simulate one cycle for every row of params.

    params[:, 0] is the frequency in Hz, [:, 1:4] the amplitudes of joints
    2, 3, 4 in rad and [:, 4:6] the phases of joints 2 and 4 in rad, counted
    from joint 3.
    """
    count = len(params)
    freq = params[:, 0]
    amplitude = params[:, 1:4]
    phase = np.stack([params[:, 4], np.zeros(count), params[:, 5]], axis=1)
    omega = 2 * math.pi * freq
    dt = 1 / (freq * SAMPLES)
    step = np.arange(SAMPLES) / SAMPLES
    angle = 2 * math.pi * step[None, :, None] + phase[:, None, :]
    q = base + amplitude[:, None, :] * np.sin(angle)
    qd = amplitude[:, None, :] * omega[:, None, None] * np.cos(angle)

    p3, p4, wok, masses, tilt = arm_points(q, distance)
    point_mass = np.array([MASS2, MASS3, MASS4, MASS5, MASS_FINGERS, mass])
    dt3 = dt[:, None, None]

    # Joint torque = sum over the masses beyond the joint of
    # (inertial force + weight) . (how the mass moves when the joint turns).
    force = point_mass[:, None] * (
        second_difference(masses, dt[:, None, None, None]) + np.array([0.0, G]))
    torque = np.empty((count, SAMPLES, 3))
    for joint, (axis, first) in enumerate(((JOINT2, 0), (p3, 1), (p4, 2))):
        if joint:
            axis = axis[:, :, None, :]
        arm = masses[:, :, first:, :] - axis
        torque[:, :, joint] = np.sum(
            force[:, :, first:, 0] * arm[..., 1] - force[:, :, first:, 1] * arm[..., 0], axis=2)
    available = STALL_TORQUE * np.maximum(1 - np.abs(qd) / NO_LOAD_SPEED, 1e-3)
    load = np.max(np.abs(torque) / available, axis=1)

    # Pieces ride on the bowl until the bowl no longer pushes them.
    centre = p4 + rotate(tilt, np.array([distance, BOWL_RADIUS - BOWL_DEPTH]))
    gaps, margins, shifts, flights = [], [], [], []
    rows = np.arange(count)
    tau = (np.arange(1, SAMPLES + 1)[None, :] * dt[:, None])
    for offset in PIECE_OFFSETS:
        start_angle = math.asin(offset / BOWL_RADIUS)
        outward = rotate(tilt, np.array([math.sin(start_angle), -math.cos(start_angle)]))
        piece = centre + BOWL_RADIUS * outward
        push = -np.sum((second_difference(piece, dt3) + np.array([0.0, G])) * outward, axis=2)
        order = (np.argmax(push, axis=1)[:, None] + np.arange(SAMPLES)) % SAMPLES
        released = np.take_along_axis(push, order, axis=1) < 0
        leaves = released.any(axis=1)
        k0 = order[rows, np.argmax(released, axis=1)]
        velocity = (piece[rows, (k0 + 1) % SAMPLES] - piece[rows, k0 - 1]) / (2 * dt[:, None])

        # Free flight, followed for one cycle against the moving bowl.
        ahead = (k0[:, None] + np.arange(1, SAMPLES + 1)) % SAMPLES
        path = piece[rows, k0][:, None, :] + velocity[:, None, :] * tau[..., None]
        path[..., 1] -= 0.5 * G * tau**2
        from_centre = path - centre[rows[:, None], ahead]
        gap = BOWL_RADIUS - np.linalg.norm(from_centre, axis=2)
        touched = gap <= 0
        touched[:, 0] = False
        lands = touched.any(axis=1)
        land = np.argmax(touched, axis=1)
        in_air = np.arange(SAMPLES)[None, :] < land[:, None]
        height = np.max(np.where(in_air, gap, 0.0), axis=1)

        hit = from_centre[rows, land]
        bowl_tilt = tilt[rows, ahead[rows, land]]
        along = np.cos(bowl_tilt) * hit[:, 0] - np.sin(bowl_tilt) * hit[:, 1]
        down = -(np.sin(bowl_tilt) * hit[:, 0] + np.cos(bowl_tilt) * hit[:, 1])
        land_angle = np.arctan2(along, down)
        ok = leaves & lands
        gaps.append(np.where(ok, height, 0.0))
        margins.append(np.where(ok, BOWL_RADIUS * (RIM_ANGLE - np.abs(land_angle)), -RIM_RADIUS))
        shifts.append(np.where(ok, BOWL_RADIUS * (land_angle - start_angle), 0.0))
        flights.append(np.where(ok, tau[rows, land], 0.0))

    wok_accel = second_difference(wok, dt3)
    return {
        'load': load,
        'torque_peak': np.max(np.abs(torque), axis=1) / STALL_TORQUE,
        'speed': amplitude * omega[:, None] / NO_LOAD_SPEED,
        'gap': np.stack(gaps, axis=1),
        'margin': np.stack(margins, axis=1),
        'shift': np.stack(shifts, axis=1),
        'flight': np.stack(flights, axis=1),
        'tilt': np.max(np.abs(tilt), axis=1),
        'bottom': np.min(centre[..., 1], axis=1) - BOWL_RADIUS,
        'wok_x': np.ptp(wok[..., 0], axis=1) / 2,
        'wok_z': np.ptp(wok[..., 1], axis=1) / 2,
        'wok_low': np.min(wok[..., 1], axis=1),
        'wok_high': np.max(wok[..., 1], axis=1),
        'drop': -np.min(wok_accel[..., 1], axis=1) / G,
        'q_min': np.min(q, axis=1),
        'q_max': np.max(q, axis=1),
    }


def cost(result, limits):
    """Worst motor load, plus a large penalty for every broken requirement."""
    short = np.clip(limits.gap - result['gap'], 0, None).sum(axis=1) / limits.gap
    spill = np.clip(limits.rim_margin - result['margin'], 0, None).sum(axis=1) / RIM_RADIUS
    drift = np.clip(np.abs(result['shift']) - limits.max_shift, 0, None).sum(axis=1) / RIM_RADIUS
    tilt = np.clip(result['tilt'] - limits.max_tilt, 0, None)
    low = np.clip(limits.bottom - result['bottom'], 0, None) / RIM_RADIUS
    joints = (np.clip(JOINT_MIN - result['q_min'], 0, None)
              + np.clip(result['q_max'] - JOINT_MAX, 0, None)).sum(axis=1)
    broken = short + spill + drift + tilt + low + joints
    return result['load'].max(axis=1) + 100 * broken, broken == 0


def optimize(freq, base, mass, distance, limits):
    """Best amplitudes and phases at one frequency, by differential evolution.

    Each round, every candidate is nudged by the difference of two others and
    replaced when the nudged copy costs less.
    """
    rng = np.random.default_rng(0)
    low = np.array([0.0, 0.0, 0.0, -math.pi, -math.pi])
    high = np.array([*np.radians(limits.max_amplitude), math.pi, math.pi])

    def score(shapes):
        shapes[:, :3] = np.clip(shapes[:, :3], low[:3], high[:3])
        shapes[:, 3:] = (shapes[:, 3:] + math.pi) % (2 * math.pi) - math.pi
        params = np.column_stack([np.full(len(shapes), freq), shapes])
        return cost(evaluate(params, base, mass, distance), limits)[0]

    flock = low + rng.random((FLOCK, 5)) * (high - low)
    costs = score(flock)
    for _ in range(ROUNDS):
        picks = np.argsort(rng.random((FLOCK, FLOCK)), axis=1)[:, :3].T
        nudged = flock[picks[0]] + 0.6 * (flock[picks[1]] - flock[picks[2]])
        trial = np.where(rng.random(flock.shape) < 0.9, nudged, flock)
        trial_costs = score(trial)
        better = trial_costs < costs
        flock[better], costs[better] = trial[better], trial_costs[better]
        if np.ptp(costs) < 1e-3:
            break
    return np.array([freq, *flock[np.argmin(costs)]])


def simulate(params, base, mass, distance, limits):
    result = evaluate(params[None], base, mass, distance)
    feasible = cost(result, limits)[1][0]
    return {key: value[0] for key, value in result.items()}, bool(feasible)


def reference_motion(base, mass, distance, freq=2.5, drop=1.3):
    """Joints 3 and 4 in phase, joint 2 a quarter cycle ahead, amplitudes 3:6:9.

    Scaled so the wok centre falls with `drop` times gravity at its fastest.
    """
    shape = np.radians([3.0, 6.0, 9.0])
    scale = 1.0
    for _ in range(6):
        params = np.array([[freq, *(shape * scale), math.pi / 2, 0.0]])
        scale *= drop / evaluate(params, base, mass, distance)['drop'][0]
    params = np.array([freq, *(shape * scale), math.pi / 2, 0.0])
    result = evaluate(params[None], base, mass, distance)
    return params, {key: value[0] for key, value in result.items()}


def phase_text(params):
    """Phases in degrees, counted from the joint that swings widest."""
    amplitude = params[1:4]
    phase = np.array([params[4], 0.0, params[5]])
    phase = np.degrees((phase - phase[np.argmax(amplitude)] + math.pi) % (2 * math.pi) - math.pi)
    return [f'{round(p) + 0.0:+4.0f}°' if a > math.radians(0.05) else '   - '
            for p, a in zip(phase, amplitude)]


def describe(title, params, result, base):
    deg = np.degrees
    mm = 1000
    print(f'\n[{title}]')
    print(f'  주파수            {params[0]:.2f} Hz')
    print('  기준 자세         2번 {:+.1f}°, 3번 {:+.1f}°, 4번 {:+.1f}°'.format(*deg(base)))
    print('  진폭              2번 ±{:.1f}°, 3번 ±{:.1f}°, 4번 ±{:.1f}°'.format(*deg(params[1:4])))
    print('  위상              2번 {}, 3번 {}, 4번 {}'.format(*(text.strip() for text in phase_text(params))))
    print(f'  웍 중심 움직임    위아래 ±{result["wok_z"] * mm:.0f} mm, 앞뒤 ±{result["wok_x"] * mm:.0f} mm, '
          f'높이 {result["wok_low"] * mm:.0f}~{result["wok_high"] * mm:.0f} mm')
    print(f'  웍 기울임         최대 {deg(result["tilt"]):.1f}°')
    print(f'  웍 하강 가속도    중력가속도의 {result["drop"]:.2f}배')
    print('  조각이 뜬 높이    뒤 {:.0f} mm, 가운데 {:.0f} mm, 앞 {:.0f} mm'.format(*(result['gap'] * mm)))
    print('  떠 있는 시간      뒤 {:.0f} ms, 가운데 {:.0f} ms, 앞 {:.0f} ms'.format(*(result['flight'] * 1000)))
    print('  착지점 이동(+앞)  뒤 {:+.0f} mm, 가운데 {:+.0f} mm, 앞 {:+.0f} mm'.format(*(result['shift'] * mm)))
    print(f'  테두리까지 여유   {result["margin"].min() * mm:.0f} mm')
    print('  최대 토크/스톨    2번 {:.0f}%, 3번 {:.0f}%, 4번 {:.0f}%'.format(*(result['torque_peak'] * 100)))
    print('  최대 속도/무부하  2번 {:.0f}%, 3번 {:.0f}%, 4번 {:.0f}%'.format(*(result['speed'] * 100)))
    print('  모터 부하         2번 {:.1f}%, 3번 {:.1f}%, 4번 {:.1f}%'.format(*(result['load'] * 100)))


def main():
    parser = argparse.ArgumentParser(description='웍질 궤적의 주파수, 관절 진폭, 위상을 계산한다.')
    parser.add_argument('--mass', type=float, default=0.06, help='웍 + 블록 + 재료의 무게 (kg)')
    parser.add_argument('--distance', type=float, default=0.165, help='4번 관절 축에서 웍 중심까지 (m)')
    parser.add_argument('--center', type=float, nargs=2, default=(0.28, 0.15), metavar=('X', 'Z'),
                        help='웍 중심의 기준 위치: 1번 관절 축에서 앞으로, 테이블에서 위로 (m)')
    parser.add_argument('--gap', type=float, default=0.015, help='조각이 웍 바닥에서 떠야 하는 높이 (m)')
    parser.add_argument('--rim-margin', type=float, default=0.010, help='착지점과 테두리 사이에 남길 거리 (m)')
    parser.add_argument('--max-shift', type=float, default=0.010, help='한 번 뜰 때 착지점이 출발점에서 벗어나도 되는 거리 (m)')
    parser.add_argument('--max-tilt', type=float, default=20.0, help='웍 기울임 한계 (도)')
    parser.add_argument('--bottom', type=float, default=0.047, help='웍 바닥이 내려갈 수 있는 가장 낮은 높이 (m)')
    parser.add_argument('--freq-min', type=float, default=2.0, help='탐색할 가장 낮은 주파수 (Hz)')
    parser.add_argument('--freq-max', type=float, default=3.5, help='탐색할 가장 높은 주파수 (Hz)')
    parser.add_argument('--freq-step', type=float, default=0.25, help='탐색할 주파수 간격 (Hz)')
    parser.add_argument('--max-amplitude', type=float, nargs=3, default=(9.0, 15.0, 20.0),
                        metavar=('J2', 'J3', 'J4'), help='관절별 진폭 상한 (도)')
    limits = parser.parse_args()
    limits.max_tilt = math.radians(limits.max_tilt)

    mass, distance = limits.mass, limits.distance
    try:
        base = base_pose(*limits.center, distance)
    except ValueError as error:
        parser.error(str(error))
    print(f'웍 {mass * 1000:.0f} g, 4번 관절 축에서 웍 중심까지 {distance * 1000:.0f} mm, '
          f'웍 중심 ({limits.center[0] * 1000:.0f}, {limits.center[1] * 1000:.0f}) mm')
    print(f'요구: 조각이 {limits.gap * 1000:.0f} mm 이상 뜨고, 출발점에서 {limits.max_shift * 1000:.0f} mm 이내, '
          f'테두리에서 {limits.rim_margin * 1000:.0f} mm 이상 안쪽에 떨어진다. '
          f'기울임 {math.degrees(limits.max_tilt):.0f}° 이하, 웍 바닥 높이 {limits.bottom * 1000:.0f} mm 이상.')

    describe('비교용 궤적: 진폭 3:6:9, 2.5 Hz, 하강 가속도 1.3배',
             *reference_motion(base, mass, distance), base)

    print('\n[주파수별 최적 궤적]')
    print('  주파수   진폭 2번/3번/4번      위상 2번/3번/4번    뜬 높이   모터 부하 2번/3번/4번')
    best = None
    for freq in np.arange(limits.freq_min, limits.freq_max + 1e-9, limits.freq_step):
        params = optimize(freq, base, mass, distance, limits)
        result, feasible = simulate(params, base, mass, distance, limits)
        if not feasible:
            print(f'  {freq:.2f} Hz  요구를 만족하는 궤적 없음')
            continue
        if best is None or result['load'].max() < best[1]['load'].max():
            best = params, result
        print('  {:.2f} Hz  ±{:4.1f}° ±{:4.1f}° ±{:4.1f}°   {} {} {}   {:3.0f} mm    {:4.1f}% {:4.1f}% {:4.1f}%'.format(
            freq, *np.degrees(params[1:4]), *phase_text(params),
            result['gap'].min() * 1000, *(result['load'] * 100)))
    if best is None:
        print('\n요구를 모두 만족하는 궤적을 찾지 못했습니다.')
        return
    describe('모터 부하가 가장 작은 궤적', *best, base)


if __name__ == '__main__':
    main()
