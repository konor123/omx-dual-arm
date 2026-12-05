"""Keep every commanded follower pose above the floor.

Heights are measured from the bottom of the follower base (link0 z = 0), which
stands on the floor. The arm is modelled by the extreme vertices of the
upstream OMX-F meshes (points.npz, tools/make_points.py), so the lowest point
is the lowest point of the real parts, not of an enclosing shape.

A pose whose lowest point is below limit (floor + margin) is lifted straight
up: joints 2-4 change so that the joint 4 axis rises by the missing height at
the same reach, with joint2 + joint3 + joint4 kept. Joint 1, joint 5 and the
gripper are not touched, so everything from the wrist on keeps its x, y and
orientation and rises by exactly the missing height. Only motion towards the
floor is taken away; motion sideways, up, and any change of wrist angle or
gripper still reaches the follower. The lifted pose is continuous in the
command, so a command that comes back above the limit is followed again
without a jump.

When the wrist cannot rise that far at the same reach (the arm is stretched
out), it rises as far as the arm reaches and the smallest further change of
joints 2-4 brings the lowest point to the limit; that pose pulls in a little.
"""
import math
import os

import numpy as np

from omx_collision_guard.model import ARM_JOINTS, JOINTS, _FRAMES, frames

POINTS_FILE = os.path.join(os.path.dirname(__file__), 'points.npz')
TOLERANCE = 1e-6          # m below the limit still taken as at the limit
SWEEP_STEP = 0.05         # rad between the poses checked between two trajectory points
_PITCH = (1, 2, 3)        # joint2, joint3, joint4 in JOINTS order
_SHOULDER = np.array([_FRAMES[1][1][0], _FRAMES[1][1][2]])   # joint2 in the link1 x-z plane
_UPPER = np.array([_FRAMES[2][1][0], _FRAMES[2][1][2]])      # joint2 -> joint3
_FORE = np.array([_FRAMES[3][1][0], _FRAMES[3][1][2]])       # joint3 -> joint4
_L1 = float(np.linalg.norm(_UPPER))
_L2 = float(np.linalg.norm(_FORE))
_ELBOW = math.atan2(_UPPER[1], _UPPER[0])
assert abs(_FORE[1]) < 1e-12, 'the forearm is taken to lie along x of link3'


def _load_points():
    data = np.load(POINTS_FILE)
    frame_index, rows = [], []
    for key in sorted(data.files):
        points = data[key]
        frame_index.append(int(key.removeprefix('link')))
        rows.append(points)
    return frame_index, rows


_FRAME_INDEX, _POINTS = _load_points()


def lowest(q):
    """Height (N,) of the lowest point of the arm above the base bottom, for poses q (N, 6)."""
    poses = frames(np.eye(4), q)
    low = np.full(len(poses), np.inf)
    for frame, points in zip(_FRAME_INDEX, _POINTS):
        z = poses[:, frame, 2, :3] @ points.T + poses[:, frame, 2, 3:4]
        low = np.minimum(low, z.min(axis=1))
    return low


def _rotate(theta, v):
    """A link1 x-z plane vector rotated about the y axis by theta (as the URDF joints turn)."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([v[0] * c + v[1] * s, -v[0] * s + v[1] * c])


def _wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def lift(q, dz):
    """q with the joint 4 axis dz higher at the same reach and wrist angle, or None if out of reach."""
    q2, q3, q4 = (float(q[i]) for i in _PITCH)
    reach = _rotate(q2, _UPPER + _rotate(q3, _FORE))      # joint2 -> joint4
    target = reach + np.array([0.0, dz])
    cos_elbow = (target @ target - _L1 ** 2 - _L2 ** 2) / (2 * _L1 * _L2)
    if abs(cos_elbow) > 1.0:
        return None
    side = 1.0 if _wrap(q3 + _ELBOW) >= 0 else -1.0       # stay on the commanded elbow side
    new_q3 = side * math.acos(cos_elbow) - _ELBOW
    new_q3 = q3 + _wrap(new_q3 - q3)
    arm = _UPPER + _rotate(new_q3, _FORE)
    new_q2 = math.atan2(arm[1], arm[0]) - math.atan2(target[1], target[0])
    new_q2 = q2 + _wrap(new_q2 - q2)
    out = np.array(q, float)
    out[1], out[2], out[3] = new_q2, new_q3, q2 + q3 + q4 - new_q2 - new_q3
    return out


def _shift(q, limit, steps=20, delta=1e-5):
    """Smallest change of joints 2-4 that brings the lowest point to limit, or None."""
    out = np.array(q, float)
    for _ in range(steps):
        h = lowest(out[None])[0]
        if h >= limit - TOLERANCE:
            return out
        probe = np.repeat(out[None], len(_PITCH), axis=0)
        for k, joint in enumerate(_PITCH):
            probe[k, joint] += delta
        grad = (lowest(probe) - h) / delta
        norm = grad @ grad
        if norm < 1e-12:
            return None
        out[list(_PITCH)] += grad * (limit + TOLERANCE - h) / norm
    return out if lowest(out[None])[0] >= limit - TOLERANCE else None


def project(q, limit):
    """(pose, how) for one commanded pose q (6,).

    how is None when q is already above limit, 'lift' or 'shift' when q was
    changed, and the pose is None when no pose above limit was found.
    """
    q = np.asarray(q, float)
    h = lowest(q[None])[0]
    if h >= limit - TOLERANCE:
        return q, None
    dz, start = limit - h, q
    for _ in range(5):
        out = lift(q, dz)
        if out is None:
            # Out of reach: rise as far as the arm reaches, then shift from there,
            # so the result stays continuous where lifting runs out.
            low, high = 0.0, dz
            for _ in range(40):
                middle = (low + high) / 2
                low, high = (middle, high) if lift(q, middle) is not None else (low, middle)
            start = lift(q, low) if low > 0 else start
            break
        start = out
        h = lowest(out[None])[0]
        if h >= limit - TOLERANCE:
            return out, 'lift'
        dz += limit - h
    out = _shift(start, limit)
    return (out, 'shift') if out is not None else (None, None)


class Result:

    def __init__(self, joint_names, points, lifted=0.0, how=None, dropped=None):
        self.joint_names = joint_names   # joint names of the message to send
        self.points = points             # [(positions, seconds from start, original index or None)]
        self.lifted = lifted             # largest height added to a commanded pose, m
        self.how = how                   # None (unchanged), 'lift', 'shift' or 'hold'
        self.dropped = dropped           # why nothing is sent, or None

    @property
    def changed(self):
        return self.how is not None


class FloorFilter:
    """Lifts the commands of one follower above floor + margin (metres)."""

    def __init__(self, floor, margin):
        self.floor = float(floor)
        self.margin = float(margin)
        self.limit = self.floor + self.margin
        self.q = None          # latest measured pose (6,)
        self.last = None       # last pose sent (6,)

    def joint_states(self, names, positions):
        """Take a joint state. Returns the measured height of the lowest point above the floor, or None."""
        index = {n: i for i, n in enumerate(names)}
        q = np.array(self.q if self.q is not None else np.zeros(len(JOINTS)), float)
        for k, joint in enumerate(JOINTS):
            if joint in index and index[joint] < len(positions) and math.isfinite(positions[index[joint]]):
                q[k] = positions[index[joint]]
            elif self.q is None or k < len(ARM_JOINTS):
                return None
        self.q = q
        return float(lowest(q[None])[0]) - self.floor

    def command(self, joint_names, points):
        """Check one trajectory. points is a list of (positions, seconds from start) in joint_names order."""
        if not points:
            return Result(list(joint_names), [], dropped='trajectory has no points')
        unknown = [j for j in joint_names if j not in JOINTS]
        if unknown or len(set(joint_names)) != len(joint_names):
            return Result(list(joint_names), [], dropped=f'unknown or repeated joints {unknown}')
        index = [JOINTS.index(j) for j in joint_names]
        base = self.last if self.last is not None else self.q
        if base is None and len(index) < len(JOINTS):
            return Result(list(joint_names), [], dropped='no joint state yet to fill the joints the command leaves out')

        poses, times = [], []
        for positions, seconds in points:
            if len(positions) != len(index) or not all(math.isfinite(p) for p in positions):
                return Result(list(joint_names), [], dropped='trajectory point is not a full set of numbers')
            pose = np.array(poses[-1] if poses else base if base is not None else np.zeros(len(JOINTS)), float)
            pose[index] = positions
            poses.append(pose)
            times.append(float(seconds))

        out, lifted, kinds = [], 0.0, set()
        for k, (pose, seconds) in enumerate(zip(poses, times)):
            safe, kind = project(pose, self.limit)
            if safe is None:
                fallback = out[-1][0] if out else self.last
                if fallback is None:
                    return Result(list(joint_names), [], dropped='no pose above the floor found')
                safe, kind = fallback.copy(), 'hold'
            if kind is not None:
                kinds.add(kind)
                lifted = max(lifted, float(lowest(safe[None])[0] - lowest(pose[None])[0]))
            if out:
                between = self._between(out[-1][0], times[k - 1], safe, seconds)
                if between:
                    kinds.add('lift')
                    out += between
            out.append((safe, seconds, k))
        self.last = out[-1][0]

        if not kinds:
            return Result(list(joint_names), [(list(p), t, k) for (p, t), k in zip(points, range(len(points)))])
        how = next(k for k in ('hold', 'shift', 'lift') if k in kinds)
        names = list(joint_names) + [JOINTS[j] for j in _PITCH if JOINTS[j] not in joint_names]
        columns = [JOINTS.index(n) for n in names]
        return Result(names, [(list(p[columns]), t, k) for p, t, k in out], lifted, how)

    def _between(self, q0, t0, q1, t1):
        """Lifted poses between two trajectory points where the straight joint path dips below the limit."""
        steps = int(np.ceil(np.max(np.abs(q1 - q0)) / SWEEP_STEP))
        if steps < 2:
            return []
        fractions = np.arange(1, steps) / steps
        poses = q0 + (q1 - q0) * fractions[:, None]
        if lowest(poses).min() >= self.limit - TOLERANCE:
            return []
        added = []
        for f, pose in zip(fractions, poses):
            safe, _ = project(pose, self.limit)
            if safe is not None:
                added.append((safe, t0 + (t1 - t0) * f, None))
        return added
