"""Physics loop shared by hand control, scripted demos, recording and policy roll-outs.

Command path, as on the real table (PLAN.md 3.4, SPEC-300):

    leader joint values (or checked policy targets)
        -> collision guard (omx_collision_guard.arbiter.Arbiter, the same code the ROS node runs)
        -> follower position servos

The control tick runs at CONTROL_HZ. Joint order everywhere is scripts/dual_arm.py
DUAL_JOINTS: left joint1..gripper_joint_1, then right.
"""
from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

from .scene import ARMS, JOINTS, START_POSE, SceneConfig, build_model
from omx_collision_guard.arbiter import Arbiter  # noqa: E402
from omx_collision_guard.layout import load as load_guard  # noqa: E402
from dual_arm import DUAL_JOINTS  # noqa: E402

CONTROL_HZ = 100
REJOIN_MAX_DIFF = 0.5     # rad, the connect check of ./omx start (connect_max_diff)


@dataclass
class GuardEvent:
    """One collision guard decision that did not pass a command, like /collision_guard/events."""
    time: float
    arm: str
    kind: str          # 'reject' or 'stop'
    reason: str


@dataclass
class TowelPlacement:
    """Shift and turn of the flat towel from its marked place (mm, degrees)."""
    dx: float = 0.0
    dy: float = 0.0
    yaw_deg: float = 0.0


@dataclass
class _Index:
    follower_qpos: np.ndarray = field(default=None)
    follower_qvel: np.ndarray = field(default=None)
    follower_ctrl: np.ndarray = field(default=None)
    finger2_ctrl: np.ndarray = field(default=None)
    leader_qpos: np.ndarray = field(default=None)
    leader_ctrl: np.ndarray = field(default=None)
    leader2_ctrl: np.ndarray = field(default=None)
    leader2_qpos: np.ndarray = field(default=None)
    finger2_qpos: np.ndarray = field(default=None)


class TowelSim:

    def __init__(self, cfg: SceneConfig | None = None, guard: bool = True):
        self.cfg = cfg or SceneConfig()
        self.model = build_model(self.cfg)
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.substeps = max(1, int(round(1.0 / CONTROL_HZ / m.opt.timestep)))
        self.ix = self._index()
        self.layout = load_guard(self.cfg.guard_file, list(ARMS))
        self.use_guard = guard
        self.events: list[GuardEvent] = []
        self.nx, self.ny = self.cfg.grid()
        n = self.nx * self.ny
        self.corner_ids = {'near_left': 0, 'far_left': self.ny - 1,
                           'near_right': (self.nx - 1) * self.ny, 'far_right': n - 1}
        body0 = m.flex_vertbodyid[m.flex_vertadr[0]]
        self.vert_body = np.array(m.flex_vertbodyid[m.flex_vertadr[0]:m.flex_vertadr[0] + n])
        self.vert_qpos = np.array([m.jnt_qposadr[m.body_jntadr[b]] for b in self.vert_body])
        assert m.body_jntnum[body0] == 3, 'flex vertices are expected to have 3 slide joints'
        self.reset()

    # ---------------------------------------------------------------- setup

    def _index(self):
        m = self.model
        ix = _Index()

        def jq(name):
            return m.jnt_qposadr[m.joint(name).id]

        def jv(name):
            return m.jnt_dofadr[m.joint(name).id]

        def act(name):
            return m.actuator(name).id

        ix.follower_qpos = np.array([jq(f'{a}/{j}') for a in ARMS for j in JOINTS])
        ix.follower_qvel = np.array([jv(f'{a}/{j}') for a in ARMS for j in JOINTS])
        ix.follower_ctrl = np.array([act(f'{a}/{j}') for a in ARMS for j in JOINTS])
        ix.finger2_ctrl = np.array([act(f'{a}/gripper_joint_2') for a in ARMS])
        ix.finger2_qpos = np.array([jq(f'{a}/gripper_joint_2') for a in ARMS])
        if self.cfg.leaders:
            ix.leader_qpos = np.array([jq(f'leader_{a}/{j}') for a in ARMS for j in JOINTS])
            ix.leader_ctrl = np.array([act(f'leader_{a}/{j}') for a in ARMS for j in JOINTS])
            ix.leader2_ctrl = np.array([act(f'leader_{a}/gripper_joint_2') for a in ARMS])
            ix.leader2_qpos = np.array([jq(f'leader_{a}/gripper_joint_2') for a in ARMS])
        return ix

    def reset(self, placement: TowelPlacement | None = None, pose=None, settle: float = 0.3):
        """Followers and leaders at the start pose (or pose, 12 values), towel flat on its mark."""
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)
        q = np.tile(START_POSE, 2) if pose is None else np.asarray(pose, float)
        d.qpos[self.ix.follower_qpos] = q
        d.qpos[self.ix.finger2_qpos] = q[[5, 11]]
        self._set_follower_ctrl(q)
        if self.cfg.leaders:
            d.qpos[self.ix.leader_qpos] = q
            d.qpos[self.ix.leader2_qpos] = q[[5, 11]]
            self.set_leader_targets(q)
        if placement is not None:
            self._place_towel(placement)
        mujoco.mj_forward(m, d)
        self.time0 = d.time
        self.events = []
        self.last_command = q.copy()
        self.arbiter = Arbiter(self.layout, REJOIN_MAX_DIFF) if self.use_guard else None
        self._feed_states()
        self.advance(int(settle * CONTROL_HZ))

    def _place_towel(self, p: TowelPlacement):
        d = self.data
        mujoco.mj_forward(self.model, d)
        xy = d.flexvert_xpos[:, :2].copy()
        centre = xy.mean(axis=0)
        a = math.radians(p.yaw_deg)
        rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        new = (xy - centre) @ rot.T + centre + np.array([p.dx, p.dy]) / 1000.0
        delta = new - xy
        d.qpos[self.vert_qpos] += delta[:, 0]
        d.qpos[self.vert_qpos + 1] += delta[:, 1]

    # ---------------------------------------------------------------- state

    def snapshot(self) -> dict:
        """Everything a later restore() needs to go on exactly as from here (MjData copy, guard state)."""
        return {'data': copy.copy(self.data), 'time0': self.time0, 'events': list(self.events),
                'last_command': self.last_command.copy(), 'arbiter': copy.deepcopy(self.arbiter)}

    def restore(self, snap: dict):
        """Back to a snapshot(); the snapshot stays usable for further restores."""
        self.data = copy.copy(snap['data'])
        self.time0 = snap['time0']
        self.events = list(snap['events'])
        self.last_command = snap['last_command'].copy()
        self.arbiter = copy.deepcopy(snap['arbiter'])

    @property
    def now(self) -> float:
        return self.data.time - self.time0

    def follower_q(self) -> np.ndarray:
        return self.data.qpos[self.ix.follower_qpos].copy()

    def follower_qd(self) -> np.ndarray:
        return self.data.qvel[self.ix.follower_qvel].copy()

    def leader_q(self) -> np.ndarray:
        return self.data.qpos[self.ix.leader_qpos].copy()

    def towel_vertices(self) -> np.ndarray:
        """(N, 3) vertex positions in metres, index = ix * ny + iy."""
        return self.data.flexvert_xpos.copy()

    def tcp(self, arm: str) -> np.ndarray:
        return self.data.site(f'{arm}/tcp').xpos.copy()

    # ---------------------------------------------------------------- control

    def set_leader_targets(self, q12):
        q12 = np.asarray(q12, float)
        self.data.ctrl[self.ix.leader_ctrl] = q12
        self.data.ctrl[self.ix.leader2_ctrl] = q12[[5, 11]]

    def _set_follower_ctrl(self, q12):
        self.data.ctrl[self.ix.follower_ctrl] = q12
        self.data.ctrl[self.ix.finger2_ctrl] = q12[[5, 11]]

    def _feed_states(self):
        if self.arbiter is None:
            return
        q = self.follower_q()
        for k, arm in enumerate(ARMS):
            self.arbiter.joint_states(arm, list(JOINTS), q[6 * k:6 * k + 6], self.now)

    def command(self, q12) -> list[GuardEvent]:
        """Send one 12-joint target to the followers through the collision guard."""
        q12 = np.asarray(q12, float)
        now = self.now
        new = []
        ctrl = self.data.ctrl[self.ix.follower_ctrl].copy()
        if self.arbiter is None:
            ctrl = q12.copy()
        else:
            self._feed_states()
            for k, arm in enumerate(ARMS):
                part = q12[6 * k:6 * k + 6]
                verdict = self.arbiter.command(arm, list(JOINTS), [(part, 0.0)], now)
                if verdict.forward:
                    ctrl[6 * k:6 * k + 6] = part
                else:
                    if verdict.hold is not None:
                        ctrl[6 * k:6 * k + 5] = verdict.hold[:5]
                    new.append(GuardEvent(now, arm, 'reject', verdict.reason or ''))
            stop = self.arbiter.monitor(now)
            if stop is not None:
                for k, arm in enumerate(ARMS):
                    if arm in stop.holds:
                        ctrl[6 * k:6 * k + 5] = stop.holds[arm][:5]
                new.append(GuardEvent(now, 'both', 'stop', stop.message))
        self._set_follower_ctrl(ctrl)
        self.last_command = q12.copy()
        self.events += new
        return new

    def advance(self, ticks: int = 1, source=None):
        """Run ticks control periods. source(sim) -> 12 targets or None (keep the last command)."""
        for _ in range(ticks):
            if source is not None:
                target = source(self)
                if target is not None:
                    self.command(target)
            mujoco.mj_step(self.model, self.data, self.substeps)
            if not np.all(np.isfinite(self.data.qpos)):
                raise FloatingPointError('simulation diverged')


class Cameras:
    """Offscreen top and side images (RGB uint8)."""

    def __init__(self, sim: TowelSim):
        self.sim = sim
        # one renderer per image size of sim/cameras.yaml
        self.sizes = {n: (c.height, c.width) for n, c in sim.cfg.cameras.items()}
        self.renderers = {hw: mujoco.Renderer(sim.model, *hw) for hw in set(self.sizes.values())}
        self.option = mujoco.MjvOption()
        # The real cameras do not see the leaders or the operator (PLAN.md 3.5).
        self.option.geomgroup[:] = 1
        self.option.geomgroup[1] = 0   # leader shadows
        self.option.geomgroup[3] = 0   # collision boxes

    def grab(self, name: str) -> np.ndarray:
        r = self.renderers[self.sizes[name]]
        r.update_scene(self.sim.data, name, scene_option=self.option)
        return r.render().copy()

    def close(self):
        for r in self.renderers.values():
            r.close()
