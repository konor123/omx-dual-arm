"""One trial: a source of leader targets (script, person, policy) drives the followers.

Frames are taken every 1/fps s of simulation time. The half fold is judged at the
first frame both grippers are open and away from the towel (SPEC-400 4.4); if
that frame never comes, at the last frame, and the trial fails as not released.
"""
from __future__ import annotations

import time

import numpy as np

from . import fold_check
from .env import CONTROL_HZ, Cameras, TowelSim
from .leader_input import ramp

LEADER_SPEED = 1.5   # rad/s, as in teleop


def judge(sim: TowelSim) -> dict:
    cfg = sim.cfg
    return fold_check.half_fold(sim.towel_vertices(), sim.corner_ids, sim.nx, sim.ny,
                                cfg.mat_x, cfg.mat_y, cfg.towel_width * cfg.towel_depth * 1e-6)


LIFT_MIN_MM = 20.0      # a far corner that never rose this much was not picked up
TRAVEL_MIN_MM = 120.0   # the half fold moves the far corners about 200 mm towards the operator


def stage(r: dict) -> str:
    """Where a trial went wrong (or 'pass'), for the failure table of the evaluation.

    grasp: a far corner never rose LIFT_MIN_MM (not picked up, or dropped at once)
    carry: picked up but not brought TRAVEL_MIN_MM towards the near edge (dropped on the way)
    release: the grippers never opened and backed off 50 mm (cloth caught on the fingers)
    off_mat: towel partly off the mat
    place: carried and released, corners more than 15 mm from the near corners
    pass_dragged: passed when released, but the withdraw dragged a corner beyond 15 mm
    """
    if r.get('fail_reason') == 'guard_stop':
        return 'guard_stop'
    if r['half_fold'] == 'pass':
        return 'pass_dragged' if r['end_worse_corner_mm'] > fold_check.HALF_FOLD_TOL_MM else 'pass'
    if min(r['far_lift_mm']) < LIFT_MIN_MM:
        return 'grasp'
    if min(r['far_travel_mm']) < TRAVEL_MIN_MM:
        return 'carry'
    if r.get('fail_reason') == 'not_released':
        return 'release'
    if not r['on_mat']:
        return 'off_mat'
    return 'place'


def run_trial(sim: TowelSim, leader_fn, duration: float, fps: float | None = None, cams: Cameras | None = None,
              on_frame=None, through_leader: bool = True, max_duration: float | None = None):
    """leader_fn(t, sim) -> 12 targets (or None to keep the last).

    through_leader: the targets drive the leader shadows and the followers follow
    the leader joint values (demonstrations); otherwise they go to the followers
    directly (policy, after the gate). on_frame(sim, images) is called at every frame.
    Returns the result dict.
    """
    fps = fps or sim.cfg.fps
    t_wall = time.time()
    frames = 0
    next_frame = sim.now      # reset() settles the towel first, so the clock does not start at 0
    lt = sim.leader_q() if (through_leader and sim.cfg.leaders) else None
    phase = 0          # 0: not yet open, 1: opened, 2: closed after opening (grasped)
    judged = None
    far = [sim.corner_ids['far_left'], sim.corner_ids['far_right']]
    v0 = sim.towel_vertices()[far]
    lift = np.zeros(2)       # highest rise of each far corner (m)
    travel = np.zeros(2)     # how far each far corner came towards the operator (m)
    ticks = int(round(duration * CONTROL_HZ))
    for _ in range(ticks):
        t = sim.now
        if t + 1e-9 >= next_frame:
            images = {n: cams.grab(n) for n in sim.cfg.cameras} if cams is not None else None
            if on_frame is not None:
                on_frame(sim, images)
            frames += 1
            next_frame += 1.0 / fps
            vf = sim.towel_vertices()[far]
            lift = np.maximum(lift, vf[:, 2] - v0[:, 2])
            travel = np.maximum(travel, v0[:, 1] - vf[:, 1])
            g = sim.follower_q()[[5, 11]]
            if phase == 0 and np.all(g >= fold_check.GRIPPER_OPEN):
                phase = 1
            elif phase == 1 and np.all(g < fold_check.GRIPPER_OPEN):
                phase = 2
            if phase == 2 and judged is None and fold_check.released(
                    [sim.tcp('left'), sim.tcp('right')], g, sim.towel_vertices()):
                judged = dict(judge(sim), judged_at_s=round(t, 2))
        target = leader_fn(t, sim)
        if through_leader:
            if target is not None:
                lt = ramp(lt, target, LEADER_SPEED / CONTROL_HZ)
                sim.set_leader_targets(lt)
            sim.advance(1, lambda s: s.leader_q())
        else:
            sim.advance(1, (lambda s: target) if target is not None else None)
    if judged is None:
        judged = dict(judge(sim), judged_at_s=round(sim.now, 2))
        judged['half_fold'] = 'fail'
        judged['fail_reason'] = 'not_released'
    stopped = any(e.kind == 'stop' for e in sim.events)
    if stopped and judged['half_fold'] == 'pass':
        judged['half_fold'] = 'fail'
        judged['fail_reason'] = 'guard_stop'
    end = judge(sim)
    judged.update({
        'far_lift_mm': [round(float(x) * 1000, 1) for x in lift],
        'far_travel_mm': [round(float(x) * 1000, 1) for x in travel],
        'end_worse_corner_mm': round(max(end['edge_err_left_mm'], end['edge_err_right_mm']), 1),
    })
    judged['stage'] = stage(judged)
    judged.update({
        'frames': frames,
        'sim_s': round(sim.now, 2),
        'wall_s': round(time.time() - t_wall, 1),
        'guard_rejects': sum(e.kind == 'reject' for e in sim.events),
        'guard_stops': sum(e.kind == 'stop' for e in sim.events),
    })
    return judged
