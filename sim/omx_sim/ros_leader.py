"""Drive the simulated followers from the real leaders (arm PC) or from a recorded file.

On the arm PC with the leaders up (`./omx start`, or only the leaders), this
subscribes to the leader topics of launch/omx_dual_ai.launch.py:

    /<arm>/leader/joint_trajectory   (default: the command the real follower gets)
    /<arm>/leader/joint_states       (--topic states: the leader joint positions)

and sends them to the simulated followers through the collision guard. Without ROS
(--replay FILE) it plays a JSON-lines record: one message per line,

    {"t": 0.01, "arm": "left", "name": ["joint1", ...], "position": [...]}

Messages are picked by joint name with scripts/dual_relay.py select_joints, the
relay the real omx_dual recording uses. rclpy is imported only in ROS mode.

    sim/run.sh ros-leader                       # needs a sourced ROS 2 environment
    sim/run.sh ros-leader --replay leaders.jsonl --record sim/out/ds_ros
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

from dual_arm import ARMS, JOINTS  # noqa: E402
from dual_relay import select_joints  # noqa: E402


def topic(arm: str, kind: str) -> str:
    return f'/{arm}/leader/joint_trajectory' if kind == 'trajectory' else f'/{arm}/leader/joint_states'


class LeaderStream:
    """Latest six leader values per arm, in JOINTS order."""

    def __init__(self):
        self.latest = {arm: None for arm in ARMS}
        self.dropped = 0

    def feed(self, arm: str, names, positions) -> bool:
        try:
            index = select_joints(list(names), list(positions))
        except ValueError:
            self.dropped += 1
            return False
        self.latest[arm] = np.array([float(positions[i]) for i in index])
        return True

    def targets(self):
        if any(v is None for v in self.latest.values()):
            return None
        return np.concatenate([self.latest[a] for a in ARMS])


def read_replay(path):
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if line:
                m = json.loads(line)
                yield float(m['t']), m['arm'], m['name'], m['position']


def run_replay(sim, path, recorder=None, viewer=None):
    """Feed the record in time order; the sim advances to each message time."""
    from .env import CONTROL_HZ
    stream = LeaderStream()
    for t, arm, names, positions in read_replay(path):
        while sim.now < t:
            tg = stream.targets()
            if tg is not None:
                sim.set_leader_targets(tg)
            sim.advance(1, lambda s: s.leader_q() if stream.targets() is not None else None)
            if recorder is not None:
                recorder.tick()
            if viewer is not None:
                viewer.sync()
        if arm in ARMS:
            stream.feed(arm, names, positions)
    return stream


def main(argv=None):  # pragma: no cover - needs ROS for the live mode
    from .env import CONTROL_HZ, TowelSim
    from .scene import SceneConfig

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--replay', help='JSON-lines record instead of ROS')
    ap.add_argument('--topic', choices=('trajectory', 'states'), default='trajectory')
    ap.add_argument('--record', metavar='DATASET_DIR')
    ap.add_argument('--task', default='Fold the towel in half (T1)')
    ap.add_argument('--cameras', default=None, help='camera file (default sim/cameras.yaml)')
    ap.add_argument('--seconds', type=float, default=0.0, help='ROS mode: stop after this long (0 = Ctrl+C)')
    a = ap.parse_args(argv)
    sim = TowelSim(SceneConfig(**({'cameras_file': os.path.abspath(a.cameras)} if a.cameras else {})))
    recorder = None
    if a.record:
        from .record import EpisodeRecorder
        recorder = EpisodeRecorder(a.record, sim, a.task)
        recorder.start(source='ros_leader' if not a.replay else 'replay')
    if a.replay:
        stream = run_replay(sim, a.replay, recorder)
        print(f'재생 끝: {sim.now:.1f} s, 버린 메시지 {stream.dropped}개, 충돌 방지 사건 {len(sim.events)}건')
    else:
        import rclpy
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        rclpy.init()
        node = rclpy.create_node('omx_sim_leader')
        stream = LeaderStream()
        for arm in ARMS:
            if a.topic == 'trajectory':
                node.create_subscription(JointTrajectory, topic(arm, a.topic),
                                         lambda m, arm=arm: m.points and stream.feed(arm, m.joint_names, m.points[-1].positions), 10)
            else:
                node.create_subscription(JointState, topic(arm, a.topic),
                                         lambda m, arm=arm: stream.feed(arm, m.name, m.position), 10)
        import time
        t0 = time.time()
        try:
            while rclpy.ok() and (a.seconds <= 0 or time.time() - t0 < a.seconds):
                rclpy.spin_once(node, timeout_sec=0.0)
                tg = stream.targets()
                if tg is not None:
                    sim.set_leader_targets(tg)
                sim.advance(1, lambda s: s.leader_q() if stream.targets() is not None else None)
                if recorder is not None:
                    recorder.tick()
                lag = sim.now - (time.time() - t0)
                if lag > 0:
                    time.sleep(lag)
        except KeyboardInterrupt:
            pass
        node.destroy_node()
        rclpy.shutdown()
    if recorder is not None:
        print(recorder.stop(save=True))
        recorder.close()
    return 0


if __name__ == '__main__':  # pragma: no cover
    sys.exit(main())
