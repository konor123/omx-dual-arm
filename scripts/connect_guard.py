#!/usr/bin/env python3
"""Wait until a leader arm is close to its follower.

Exits 0 once every checked joint of the leader is within --max-diff of the
follower. Exits 1 on timeout. The launch file connects the leader to the
follower only after exit 0, so the follower does not jump.
"""
import argparse
import math
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ConnectGuard(Node):

    def __init__(self, args):
        super().__init__('connect_guard')
        self.joints = args.joints
        self.max_diff = args.max_diff
        self.deadline = self.get_clock().now().nanoseconds + int(args.timeout * 1e9)
        self.leader = {}
        self.follower = {}
        self.matches = 0
        self.result = None
        self.create_subscription(
            JointState, args.leader_states, lambda m: self.store(self.leader, m), 10)
        self.create_subscription(
            JointState, args.follower_states, lambda m: self.store(self.follower, m), 10)
        self.create_timer(0.2, self.check)
        self.ticks = 0

    @staticmethod
    def store(target, msg):
        for name, position in zip(msg.name, msg.position):
            target[name] = position

    def check(self):
        self.ticks += 1
        if self.get_clock().now().nanoseconds > self.deadline:
            self.get_logger().error('Leader and follower did not match in time. Not connected.')
            self.result = 1
            return
        missing = [j for j in self.joints if j not in self.leader or j not in self.follower]
        if missing:
            if self.ticks % 10 == 0:
                self.get_logger().info(f'Waiting for joint states of {missing}')
            return
        diffs = {j: self.leader[j] - self.follower[j] for j in self.joints}
        far = {j: d for j, d in diffs.items() if abs(d) > self.max_diff}
        if not far:
            self.matches += 1
            if self.matches >= 3:
                self.get_logger().info('Leader matches the follower. Connecting.')
                self.result = 0
            return
        self.matches = 0
        if self.ticks % 10 == 0:
            parts = []
            for joint, diff in far.items():
                turns = round(diff / (2 * math.pi))
                note = ' (about a full turn)' if turns and abs(diff - turns * 2 * math.pi) < self.max_diff else ''
                parts.append(f'{joint} {diff:+.2f} rad{note}')
            self.get_logger().info(
                f'Move the leader to the follower pose. Leader minus follower: {", ".join(parts)}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--leader-states', required=True)
    parser.add_argument('--follower-states', required=True)
    parser.add_argument('--joints', nargs='+', required=True)
    parser.add_argument('--max-diff', type=float, required=True)
    parser.add_argument('--timeout', type=float, required=True)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = ConnectGuard(args)
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    result = 1 if node.result is None else node.result
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(result)


if __name__ == '__main__':
    main()
