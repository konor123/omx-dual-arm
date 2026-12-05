"""Floor guard node: keeps every follower command above the floor.

Commands for follower <set> arrive on /<set>/leader/joint_trajectory (the
leader, Cyclo Intelligence inference, the policy gate, ./omx pose) and leave
on the --output topic: the follower's arm_controller, or the collision guard
when that runs. A commanded pose whose lowest point is below floor + margin
is lifted straight up to that height (floor.py), so the follower slides along
the floor instead of pressing into it. Points that are lifted lose their
velocities and accelerations.

/floor_guard/state (std_msgs/String) is JSON every 0.5 s: per set the limit,
the measured height of the lowest point above the floor (mm, from the joint
states), how many commands were lifted, and the last lift.
"""
import argparse
import json
import sys
import time

from builtin_interfaces.msg import Duration
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from .config import MM, load
from .floor import FloorFilter

STATE_TOPIC = '/floor_guard/state'
STATUS_PERIOD = 0.5
LOG_PERIOD = 1.0
BYPASS_WARNING = 60.0


def input_topic(name):
    return f'/{name}/leader/joint_trajectory'


def seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


def duration(value):
    sec = int(value // 1)
    return Duration(sec=sec, nanosec=min(999999999, int(round((value - sec) * 1e9))))


def lifted_message(msg, result):
    out = JointTrajectory()
    out.header = msg.header
    out.joint_names = list(result.joint_names)
    out.points = [JointTrajectoryPoint(positions=[float(p) for p in positions],
                                       time_from_start=duration(t))
                  for positions, t, _ in result.points]
    return out


class FloorGuard(Node):

    def __init__(self, limits, output):
        super().__init__('floor_guard')
        self.filters = {name: FloorFilter(*limit) for name, limit in limits.items()}
        self.output = {name: output.format(set=name) for name in limits}
        self.out = {}
        self.stats = {name: {'measured_mm': None, 'lifted': 0, 'last_lift_mm': None,
                             'last_lift_time': None} for name in limits}
        self.last_log = {name: -LOG_PERIOD for name in limits}
        self.unsaid = {name: None for name in limits}
        self.warned_bypass = {}
        for name in limits:
            self.create_subscription(
                JointState, f'/{name}/joint_states',
                lambda msg, n=name: self.on_states(n, msg), 10)
            self.create_subscription(
                JointTrajectory, input_topic(name),
                lambda msg, n=name: self.on_command(n, msg), 10)
            self.out[name] = self.create_publisher(JointTrajectory, self.output[name], 10)
        self.state_pub = self.create_publisher(String, STATE_TOPIC, 10)
        self.create_timer(STATUS_PERIOD, self.on_status)
        for name, f in self.filters.items():
            self.get_logger().info(
                f'{name}: {input_topic(name)} -> {self.output[name]}. Commands stay '
                f'{f.margin / MM:g} mm above the floor ({f.floor / MM:g} mm from the base bottom).')

    def on_states(self, name, msg):
        height = self.filters[name].joint_states(list(msg.name), list(msg.position))
        if height is not None:
            self.stats[name]['measured_mm'] = round(height / MM, 1)

    def on_command(self, name, msg):
        points = [(list(p.positions), seconds(p.time_from_start)) for p in msg.points]
        result = self.filters[name].command(list(msg.joint_names), points)
        now = time.monotonic()
        if result.dropped:
            self.say(name, now, True, f'{name}: command not sent: {result.dropped}')
            return
        if not result.changed:
            self.out[name].publish(msg)
            self.flush(name, now)
            return
        self.out[name].publish(lifted_message(msg, result))
        stats = self.stats[name]
        stats['lifted'] += 1
        stats['last_lift_mm'] = round(result.lifted / MM, 1)
        stats['last_lift_time'] = self.get_clock().now().nanoseconds * 1e-9
        if result.how == 'hold':
            text = f'{name}: no pose above the floor near the command; holding the last safe pose'
        else:
            text = (f'{name}: command was {result.lifted / MM:.1f} mm too low; '
                    f'lifted to {self.filters[name].margin / MM:g} mm above the floor')
        self.say(name, now, result.how == 'hold', text)

    def say(self, name, now, warning, text):
        """Log at most once per LOG_PERIOD per set; a waiting message is replaced by a newer one."""
        self.unsaid[name] = (warning, text)
        self.flush(name, now)

    def flush(self, name, now):
        if self.unsaid[name] is None or now - self.last_log[name] < LOG_PERIOD:
            return
        warning, text = self.unsaid[name]
        self.unsaid[name], self.last_log[name] = None, now
        (self.get_logger().warning if warning else self.get_logger().info)(text)

    def on_status(self):
        now = time.monotonic()
        sets = {}
        for name, f in self.filters.items():
            self.flush(name, now)
            sets[name] = {'floor_mm': round(f.floor / MM, 1), 'margin_mm': round(f.margin / MM, 1),
                          **self.stats[name]}
            others = [info.node_name for info in self.get_publishers_info_by_topic(self.output[name])
                      if info.node_name != self.get_name()]
            if others and now - self.warned_bypass.get(name, -BYPASS_WARNING) >= BYPASS_WARNING:
                self.get_logger().warning(
                    f'{", ".join(others)} publish to {self.output[name]} directly. '
                    'Those commands are not kept above the floor.')
                self.warned_bypass[name] = now
        self.state_pub.publish(String(data=json.dumps({'sets': sets})))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--floor-file', default='')
    parser.add_argument('--sets', required=True, help='comma separated set names')
    parser.add_argument('--output', default='/{set}/arm_controller/joint_trajectory',
                        help='output topic; {set} is replaced by the set name')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    try:
        limits = load(args.floor_file, [n for n in args.sets.split(',') if n])
    except ValueError as error:
        print(error, file=sys.stderr)
        sys.exit(2)

    rclpy.init()
    node = FloorGuard(limits, args.output)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
