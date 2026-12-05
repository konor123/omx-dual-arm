"""Print the floor guard state once (./omx status): per set, the measured height above the floor."""
import json
import sys
import time

WAIT = 2.0   # s to wait for /floor_guard/state


def lines(state):
    out = []
    for name, entry in sorted(state.get('sets', {}).items()):
        measured = entry.get('measured_mm')
        height = '관절 상태 없음' if measured is None else f'{measured:.1f} mm'
        text = (f'{name}: 바닥까지 {height} (제한 {entry.get("margin_mm")} mm, '
                f'바닥 높이 {entry.get("floor_mm")} mm), 올려 보낸 명령 {entry.get("lifted", 0)}개')
        if entry.get('last_lift_mm') is not None:
            text += f', 마지막으로 {entry["last_lift_mm"]} mm 올림'
        out.append(text)
    return out


def main():
    import rclpy
    from std_msgs.msg import String

    from .node import STATE_TOPIC

    rclpy.init()
    node = rclpy.create_node('floor_guard_status')
    got = []
    node.create_subscription(String, STATE_TOPIC, lambda msg: got.append(msg.data), 10)
    end = time.monotonic() + WAIT
    while not got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()
    if not got:
        print(f'{STATE_TOPIC} 를 {WAIT:g}초 안에 받지 못했습니다.')
        sys.exit(1)
    for line in lines(json.loads(got[-1])):
        print(line)


if __name__ == '__main__':
    main()
