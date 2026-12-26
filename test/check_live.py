"""Check all eight live streams during a common acquisition interval."""

import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

SIDES = ('left', 'right')
TOPICS = ('rectify', 'force', 'force_norm', 'force_resultant')


def main():
    rclpy.init()
    node = rclpy.create_node('check_xense_live')
    stamps = {(side, topic): [] for side in SIDES for topic in TOPICS}
    previous = {}
    ages = {side: {} for side in SIDES}

    def check(side, topic, msg):
        received = time.time_ns()
        history = stamps[side, topic]
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        assert msg.header.frame_id == f'xense_{side}_link'
        assert stamp > 0 and (not history or stamp > history[-1]), (side, topic, stamp)
        if topic == 'force_resultant':
            f, t = msg.wrench.force, msg.wrench.torque
            assert np.isfinite([f.x, f.y, f.z, t.x, t.y, t.z]).all()
        else:
            color = topic == 'rectify'
            layout = (700, 400, 'bgr8', 1200) if color else (35, 20, '32FC3', 240)
            assert (msg.height, msg.width, msg.encoding, msg.step) == layout
            assert not msg.is_bigendian and len(msg.data) == msg.height * msg.step
            if color:
                assert msg.data != previous.get(side), f'{side}: duplicate Rectify'
                previous[side] = msg.data
                ages[side][stamp] = (received - stamp) / 1e6
            else:
                assert np.isfinite(np.frombuffer(msg.data, '<f4')).all()
        history.append(stamp)

    for side, topic in stamps:
        kind = WrenchStamped if topic == 'force_resultant' else Image
        node.create_subscription(kind, f'/xense/{side}/{topic}',
                                 lambda msg, s=side, k=topic: check(s, k, msg),
                                 qos_profile_sensor_data)
    deadline = time.monotonic() + 60
    while True:
        if time.monotonic() >= deadline:
            raise TimeoutError({key: len(v) for key, v in stamps.items()})
        rclpy.spin_once(node, timeout_sec=0.2)
        if all(stamps.values()):
            start = max(v[0] for v in stamps.values())
            end = min(v[-1] for v in stamps.values())
            if end - start >= 20 * 10**9:
                break

    for side in SIDES:
        streams = [[t for t in stamps[side, key] if start <= t <= end] for key in TOPICS]
        times = streams[0]
        assert times and all(v == times for v in streams), (side, list(map(len, streams)))
        hz = (len(times) - 1) * 1e9 / (times[-1] - times[0])
        latency = np.percentile([ages[side][t] for t in times], [50, 95, 99])
        print(f'{side}: {len(times)} matching quartets, {hz:.3f} Hz, '
              f'Rectify age ms p50/p95/p99 {latency.round(3)}')
        assert 28 <= hz <= 32, 'Expected the tested 30 Hz camera mode'
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
