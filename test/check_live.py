"""Check live ROS streams and their driver sequence in a common acquisition interval."""

import argparse
import json
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from stream_checks import SIDES, TOPICS, checked_values, message_type


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument('--capture-only', action='store_true')
    args = cli.parse_args()
    topics = ('rectify', 'metadata') if args.capture_only else (*TOPICS, 'metadata')
    sequences = {}
    rclpy.init()
    node = rclpy.create_node('check_xense_live')
    stamps = {(side, topic): [] for side in SIDES for topic in topics}
    previous = {}
    ages = {side: {} for side in SIDES}

    def check(side, topic, msg):
        received = time.time_ns()
        history = stamps[side, topic]
        if topic == 'metadata':
            meta = json.loads(msg.data)
            stamp = meta['source_timestamp_ns']
            assert stamp > 0 and (not history or stamp > history[-1])
            publisher, seq = meta['publisher_id'], meta['sequence']
            if side in sequences:
                assert sequences[side] == (publisher, seq - 1), (side, seq)
            sequences[side] = (publisher, seq)
            history.append(stamp)
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        assert stamp > 0 and (not history or stamp > history[-1]), (side, topic, stamp)
        checked_values(side, topic, msg)
        if topic == 'rectify':
            assert msg.data != previous.get(side), f'{side}: duplicate Rectify'
            previous[side] = msg.data
            ages[side][stamp] = (received - stamp) / 1e6
        history.append(stamp)

    for side, topic in stamps:
        kind = String if topic == 'metadata' else message_type(topic)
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
        assert not node.count_publishers(f'/xense/{side}/force_norm')
        streams = [[t for t in stamps[side, key] if start <= t <= end] for key in topics]
        times = streams[0]
        assert times and all(v == times for v in streams), (side, list(map(len, streams)))
        hz = (len(times) - 1) * 1e9 / (times[-1] - times[0])
        latency = np.percentile([ages[side][t] for t in times], [50, 95, 99])
        print(f'{side}: {len(times)} matching samples, {hz:.3f} Hz, '
              f'Rectify age ms p50/p95/p99 {latency.round(3)}')
        assert 28 <= hz <= 32, 'Expected the tested 30 Hz camera mode'
    assert sequences['left'][0] != sequences['right'][0]
    if args.capture_only:
        for side in SIDES:
            for topic in TOPICS[1:]:
                assert not node.count_publishers(f'/xense/{side}/{topic}'), (side, topic)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
