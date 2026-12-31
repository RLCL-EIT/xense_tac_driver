"""Compare dual replay with independent, same-backend Solver output."""

import argparse
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile

from stream_checks import SIDES, TOPICS, checked_values, message_type


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--timeout', type=float, default=30)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('check_xense_replay')
    frames, tensors, stamps = {}, {}, {}

    def check(side, topic, msg):
        history = stamps[side, topic]
        i = len(history)
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        assert stamp > (0, 0) and (not history or stamp > history[-1])
        actual = checked_values(side, topic, msg)
        if topic == 'rectify':
            np.testing.assert_array_equal(actual, frames[side][i])
        else:
            if topic == 'force_resultant':
                expected = tensors[side][i, -6:]
            else:
                expected = tensors[side][i, :2100]
            np.testing.assert_allclose(actual, expected, rtol=1e-5, atol=1e-6)
        history.append(stamp)

    for side in SIDES:
        frames[side] = np.memmap(args.directory / f'{side}.bgr', dtype='u1',
                                 mode='r').reshape(-1, 840000)
        # Older fixtures include a 2100-value normal field before the wrench.
        tensors[side] = np.memmap(args.directory / f'{side}.bin', dtype='<f4',
                                  mode='r').reshape(len(frames[side]), -1)
        assert tensors[side].shape[1] in (2106, 4206)
        for topic in TOPICS:
            stamps[side, topic] = []
            kind = message_type(topic)
            node.create_subscription(kind, f'/xense/{side}/{topic}',
                                     lambda msg, s=side, k=topic: check(s, k, msg),
                                     QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    print('Subscriber ready', flush=True)
    deadline = time.monotonic() + args.timeout
    while any(len(v) < len(frames[s]) for (s, _), v in stamps.items()):
        if time.monotonic() >= deadline:
            raise TimeoutError({k: len(v) for k, v in stamps.items()})
        rclpy.spin_once(node, timeout_sec=0.2)
    for side in frames:
        for topic in TOPICS:
            assert stamps[side, topic] == stamps[side, 'rectify']
        print(f'{side}: {len(frames[side])} frames, three matching streams')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
