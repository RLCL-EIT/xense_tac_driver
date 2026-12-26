"""Compare dual replay with independent, same-backend Solver output."""

import argparse
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--timeout', type=float, default=30)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('check_xense_replay')
    frames, tensors, stamps = {}, {}, {}
    topics = ('rectify', 'force', 'force_norm', 'force_resultant')

    def check(side, topic, msg):
        history = stamps[side, topic]
        i = len(history)
        assert msg.header.frame_id == f'xense_{side}_link'
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        assert stamp > (0, 0) and (not history or stamp > history[-1])
        if topic == 'force_resultant':
            f, t = msg.wrench.force, msg.wrench.torque
            actual = [f.x, f.y, f.z, t.x, t.y, t.z]
            expected = tensors[side][i, -6:]
        else:
            color = topic == 'rectify'
            layout = (700, 400, 'bgr8', 1200) if color else (35, 20, '32FC3', 240)
            assert (msg.height, msg.width, msg.encoding, msg.step) == layout
            assert not msg.is_bigendian
            if color:
                np.testing.assert_array_equal(np.frombuffer(msg.data, 'u1'), frames[side][i])
                history.append(stamp)
                return
            actual = np.frombuffer(msg.data, '<f4')
            start = 0 if topic == 'force' else 2100
            expected = tensors[side][i, start:start + 2100]
        assert np.isfinite(actual).all()
        np.testing.assert_allclose(actual, expected, rtol=1e-5, atol=1e-6)
        history.append(stamp)

    for side in ('left', 'right'):
        frames[side] = np.memmap(args.directory / f'{side}.bgr', dtype='u1',
                                 mode='r').reshape(-1, 840000)
        tensors[side] = np.memmap(args.directory / f'{side}.bin', dtype='<f4',
                                  mode='r').reshape(-1, 4206)
        assert len(frames[side]) == len(tensors[side])
        for topic in topics:
            stamps[side, topic] = []
            kind = WrenchStamped if topic == 'force_resultant' else Image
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
        for topic in topics:
            assert stamps[side, topic] == stamps[side, 'rectify']
        print(f'{side}: {len(frames[side])} frames, four matching streams')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
