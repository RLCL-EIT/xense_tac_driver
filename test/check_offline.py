"""Run inside the isolated container created by check_offline.sh."""
import hashlib
import json
import os
from pathlib import Path
import subprocess


def check_publisher():
    import ctypes
    ctypes.CDLL('/work/client.so')  # Fail closed if this mount cannot load the mock.
    import signal
    import time
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from xense_msgs.msg import Calibration
    from std_msgs.msg import String
    from sensor_msgs.msg import Image

    missing_serial = subprocess.run([
        '/opt/fr3_xense/lib/xense_tac_driver/xense_tac_publisher',
        '--ros-args', '-p', 'side:=left', '-p', 'calibrate:=true',
    ], env=dict(os.environ, LD_PRELOAD='/work/client.so'), capture_output=True,
        text=True, timeout=5)
    assert missing_serial.returncode == 1
    assert 'serial is required for Xense calibration' in missing_serial.stderr

    rclpy.init(args=[])
    ids = set()
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sides = ('left', 'right')
    for mode in ('capture', 'rollout'):
        node = rclpy.create_node('test_xense')
        samples = {side: [] for side in sides}
        frames = {side: {} for side in sides}
        early = {side: [] for side in sides}
        late = {side: [] for side in sides}

        def subscribe(store):
            for side in sides:
                node.create_subscription(Calibration, f'/xense/{side}/calibration',
                                         store[side].append, qos)

        def frame(msg, side):
            stamp = msg.header.stamp
            assert len(msg.data) == 840000
            frames[side][stamp.sec * 10**9 + stamp.nanosec] = msg.data[0]

        subscribe(early)
        for side in samples:
            node.create_subscription(Image, f'/xense/{side}/rectify',
                                     lambda msg, s=side: frame(msg, s), qos_profile_sensor_data)
            node.create_subscription(String, f'/xense/{side}/metadata',
                                     lambda msg, s=side: samples[s].append(json.loads(msg.data)),
                                     qos_profile_sensor_data)
        process = subprocess.Popen([
            'bash', '/launch-xense.sh', 'ros2', 'launch', 'xense_tac_driver', 'publish.launch.py',
            'left_serial:=TEST_LEFT', 'right_serial:=TEST_RIGHT', 'calibrate:=true',
            *(['runtime_dir:=/work/archive'] if mode == 'rollout' else []),
        ], env=dict(os.environ, LD_PRELOAD='/work/client.so',
                    XENSE_CAPTURE_ONLY=str(mode == 'capture').lower()))
        try:
            deadline = time.monotonic() + 15
            while min(map(len, samples.values())) < 10:
                assert process.poll() is None and time.monotonic() < deadline
                rclpy.spin_once(node, timeout_sec=0.1)
            assert not list(Path('/run/xense-calibration').glob('xense-*'))
            subscribe(late)
            while not all(late.values()) or min(map(len, samples.values())) < 30:
                assert process.poll() is None and time.monotonic() < deadline
                rclpy.spin_once(node, timeout_sec=0.1)
            for side, rows in samples.items():
                msg, = late[side]
                before, = early[side]
                assert msg == before
                size = 842848 if side == 'left' else 842841
                offset = int(side == 'right')
                expected = (bytes(range(256)) * 3300)[offset:offset + size]
                assert msg.size == size and bytes(msg.data) == expected
                if mode == 'rollout':
                    assert (Path('/work/archive') / side / 'runtime').read_bytes() == expected
                assert msg.sha256 == hashlib.sha256(expected).hexdigest()
                assert msg.side == side and msg.mode == mode
                assert msg.sdk_version == "0.2.0"
                assert msg.driver_commit == os.environ['DRIVER_COMMIT']
                assert msg.serial == 'TEST_' + side.upper()
                assert msg.publisher_id not in ids
                ids.add(msg.publisher_id)
                assert all(row['publisher_id'] == msg.publisher_id for row in rows)
                assert all(b['sequence'] == a['sequence'] + 1 for a, b in zip(rows, rows[1:]))
                matched = [row for row in rows if row['source_timestamp_ns'] in frames[side]]
                assert len(matched) >= 20
                assert all(frames[side][row['source_timestamp_ns']] == row['sequence'] % 256
                           for row in matched)
                for topic in ('force', 'force_norm', 'force_resultant'):
                    assert bool(node.count_publishers(f'/xense/{side}/{topic}')) == (mode == 'rollout')
                print(mode, side, size, len(rows), 'calibration matched before and after publish')
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            process.wait(timeout=10)
        node.destroy_node()
        print(mode, 'passed')
    rclpy.shutdown()


if __name__ == '__main__':
    check_publisher()
