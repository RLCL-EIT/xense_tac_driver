"""Exercise the installed ROS publisher with a simulated client."""
import hashlib
import json
import os
from pathlib import Path
import runpy
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix


def check_replay_manifest(work):
    from ament_index_python.packages import get_package_share_directory
    launch = Path(get_package_share_directory('xense_tac_driver')) / 'launch/replay.launch.py'
    version = runpy.run_path(str(launch))['runtime_version']
    runtime = work / 'runtime'
    runtime.write_bytes(b'sample')
    assert version(runtime, 'left', '') == ''
    assert version(runtime, 'left', '0.4.1') == '0.4.1'
    manifest = work / 'manifest.json'
    meta = dict(side='left', size=6, sha256=hashlib.sha256(b'sample').hexdigest(),
                sdk_version='0.2.0')
    manifest.write_text(json.dumps(meta))
    assert version(runtime, 'left', '') == '0.2.0'
    for side, declared, data in [('right', '', b'sample'), ('left', '0.4.1', b'sample'),
                                 ('left', '', b'tamper'), ('left', '', b'')]:
        runtime.write_bytes(data)
        try:
            version(runtime, side, declared)
        except ValueError:
            continue
        raise AssertionError('accepted mismatched replay manifest')


def check_publisher(work):
    import ctypes
    tests = Path(__file__).resolve().parent
    prefix = Path(get_package_prefix('xense_tac_driver'))
    mock = str(work / 'client.so')
    subprocess.run(['g++', '-std=c++17', '-fPIC', '-shared', '-I', prefix / 'include',
                    tests / 'fake_client.cpp', '-o', mock], check=True)
    ctypes.CDLL(mock)
    os.environ.update(TMPDIR=str(work), ROS_LOG_DIR=str(work / 'logs'),
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(tests / 'local_shm.xml'))
    publisher_env = dict(os.environ, LD_PRELOAD=mock)
    import signal
    import time
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from xense_msgs.msg import Calibration
    from std_msgs.msg import String
    from sensor_msgs.msg import Image

    missing_serial = subprocess.run([
        prefix / 'lib/xense_tac_driver/xense_tac_publisher',
        '--ros-args', '-p', 'side:=left', '-p', 'calibrate:=true',
    ], env=publisher_env, capture_output=True,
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
            'ros2', 'launch', 'xense_tac_driver', 'publish.launch.py',
            'left_serial:=TEST_LEFT', 'right_serial:=TEST_RIGHT', 'calibrate:=true',
            'capture_only:=' + str(mode == 'capture').lower(),
            *([f'runtime_dir:={work}/archive'] if mode == 'rollout' else []),
        ], env=publisher_env)
        try:
            deadline = time.monotonic() + 15
            while min(map(len, samples.values())) < 10:
                assert process.poll() is None and time.monotonic() < deadline
                rclpy.spin_once(node, timeout_sec=0.1)
            assert not list(work.glob('xense-*'))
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
                    assert (work / 'archive' / side / 'runtime').read_bytes() == expected
                assert msg.sha256 == hashlib.sha256(expected).hexdigest()
                assert msg.side == side and msg.mode == mode
                assert msg.sdk_version == "0.4.1"
                assert msg.driver_commit == os.environ.get('DRIVER_COMMIT', 'dev')
                assert msg.serial == 'TEST_' + side.upper()
                assert msg.publisher_id not in ids
                ids.add(msg.publisher_id)
                assert all(row['publisher_id'] == msg.publisher_id for row in rows)
                assert all(b['sequence'] == a['sequence'] + 1 for a, b in zip(rows, rows[1:]))
                matched = [row for row in rows if row['source_timestamp_ns'] in frames[side]]
                assert len(matched) >= 20
                assert all(frames[side][row['source_timestamp_ns']] == row['sequence'] % 256
                           for row in matched)
                assert not node.count_publishers(f'/xense/{side}/force_norm')
                for topic in ('force', 'force_resultant'):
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
    with tempfile.TemporaryDirectory() as directory:
        check_replay_manifest(Path(directory).resolve())
        check_publisher(Path(directory).resolve())
