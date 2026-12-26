# xense_tac_driver

Acquire live Xense tactile data or replay two recordings with C++17 and ROS 2 Humble.
Live capture uses the SDK's built-in Sensor inference. Replay uses its offline Solver.
Use separate ROS domains for live capture and replay because they share topic names.

## Build on Linux x86-64

Install ROS 2 Humble Desktop, colcon and a C++17 compiler. Download the
[SDK 0.2.0 Linux archive](https://github.com/XenseRobotics/xensesdk-cpp/releases/download/v_0.2.0/xensesdk-cpp-sdk-0.2.0-x86_64-unknown-linux-gnu.tar.gz)
and verify SHA-256 `11fe3bee957b6836b441dca3ac93572e51c47619f2fb6202990cc25ca2803766`.
Extract outside the repo. Set SDK to the directory containing VERSION.
Run from the repository root.

```bash
export SDK=/absolute/path/to/sdk
(cd "$SDK" && sha256sum -c SHA256SUMS)
source /opt/ros/humble/setup.bash
source "$SDK/env/setup_xensesdk.sh"
colcon build --base-paths . --cmake-args -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
export ROS_DOMAIN_ID=67 ROS_LOCALHOST_ONLY=1
export XENSESDK_INFER_DEVICE=cpu
```

Use `gpu` with a Vulkan-capable driver. Check the SDK session log for the selected device.

## Live capture

Connect both devices with permission to access their USB and V4L2 interfaces.
In a container, preserve the capture device numbers and expose the corresponding
USB devices and read-only host udev records for both video interfaces per sensor.
Without udev capture capabilities the SDK can select a metadata interface.
Set XENSE_LEFT_SERIAL and XENSE_RIGHT_SERIAL locally to distinct device serials.
Keep both fingertips unloaded through startup. Each launch takes a fresh
session reference. Passing calibrate:=true confirms the unloaded condition.
The driver does not export the reference or auto-restart on failure.

```bash
export XENSESDK_INFER_DEVICE=gpu
ros2 launch xense_tac_driver live.launch.py \
  left_serial:="${XENSE_LEFT_SERIAL:?}" right_serial:="${XENSE_RIGHT_SERIAL:?}" \
  calibrate:=true
```

One process runs per side. When either exits, the launch stops the pair.
Each SDK call fetches the image, timestamp and three force outputs together.
The node suppresses consecutive byte-identical Rectify images after inference.
For the tested 30 Hz cameras, roughly 60 SDK reads/s yield 30 publications/s.
Each quartet carries one SDK Unix timestamp. Different sides have independent
clocks for sampling and are not hardware-synchronized. A stream of identical
images produces no new messages. Consumers should monitor data age.

Run `python3 test/check_live.py` in a second shell with the same ROS environment
to check a common 20-second window on both 30 Hz devices. This requires NumPy
and rclpy. The reported age includes delivery to the Python subscriber and
assumes a common system clock. Stop the launch with Ctrl+C.

### Local transport for the hardware check

On this setup, default localhost transport dropped some 840 kB images.
For a same-host Fast DDS check, use the following environment in **both**
shells before starting the launch and subscriber. Run from the repo root.
The test used one isolated container with 512 MiB of shared memory.

```bash
export ROS_LOCALHOST_ONLY=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/test/local_shm.xml"
```

This optional profile uses shared memory exclusively. It requires a common
IPC namespace and prevents communication with remote ROS participants.
Use a fresh shell for distributed deployments.

## Dual replay

Each replay process exits at EOF. Provide headerless contiguous BGR8 recordings (700 rows × 400 columns,
840000 bytes per frame) and a matching Solver runtime for each side.
A reference is one separate BGR8 frame for in-memory calibration.
Omit its argument when the runtime already includes the reference.
Keep the recordings and device files private.

```bash
D=/absolute/path/to/data
ros2 launch xense_tac_driver replay.launch.py \
  left_frames:="$D/left.bgr" left_runtime:="$D/runtime_left" \
  right_frames:="$D/right.bgr" right_runtime:="$D/runtime_right" \
  left_reference:="$D/ref_left.bgr" right_reference:="$D/ref_right.bgr" \
  rate_hz:=30.0
```

For a C-contiguous uint8 NumPy recording shaped (N, 700, 400, 3),
use `np.load('left.npy', mmap_mode='r').tofile('left.bgr')` and repeat for right.

## Published topics

Each side publishes under `/xense/left` or `/xense/right` using SensorDataQoS.
In replay, one ROS timestamp taken before inference identifies the four messages
from a single input. It carries no original capture time. The two sides run independently.

| Topic suffix | ROS 2 message | Layout |
| --- | --- | --- |
| rectify | sensor_msgs/Image | bgr8, 700 × 400 |
| force | sensor_msgs/Image | 32FC3, 35 × 20 |
| force_norm | sensor_msgs/Image | 32FC3, 35 × 20 |
| force_resultant | geometry_msgs/WrenchStamped | SDK indices 0–2 as force, 3–5 as torque |

Frame IDs are xense_left_link and xense_right_link. No TF is broadcast.
The six-component mapping is provisional. Units, axes and reference points
require hardware validation before physical interpretation or control.

## Verify replay against independent SDK results

In a second shell with the same ROS environment, start
`python3 test/check_replay.py /absolute/path/to/data --timeout 60` before launching.
Append `verification_mode:=true` to the launch command. Each node waits up to
15 seconds for all four subscriptions and uses reliable, transient-local QoS
to retain startup frames. Default best-effort replay can miss initial frames.

The check requires rclpy, NumPy and left.bin/right.bin from an independent
Solver run with the same inputs, calibration, SDK and backend. Each file stores
4206 little-endian float32 values per frame in row-major order (2100 Force,
2100 ForceNorm, six ForceResultant). It checks pixel equality, tensor values,
side identity and matching, increasing timestamps.

## References

- [Xense C++ SDK](https://github.com/XenseRobotics/xensesdk-cpp) · [Official README](https://github.com/XenseRobotics/xensesdk-cpp#readme) · [Pinned release](https://github.com/XenseRobotics/xensesdk-cpp/releases/tag/v_0.2.0). Primary API reference. Use the bundled README for version-specific behavior.
- [Xense ROS](https://github.com/XenseRobotics/xense-ros) · [Official README](https://github.com/XenseRobotics/xense-ros#readme). Interface reference only.
