# xense_tac_driver

ROS 2 Humble C++17 driver for two Xense fingertips. Live capture uses the SDK’s
built-in inference and skips duplicate images. Offline replay uses the Solver.

## Build

Install ROS 2 Humble Desktop, colcon and a C++17 compiler. Extract the
[Linux x86-64 SDK 0.2.0](https://github.com/XenseRobotics/xensesdk-cpp/releases/download/v_0.2.0/xensesdk-cpp-sdk-0.2.0-x86_64-unknown-linux-gnu.tar.gz)
outside the repository. Run from the repository root.

```bash
export SDK=/absolute/path/to/sdk
(cd "$SDK" && sha256sum -c SHA256SUMS)
source /opt/ros/humble/setup.bash
source "$SDK/env/setup_xensesdk.sh"
colcon build --base-paths . --cmake-args -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Live capture

Grant USB and V4L2 access and set both serials locally. **Keep both fingertips
unloaded** until both nodes finish warm-up and session calibration.

```bash
export XENSESDK_INFER_DEVICE=gpu  # Vulkan, or use cpu
ros2 launch xense_tac_driver live.launch.py \
  left_serial:="${XENSE_LEFT_SERIAL:?}" right_serial:="${XENSE_RIGHT_SERIAL:?}" \
  calibrate:=true
```

Run `python3 test/check_live.py` in another sourced shell to verify both 30 Hz streams.
For same-host Fast DDS image loss, see the [shared-memory profile](test/local_shm.xml).

## Topics

Each side publishes under `/xense/left` or `/xense/right`. The four messages share
one SDK Unix timestamp per live frame. The two sides sample independently.

| Suffix | ROS 2 message | Layout (rows × columns) |
| --- | --- | --- |
| `rectify` | sensor_msgs/Image | bgr8, 700 × 400 |
| `force`, `force_norm` | sensor_msgs/Image | 32FC3, 35 × 20 |
| `force_resultant` | geometry_msgs/WrenchStamped | SDK values 0–2 as force, 3–5 as torque |

Verify units, axes and moment origin before using the wrench for control. No TF is broadcast.

## Offline replay

Use a separate ROS domain. Replay uses the same topics with ROS replay timestamps.
Provide raw BGR8 recordings (840,000 bytes/frame) and matching runtimes.
Omit the one-frame references if the runtimes already contain them.

```bash
D=/absolute/path/to/data
ROS_DOMAIN_ID=67 ros2 launch xense_tac_driver replay.launch.py \
  left_frames:="$D/left.bgr" left_runtime:="$D/runtime_left" \
  right_frames:="$D/right.bgr" right_runtime:="$D/runtime_right" \
  left_reference:="$D/ref_left.bgr" right_reference:="$D/ref_right.bgr"
```

## References

- [Xense C++ SDK](https://github.com/XenseRobotics/xensesdk-cpp) · [README](https://github.com/XenseRobotics/xensesdk-cpp#readme) · [Release 0.2.0](https://github.com/XenseRobotics/xensesdk-cpp/releases/tag/v_0.2.0)
- [Xense ROS](https://github.com/XenseRobotics/xense-ros) · [README](https://github.com/XenseRobotics/xense-ros#readme)
