# Xense tactile driver

C++17 acquisition library with optional ROS 2 Humble publishing and offline
replay. Live capture uses SDK inference and skips consecutive duplicate images.

## Install

Use CMake 3.16 or later and a C++17 compiler. Extract the
[Linux x86-64 SDK 0.2.0](https://github.com/XenseRobotics/xensesdk-cpp/releases/download/v_0.2.0/xensesdk-cpp-sdk-0.2.0-x86_64-unknown-linux-gnu.tar.gz)
outside the repository. Run from the repository root.

```bash
export SDK=/absolute/path/to/sdk
(cd "$SDK" && sha256sum -c SHA256SUMS)
source "$SDK/env/setup_xensesdk.sh"
export XENSESDK_INFER_DEVICE=gpu  # Vulkan, or use cpu
```

### Standalone C++

```bash
cmake -S . -B build/native -DXENSE_BUILD_ROS_PUBLISHER=OFF \
  -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
cmake --build build/native
cmake --install build/native --prefix "$PWD/build/prefix"
```

Use `find_package(xense_tac_driver CONFIG REQUIRED)` and link
`xense_tac_driver::driver`. The [example](test/standalone/check_client.cpp)
uses the installed [client](include/xense_tac_driver/client.hpp). Source the
SDK environment before running. Keep each fingertip unloaded for calibration.

```bash
cmake -S test/standalone -B build/check -DCMAKE_PREFIX_PATH="$PWD/build/prefix"
cmake --build build/check
build/check/check_client "${XENSE_LEFT_SERIAL:?}" --calibrate &
left=$!
build/check/check_client "${XENSE_RIGHT_SERIAL:?}" --calibrate &
right=$!
wait "$left" && wait "$right"
```

Each process checks about 25 seconds of unique samples. Use one client per
device. Call `calibrate()` for 30 warm-up reads and session calibration, then
process a sample only when `read(sample)` returns true.

### ROS 2

Install ROS 2 Humble Desktop and colcon. The default build adds both ROS nodes.

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths . --cmake-args -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Live capture

Grant USB and V4L2 access and set both serials locally. **Keep both fingertips
unloaded** until both nodes finish warm-up and session calibration.

```bash
ros2 launch xense_tac_driver publish.launch.py \
  left_serial:="${XENSE_LEFT_SERIAL:?}" right_serial:="${XENSE_RIGHT_SERIAL:?}" \
  calibrate:=true
```

Run `python3 test/check_live.py` in another sourced shell to verify both 30 Hz streams.
For same-host Fast DDS image loss, see the [shared-memory profile](test/local_shm.xml).

## G1-WS preview

In a sourced graphical shell run:

```bash
ros2 launch xense_tac_driver visualize.launch.py
```

The preview shows a fixed pair of sensors and subscribes to both Rectify images.
Start live capture or replay separately for images. The preview never opens
devices or calibrates. Its TF topics and robot description use the
`/xense_preview` namespace. The displayed spacing is illustrative.
Use `rviz:=false` for the model publisher alone.

For robot assemblies include [xense_sensor.urdf.xacro](urdf/xense_sensor.urdf.xacro)
and call `xacro:xense_sensor` with `parent` and `side` (left or right).
Set `xyz` in metres and `rpy` in radians relative to the parent.
The [G1-WS mesh](meshes/xense_g1_ws.stl) follows the
[vendor model](https://xensedoc.readthedocs.io/en/latest/Hardware/user/three_model.html)
in millimetres. The macro converts it to metres. Collision boxes and inertia
are approximate. The two `*_xense_contact` frames describe the pad surfaces,
with +Z pointing out from each pad. They do not establish the SDK force axes.

Run `python3 test/check_preview.py` with the preview open to verify the model,
contact transforms and image subscriptions.

## Topics

Each side publishes under `/xense/left` or `/xense/right`. The four messages share
one SDK Unix timestamp per live frame. The two sides sample independently.
Live and replay now use body frame IDs `left_xense` and `right_xense` in place
of `xense_left_link` and `xense_right_link`. No SDK values are rotated or
translated by this change.

| Suffix | ROS 2 message | Layout (rows × columns) |
| --- | --- | --- |
| `rectify` | sensor_msgs/Image | bgr8, 700 × 400 |
| `force`, `force_norm` | sensor_msgs/Image | 32FC3, 35 × 20 |
| `force_resultant` | geometry_msgs/WrenchStamped | SDK values 0–2 as force, 3–5 as torque |

Verify units, axes and moment origin before using the wrench for control. Capture and replay do not broadcast TF. The preview omits wrench arrows.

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
