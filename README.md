# Xense tactile driver

C++17 driver for Xense G1-WS fingertips with optional ROS 2 Humble support.
Live capture skips consecutive duplicate images. SDK inference is enabled by default.

## Setup

Extract the [Linux x86-64 SDK 0.2.0](https://github.com/XenseRobotics/xensesdk-cpp/releases/download/v_0.2.0/xensesdk-cpp-sdk-0.2.0-x86_64-unknown-linux-gnu.tar.gz)
outside the repository. Run from the repository root with CMake 3.16+.

```bash
export SDK=/absolute/path/to/sdk
(cd "$SDK" && sha256sum -c SHA256SUMS)
source "$SDK/env/setup_xensesdk.sh"
export XENSESDK_INFER_DEVICE=gpu  # Vulkan, or use cpu
```

## ROS 2

Install Humble Desktop and colcon. Grant USB and V4L2 access and set
`XENSE_LEFT_SERIAL` and `XENSE_RIGHT_SERIAL`. **Keep both fingertips unloaded
through the 30 warm-up reads and calibration.**

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths . --cmake-args \
  -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch xense_tac_driver publish.launch.py \
  left_serial:="${XENSE_LEFT_SERIAL:?}" right_serial:="${XENSE_RIGHT_SERIAL:?}" \
  calibrate:=true
```

In another sourced shell, run `python3 test/check_live.py` to check both
30 Hz streams or `ros2 launch xense_tac_driver visualize.launch.py` for RViz.
The preview shows two fixed models and subscribes to existing images.
It publishes isolated TF under `/xense_preview` and never opens the devices.
For robot assemblies, use the [sensor Xacro](urdf/xense_sensor.urdf.xacro).

### Topics

`/xense/left` and `/xense/right` use body frames `left_xense` and `right_xense`.
Each finger samples independently. All four messages share a timestamp per frame.

| Suffix | ROS 2 message | Layout (rows × columns) |
| --- | --- | --- |
| `rectify` | sensor_msgs/Image | bgr8, 700 × 400 |
| `force`, `force_norm` | sensor_msgs/Image | 32FC3, 35 × 20 |
| `force_resultant` | geometry_msgs/WrenchStamped | SDK values 0–2 as force, 3–5 as torque |

Verify SDK units, axes and moment origin before using the wrench for control.

The live driver also publishes `metadata` as `std_msgs/String` JSON. Join each
image to `source_timestamp_ns` using its exact ROS header stamp on the same
side. Each publisher creates a new random `publisher_id` and starts `sequence`
at zero. The counter increments once per accepted sample after deduplication.
It cannot detect losses before the driver or distinguish lost metadata from
lost images without checking the timestamps.

### Capture without inference

Add `capture_only:=true` to the live launch to disable SDK model initialization
and request only Rectify and TimeStamp. Only `rectify` and `metadata` are
published in this mode. Check both fingers with
`python3 test/check_live.py --capture-only`. The same unloaded calibration
requirement applies in both modes.

For offline processing, add `runtime_dir:=/absolute/path/to/new-session` to
the live launch. After calibration, each sensor exports its SDK runtime
once, before streaming, and logs the elapsed time. Existing left or right
subdirectories are refused. Keep both `left/runtime` and `right/runtime`
with their matching lossless images, SDK version and device mapping.
A single publisher run outside the launch accepts its own new directory
and writes `runtime` inside it. A failed export stops acquisition. Verify
the runtime with the offline Solver and retain the exact unloaded reference
when required. Never substitute a later contact frame as a reference.

### Offline replay

Replay uses ROS time. Supply raw BGR8 frames (840,000 bytes each) and matching
runtimes. Omit references already embedded in the runtimes.

```bash
D=/absolute/path/to/data
ROS_DOMAIN_ID=67 ros2 launch xense_tac_driver replay.launch.py \
  left_frames:="$D/left.bgr" left_runtime:="$D/runtime_left" \
  right_frames:="$D/right.bgr" right_runtime:="$D/runtime_right" \
  left_reference:="$D/ref_left.bgr" right_reference:="$D/ref_right.bgr"
```

## Standalone C++

```bash
cmake -S . -B build/native -DXENSE_BUILD_ROS_PUBLISHER=OFF \
  -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
cmake --build build/native
cmake --install build/native --prefix "$PWD/build/prefix"
```

Use `find_package(xense_tac_driver CONFIG REQUIRED)` and link
`xense_tac_driver::driver`. Create one [client](include/xense_tac_driver/client.hpp)
per finger, call `calibrate()` while unloaded and process samples when
`read(sample)` returns true. See the [example](test/standalone/check_client.cpp).

## References

- [Xense C++ SDK](https://github.com/XenseRobotics/xensesdk-cpp) · [README](https://github.com/XenseRobotics/xensesdk-cpp#readme) · [Release 0.2.0](https://github.com/XenseRobotics/xensesdk-cpp/releases/tag/v_0.2.0)
- [Xense ROS](https://github.com/XenseRobotics/xense-ros) · [README](https://github.com/XenseRobotics/xense-ros#readme)
