# Xense tactile driver

C++17 driver for paired Xense G1-WS fingertips with optional ROS 2 Humble support.
Each side samples independently and skips consecutive duplicate images.

## Install

Extract the [Linux x86-64 SDK 0.4.1](https://github.com/XenseRobotics/xensesdk-cpp/releases/download/v_0.4.1/xensesdk-cpp-sdk-0.4.1-x86_64-unknown-linux-gnu.tar.gz) outside this repository. Use CMake 3.16+ and a clean build directory for SDK ABI 2.0. Run from the repository root.

```bash
export SDK=/absolute/path/to/sdk
(cd "$SDK" && sha256sum -c SHA256SUMS)
source "$SDK/env/setup_xensesdk.sh"
export XENSESDK_INFER_DEVICE=gpu  # Vulkan fallback, or cpu to skip TensorRT
```

For ROS 2, install Humble Desktop, colcon and libssl-dev. Include the nested `xense_msgs` package explicitly.

```bash
source /opt/ros/humble/setup.bash
colcon build --paths . xense_msgs --cmake-args \
  -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Run

Grant USB and V4L2 access and set distinct `XENSE_LEFT_SERIAL` and `XENSE_RIGHT_SERIAL` values.
**Keep both fingertips unloaded through all 30 warm-up reads and calibration in either mode.**

```bash
ros2 launch xense_tac_driver publish.launch.py \
  left_serial:="${XENSE_LEFT_SERIAL:?}" right_serial:="${XENSE_RIGHT_SERIAL:?}" \
  calibrate:=true
```

- Default `rollout` enables force inference. Add `capture_only:=true` to disable it.
- Add `runtime_dir:=/absolute/path/to/session` to save `left/runtime` and `right/runtime`. Existing side directories or export failures stop startup.

For TensorRT, expose the TensorRT 10 libraries including the builder resource (tested with 10.13.3 on RTX 4090). Allow time for the first engine build. Check each side's `accel_info` and `fallback_reason`. NCNN fallback requires Vulkan in GPU mode.

Preview existing streams in RViz with `ros2 launch xense_tac_driver visualize.launch.py` (isolated TF under `/xense_preview`). See the [sensor Xacro](urdf/xense_sensor.urdf.xacro) for robot integration.

## Topics

Prefixes are `/xense/left` and `/xense/right` with frames `left_xense` and `right_xense`.

| Suffix | ROS 2 type | Live mode | Layout (rows × columns) |
| --- | --- | --- | --- |
| `rectify` | sensor_msgs/Image | Both | bgr8, 700 × 400 |
| `metadata` | std_msgs/String | Both | JSON per accepted frame |
| `calibration` | [xense_msgs/Calibration](xense_msgs/msg/Calibration.msg) | Both | Once per publisher |
| `force` | sensor_msgs/Image | rollout | 32FC3, 35 × 20 |
| `force_resultant` | geometry_msgs/WrenchStamped | rollout | force (N), torque (N·mm) |

Match image and force stamps to the same side's `metadata.source_timestamp_ns` exactly. Each process has a unique `publisher_id`. Its zero-based `sequence` counts accepted frames after deduplication and cannot detect upstream losses.

## G1-WS force outputs

- `Force` contains XYZ vectors in N. X and Y are tangential. Inward pressure gives negative Z.
- On flat G1-WS fingertips, `ForceNorm` equals `[0, 0, Fz]` and is omitted.
- `ForceResultant` sums forces and reports moments about the initial grid center. **Torque is in N·mm**. Multiply by 0.001 for N·m.

## G1-WS force ranges

Xense recommends **25 N normal** and **15 N tangential** per fingertip as measurement limits. Broad, flat contacts can reduce accuracy. See [force conventions, manufacturer guidance and validation](docs/force.md).

<a id="robotiq-2f-85-bench-test-2026-12-31"></a>
[Robotiq 2F-85 bench results](docs/force.md#robotiq-2f-85-bench-test-2026-12-31) show how readings varied with contact and grip settings.

## Calibration and replay

Recorder requires the exact driver commit pinned by Tools. See [calibration and replay](docs/replay.md) for runtime export, verification, SDK compatibility and launch commands.

## Standalone C++

```bash
cmake -S . -B build/native -DXENSE_BUILD_ROS_PUBLISHER=OFF \
  -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
cmake --build build/native
cmake --install build/native --prefix "$PWD/build/prefix"
```

Rebuild clients for driver 0.2.0 (ABI 1) after removal of `Sample::force_norm`. Use `find_package(xense_tac_driver CONFIG REQUIRED)` and link `xense_tac_driver::driver`. Create one [client](include/xense_tac_driver/client.hpp) per finger, calibrate unloaded and process successful reads. See the [example](test/standalone/check_client.cpp).

## Offline test

Use an unused ROS domain without sensors. Requires g++, Fast DDS and at least 512 MiB of shared memory.

```bash
ROS_DOMAIN_ID=81 python3 -B test/check_offline.py
```

For live checks, run `python3 test/check_live.py` in another sourced shell to verify both 30 Hz streams. Add `--capture-only` in capture mode.

## References

[Current SDK documentation](https://docs.xenserobotics.com/docs/latest/sdk/) replaces Read the Docs. See [Xense C++ SDK](https://github.com/XenseRobotics/xensesdk-cpp) and [Xense ROS](https://github.com/XenseRobotics/xense-ros).
