# Xense tactile driver

C++17 driver for paired Xense G1-WS fingertips with optional ROS 2 Humble support.
Each side samples independently and skips consecutive duplicate images.

## Install

Extract the [Linux x86-64 SDK 0.4.1](https://github.com/XenseRobotics/xensesdk-cpp/releases/download/v_0.4.1/xensesdk-cpp-sdk-0.4.1-x86_64-unknown-linux-gnu.tar.gz) outside this repository.
Use CMake 3.16+ and rebuild with a clean build directory for SDK ABI 2.0.
Run from the repository root. For TensorRT, make the TensorRT 10 libraries
(including the builder resource) visible to the loader. Tested with 10.13.3 on an RTX 4090.

```bash
export SDK=/absolute/path/to/sdk
(cd "$SDK" && sha256sum -c SHA256SUMS)
source "$SDK/env/setup_xensesdk.sh"
export XENSESDK_INFER_DEVICE=gpu  # Vulkan fallback, or cpu to skip TensorRT
```

For ROS 2, install Humble Desktop, colcon and libssl-dev. List both packages explicitly so colcon finds the nested `xense_msgs`.

```bash
source /opt/ros/humble/setup.bash
colcon build --paths . xense_msgs --cmake-args \
  -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Run

Grant USB and V4L2 access. Set `XENSE_LEFT_SERIAL` and `XENSE_RIGHT_SERIAL` to distinct device serials.
**Keep both fingertips unloaded through all 30 warm-up reads and calibration in either mode.**

```bash
ros2 launch xense_tac_driver publish.launch.py \
  left_serial:="${XENSE_LEFT_SERIAL:?}" right_serial:="${XENSE_RIGHT_SERIAL:?}" \
  calibrate:=true
```

| Launch option | Effect |
| --- | --- |
| `capture_only:=true` | Disable SDK inference (`capture`). Default is `rollout` with force outputs. |
| `runtime_dir:=/absolute/path/to/session` | Save `left/runtime` and `right/runtime` before streaming. Existing side directories or failed exports stop startup. |

Rollout requests TensorRT by default. Check the startup log for each side. The SDK's
`accel_info` reports the actual backend and any `fallback_reason`. When TensorRT
is unavailable the SDK uses NCNN. With `XENSESDK_INFER_DEVICE=gpu` this requires
Vulkan. Allow time for the first TensorRT engine build. Capture disables inference.

In another sourced shell, check both 30 Hz streams with `python3 test/check_live.py` (add `--capture-only` for capture).
Run `ros2 launch xense_tac_driver visualize.launch.py` for RViz. It uses existing images and isolated TF under `/xense_preview`, without opening devices.
Use the [sensor Xacro](urdf/xense_sensor.urdf.xacro) in robot assemblies.

## Topics

Prefixes are `/xense/left` and `/xense/right` with frames `left_xense` and `right_xense`.

| Suffix | ROS 2 type | Live mode | Layout (rows × columns) |
| --- | --- | --- | --- |
| `rectify` | sensor_msgs/Image | Both | bgr8, 700 × 400 |
| `metadata` | std_msgs/String | Both | JSON per accepted frame |
| `calibration` | [xense_msgs/Calibration](xense_msgs/msg/Calibration.msg) | Both | Once per publisher |
| `force` | sensor_msgs/Image | rollout | 32FC3, 35 × 20 |
| `force_resultant` | geometry_msgs/WrenchStamped | rollout | SDK values 0–2 force, 3–5 torque |

Match image and force stamps exactly to the same side’s `metadata.source_timestamp_ns`.
Each process generates a new `publisher_id`. Its zero-based `sequence` advances after deduplication and cannot detect upstream losses.

## G1-WS force outputs

Xense now maintains its [SDK documentation](https://docs.xenserobotics.com/docs/latest/sdk/) instead of Read the Docs. The vendor confirmed **N** for force and **N·mm** for torque. Both live and replay preserve these units. Multiply torque by 0.001 for ROS consumers expecting N·m.

- `Force` estimates 35 × 20 force vectors from displacement relative to the initial grid in the sensor frame. X and Y are tangential, and pressing inward gives negative Z.
- On these flat fingertips, `ForceNorm` equals `[0, 0, Fz]` at each point. The driver skips this redundant SDK output and no longer publishes `force_norm`. Xense also offers curved sensors where this simplification may fail.
- `ForceResultant` gives `[Fx, Fy, Fz, Tx, Ty, Tz]`. Forces sum across the grid. Moments use the initial grid positions relative to their center.

On 2026-12-31, all 2,100 frames from two G1-WS fingertips during a press and slide test matched the normal-field identity exactly. Offline replay of selected frames with C++ SDK 0.4.1 matched the initial-grid moment calculation within 0.00001 N·mm.

## G1-WS force ranges

Xense recommends staying within each fingertip’s measurement range of **25 N normal** and **15 N tangential**.
The brief 40 N indenter test establishes no continuous load rating. The contact examples below are not Robotiq force settings.

Xense notes that broad, flat contact may produce too little visible deformation in the silicone for the sensor to estimate grip force reliably.

<details>
<summary>厂家回复原文与接触示意图（2026-12-31 归档）</summary>

1. 25N
2. 15N
3. 按量程来最好，我们测试过用压头瞬时40N按压，没什么问题
4. 按量程来

![厂家图示：钝体 40N+，小物件 20N，尖角 10N](docs/g1-ws-contact.png)

</details>

### Robotiq 2F-85 bench test (2026-12-31)

At 0.08 m/s, we recorded one grasp per setting shown below. Each pair gives the left / right mean magnitude of the zero-corrected three-axis force (N) over the last 1 s of a 2 s hold or the last 3 s of a 5 s hold.

| Contact (hold) | 10 N command | 20 N command | 40 N command |
|---|---:|---:|---:|
| Fingertip to fingertip (2 s) | 0.07 / 0.12 | 0.46 / 0.29 | 0.42 / 0.69 |
| Foam (2 s) | 1.19 / 0.22 | 5.43 / 2.73 | 0.01 / 0.00 |
| 3D-printed part (5 s) | 14.99 / 15.44 | 14.56 / 16.48 | 14.44 / 20.36 |

- Xense readings did not consistently increase with the Robotiq force command.
- Material, contact area and silicone deformation can affect the response.
- Actual grip force was not independently measured. Do not use these readings for force calibration.

## Calibration and replay

Subscribe to calibration with reliable, transient-local QoS (depth 1) while the publisher is alive.
Match `publisher_id` to metadata and verify side, serial, mode, SDK version, driver revision, size and SHA-256. Restrict network access to these sensitive bytes.
Without `runtime_dir`, the temporary export is removed before streaming. A standalone publisher needs `side` and `serial` to publish calibration.

Supply matching lossless `left.bgr` and `right.bgr` separately (840,000 bytes per frame). Replay stamps use ROS time.
Use the original unloaded reference for each side, omitting its argument if embedded in the runtime.

Replay launch reads the SDK version from the Recorder's adjacent `manifest.json`
and checks the side, size and SHA-256 before starting either node. For a standalone
export, supply `runtime_sdk_version:=0.4.1` only after confirming both files came
from that SDK. An unknown or different version disables TensorRT with a warning.
Legacy 0.2.0 runtimes can yield incorrect constant forces under TensorRT. For
historical results, use the matching driver and SDK. When invoking `replay_node`
directly, verify the archive first and pass its version as a ROS string parameter.

```bash
D=/absolute/path/to/session
ROS_DOMAIN_ID=67 ros2 launch xense_tac_driver replay.launch.py \
  runtime_sdk_version:=0.4.1 \
  left_frames:="$D/left.bgr" left_runtime:="$D/left/runtime" \
  right_frames:="$D/right.bgr" right_runtime:="$D/right/runtime" \
  left_reference:="$D/ref_left.bgr" right_reference:="$D/ref_right.bgr"
```

## Standalone C++

```bash
cmake -S . -B build/native -DXENSE_BUILD_ROS_PUBLISHER=OFF \
  -DXenseSDK_DIR="$SDK/lib/cmake/XenseSDK" -DCMAKE_BUILD_TYPE=Release
cmake --build build/native
cmake --install build/native --prefix "$PWD/build/prefix"
```

Rebuild standalone clients against driver 0.2.0 (ABI 1) after removal of `Sample::force_norm`.
Use `find_package(xense_tac_driver CONFIG REQUIRED)` and link
`xense_tac_driver::driver`. Create one [client](include/xense_tac_driver/client.hpp)
per finger, call `calibrate()` while unloaded and process samples when
`read(sample)` returns true. See the [example](test/standalone/check_client.cpp).

## Offline test

After sourcing the ROS build, use an unused domain without attached sensors. Requires g++, Fast DDS and at least 512 MiB of shared memory.

```bash
ROS_DOMAIN_ID=81 python3 -B test/check_offline.py
```

Local builds report `dev`. Recorder requires the exact commit pinned by [Tools](https://github.com/CodenSxq/compliant_controllers_demos/tree/feature/fr3-real-hardware/compliant_controllers_tools).
For release tests, build that Git archive with `-DDRIVER_COMMIT=<full-commit-sha>` and export the same `DRIVER_COMMIT` for the test.

See [Xense C++ SDK](https://github.com/XenseRobotics/xensesdk-cpp) and [Xense ROS](https://github.com/XenseRobotics/xense-ros).
