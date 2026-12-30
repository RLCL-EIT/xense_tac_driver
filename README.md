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

Install Humble Desktop, colcon and libssl-dev. Explicitly list both package
paths because recursive discovery stops at the root package. The nested
`xense_msgs` package builds before `xense_tac_driver` by dependency order.
Grant USB and V4L2 access and set
`XENSE_LEFT_SERIAL` and `XENSE_RIGHT_SERIAL`. **Keep both fingertips unloaded
through the 30 warm-up reads and calibration.**

```bash
source /opt/ros/humble/setup.bash
colcon build --paths . xense_msgs --cmake-args \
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

### Calibration

After unloaded calibration, each live launch node publishes one
[`xense_msgs/msg/Calibration`](xense_msgs/msg/Calibration.msg) on
`/xense/{left,right}/calibration`. Use reliable, transient-local, keep-last 1
for late subscribers. Match `publisher_id` to the same side's metadata.
Verify the expected serial, mode (`capture` or `rollout`), SDK version,
driver revision, byte count and SHA-256 of the raw SDK runtime bytes.
A new process creates a new identity. The publisher must remain alive for
late delivery. Treat the data as sensitive and restrict ROS network access.

Without `runtime_dir`, the SDK exports into a private temporary directory
under `TMPDIR` or the system temporary directory. The driver removes that
directory before streaming. With `runtime_dir`, the driver reads the same
bytes from the requested permanent export. A single node launched outside
the pair must specify `side:=left` or `side:=right` and a nonempty serial
to publish calibration. Omitting side preserves standalone export-only
behavior for calibration.

### Capture without inference

Add `capture_only:=true` to the live launch to disable SDK model initialization
and request only Rectify and TimeStamp. The frame streams are `rectify` and
`metadata`. Calibration remains available. Check both fingers with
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

## Offline Docker build and simulation

The Dockerfile uses a local `compliant-controllers:xense` image from the
Compliant Controllers Tools deployment. It supplies Humble, the build
toolchain, XenseSDK 0.2.0 under `/opt/xensesdk`, and the USB entrypoint.
No client checkout or external patch is required. Build from this root.

```bash
docker build --network=none --pull=false -f docker/Dockerfile -t xense-tac-driver:dev .
bash test/check_offline.sh xense-tac-driver:dev
```

The test uses isolated shared memory and a mock client without devices.
It checks both modes, metadata after duplicate skips, early and late
calibration delivery, checksums, and the optional persistent runtime.
Working builds report `dev`. To stamp a release, build the exact archive.

```bash
revision=$(git rev-parse HEAD)
git archive "$revision" | docker build --network=none --pull=false \
  -f docker/Dockerfile --build-arg DRIVER_COMMIT="$revision" \
  -t "xense-tac-driver:$revision" -
bash test/check_offline.sh "xense-tac-driver:$revision"
```

The image label `org.opencontainers.image.revision` and calibration message
report the supplied revision. The deployment wrapper `bash /launch-xense.sh`
takes the ROS launch command and appends `capture_only` from
`XENSE_CAPTURE_ONLY` (`true` or `false`). Mount a writable tmpfs at
`/run/xense-calibration` to keep temporary exports in memory.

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
