# Calibration and replay

## Save the calibration

Use `runtime_dir` at [startup](../README.md#run) to keep each side's runtime. The publisher removes temporary exports before streaming if you omit this option. A standalone publisher needs both `side` and `serial` to publish calibration.

Subscribe to `calibration` while the publisher is alive with reliable, transient-local QoS (depth 1). Match `publisher_id` to metadata and verify side, serial, mode, SDK version, driver revision, size and SHA-256. Restrict network access to calibration data.

Local builds report `dev`. Recorder requires the exact driver commit pinned by [Tools](https://github.com/CodenSxq/compliant_controllers_demos/tree/feature/fr3-real-hardware/compliant_controllers_tools). For release tests, build that archive with `-DDRIVER_COMMIT=<full-commit-sha>` and export the same `DRIVER_COMMIT` for the test.

## Replay both sides

Prepare lossless `left.bgr` and `right.bgr` streams (840,000 bytes per frame). Supply each side's original unloaded reference unless embedded in the runtime. Replay uses ROS time.

For a standalone export, use the following example only if both runtimes came from SDK 0.4.1.

```bash
D=/absolute/path/to/session
ROS_DOMAIN_ID=67 ros2 launch xense_tac_driver replay.launch.py \
  runtime_sdk_version:=0.4.1 \
  left_frames:="$D/left.bgr" left_runtime:="$D/left/runtime" \
  right_frames:="$D/right.bgr" right_runtime:="$D/right/runtime" \
  left_reference:="$D/ref_left.bgr" right_reference:="$D/ref_right.bgr"
```

For Recorder archives, point each runtime argument to `xense_runtime/<side>/runtime` under the session directory and omit `runtime_sdk_version`. The launch file reads the adjacent `manifest.json` and checks the side, size and SHA-256 before starting either node.

## SDK compatibility

Use the matching driver and SDK for historical results. SDK 0.2.0 runtimes can produce incorrect constant forces with TensorRT. An unknown or mismatched runtime version disables TensorRT with a warning. When calling `replay_node` directly, verify the archive first and pass the SDK version as a ROS string parameter.
