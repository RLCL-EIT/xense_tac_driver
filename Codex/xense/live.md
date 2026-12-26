# Dual live capture

M3 adds live C++17 acquisition on ROS 2 Humble using Xense SDK 0.2.0.
Keep serials, recordings and calibration data private. Exclude M4 deployment,
robot control and policy integration.

## M3 – Plan v1

One acceptance unit depends on [M1 and M2](offline.md). Launch one process
per side with distinct serials supplied at runtime. Require explicit unloaded
session calibration. Use built-in Sensor inference (A) to fetch Rectify,
TimeStamp and all three force outputs together. Reject invalid data and
suppress byte-identical consecutive Rectify frames before publishing.
Use one SDK Unix timestamp per accepted frame across the four M2 topics.
Preserve offline Solver replay and its separate clock semantics.

Build in Humble. Test missing or duplicate serials and calibration gating.
Subscribe to both real devices simultaneously. Report per-side input,
duplicate and delivered rates. Expect about 30 distinct images/s per side,
strictly increasing timestamps shared by all four streams, correct layouts,
finite force values and no consecutive duplicate images. Repeat the M2
subscriber test. Record evidence and limitations for review. Unloaded tests
cannot establish force units, axes or moment origin.

## Plan review v1 — Approved (M3)

The accepted M2 interface and live SDK trials support this scope. Verify
the serial-to-side mapping locally and compare overlapping windows for
both fingers. Subscriber byte checks distinguish actual image changes
from advancing SDK timestamps. Keep the M2 replay regression separate.

## Execution v1 — M3 complete

Built with colcon in isolated Humble. Missing or repeated serials and omitted
calibration confirmation each failed before opening hardware. Checked SDK
logs against the private side mapping. Both processes selected RTX 4090.
The container required host udev records to distinguish capture from metadata.
Default localhost transport delivered only 430 left images for 600 force
samples in one trial. Local Fast DDS shared memory passed twice.

Ran the README live launch and test/check_live.py with test/local_shm.xml.
Across four consecutive five-second log intervals per side, each node saw
1196 inputs, skipped 595 duplicates and published 601 frames (about 59.76,
29.73 and 30.03 Hz respectively). In a common 20-second subscriber window
both sides delivered 601 complete quartets with no adjacent repeated images,
finite values and matching, increasing timestamps. Left measured 30.040 Hz
and right 29.990 Hz. Image age p50/p95/p99 in ms was 7.009/8.379/10.538
and 6.901/8.521/9.506. Both processes exited cleanly on Ctrl+C.
Replay regression passed on CPU for 20 frames per side, including missing
and truncated input rejection. No physical force calibration accuracy,
distributed transport or hardware time synchronization was tested.

## Implementation review v1 — Approved (M3)

Reviewed the changes against 6274f92. Independently rebuilt both executables
in isolated Humble and verified rejection of identical serials without devices.
The recorded dual-sensor and replay runs satisfy the common-window, deduplication
and regression checks. Hardware was not reopened during review. Approval covers
the tested local shared-memory setup. Default transport loss remains a deployment concern.

## Downstream impact v1 — M3

Shared message conversion preserves M1–M2 replay behavior under regression.
M4 remains unstarted. Its container must expose host udev records for device
selection. Given the observed image loss, verify complete eight-topic delivery
over the intended distributed DDS transport before relying on remote consumers.
Local shared-memory results cover only the tested host.

## Release decision v1 — Approved

M3 passed dual live and offline verification. M4 remains separate.
