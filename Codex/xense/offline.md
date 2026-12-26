# Offline replay

Scope: one ROS 2 Humble C++17 package on main. Keep SDK binaries, recordings,
serials and runtime files out of Git. No hardware, live calibration, tools
deployment or policy integration in M1–M2.

## M1 – Plan v1

Build against Xense C++ SDK 0.2.0. Feed each offline Solver its own runtime
and contiguous 400 × 700 BGR8 frames. Supply one optional reference frame
for calibration when needed. Reject missing inputs and truncated frames.
Pass one frame at a time to M2 with all three inferred tensors from that
same input. Confirm inference on real recorded data.

## M2 – Plan v1

Launch two instances of M1 together under /xense/left and /xense/right.
Use one ROS replay timestamp per input frame, never claim original capture
time. Publish rectify (bgr8), force and force_norm (35 rows × 20 columns,
32FC3), plus force_resultant (WrenchStamped). Assume force xyz followed
by torque xyz for replay only. Units, axes and origin require M3 validation.

Accept both steps together after a Humble build and real subscriber check
on both sides. Compare received pixels and tensor values with replay input
and SDK output, check six values, dimensions, side identity and matching
stamps per frame. Exercise invalid input and verify no partial frame is
published. Record commands, results and limitations before publication.

## Plan review v1 — Approved (M1 and M2)

The offline Solver feeds the two ROS publishers before joint acceptance. Distinct recordings and independent SDK reference values can expose swapped sides, tensor mix-ups and timestamp mismatches. Include a truncated final frame after valid input to check that stale output is never republished. Live timing and physical units remain outside this review.

## Execution v1 — M1 and M2 complete

Built with the README colcon command in isolated Humble containers.
Checked 20 recorded frames per side with the README subscriber and launch
commands, verification_mode enabled, using CPU at a requested 10 Hz and
RTX 4090 Vulkan at a requested 30 Hz. Each run matched all 160 messages
against the original BGR streams and separately computed Solver outputs.
The default best-effort run lost early frames during discovery. Verification
uses reliable transient-local delivery and waits for matched subscribers.

Running replay_node with a missing frames path or 840001 bytes of input
exited 1 before publisher creation. No sensor or robot was used.

## Implementation review v1 — Approved (M1 and M2)

Independently rebuilt the package in isolated Humble and reran verification at 10 Hz on CPU using five recorded frames per side. Both sides matched all four streams against raw pixels and existing independent Solver outputs (40 messages). Checked input size rejection before publisher construction and the recorded negative tests. GPU results rely on the execution record. Approval covers offline replay only. License selection remains with the repository owner.

## Release decision v1 — Approved

M1 and M2 pass offline acceptance together. Hardware checks and tools integration remain separate milestones.
