# G1-WS force conventions and validation

## Flat fingertips

Xense confirmed the sensor reports force in N and torque in N·mm. The driver preserves these units in live and replay messages. Multiply torque by 0.001 for consumers expecting N·m.

- `Force` estimates a vector at each of 35 × 20 points from displacement relative to `Mesh3DInit`. X and Y are tangential. Inward pressure gives negative Z.
- `ForceNorm` on these flat fingertips is `[0, 0, Fz]` in the fixed sensor frame, even when the silicone deforms. Use `Force[..., 2]` for the signed normal component. The driver omits this redundant field. Curved sensors can have different local normals.
- `ForceResultant` stores `[Fx, Fy, Fz, Tx, Ty, Tz]`. Sum the force vectors and compute moments about the initial grid center. Use the initial positions for the lever arms.

### Press and slide test (2026-12-31)

Across 2,100 frames from two G1-WS fingertips, every point matched `ForceNorm = [0, 0, Fz]` exactly. Offline replay of selected frames with C++ SDK 0.4.1 reproduced the initial-grid moments within 0.00001 N·mm.

## Manufacturer guidance

Per fingertip, Xense recommends staying within **25 N normal** and **15 N tangential**. The brief 40 N indenter test establishes no continuous load rating. The illustration shows contact examples, not Robotiq commands.

Broad, flat contact may produce too little visible silicone deformation for a reliable grip force estimate.

<details>
<summary>厂家回复原文与接触示意图（2026-12-31 归档）</summary>

1. 25N
2. 15N
3. 按量程来最好，我们测试过用压头瞬时40N按压，没什么问题
4. 按量程来

![厂家图示：钝体 40N+，小物件 20N，尖角 10N](g1-ws-contact.png)

</details>

## Robotiq 2F-85 bench test (2026-12-31)

At 0.08 m/s, we recorded one grasp per setting shown below. Each pair gives the left / right mean magnitude of the zero-corrected three-axis force (N) over the last 1 s of a 2 s hold or the last 3 s of a 5 s hold.

| Contact (hold) | 10 N command | 20 N command | 40 N command |
|---|---:|---:|---:|
| Fingertip to fingertip (2 s) | 0.07 / 0.12 | 0.46 / 0.29 | 0.42 / 0.69 |
| Foam (2 s) | 1.19 / 0.22 | 5.43 / 2.73 | 0.01 / 0.00 |
| 3D-printed part (5 s) | 14.99 / 15.44 | 14.56 / 16.48 | 14.44 / 20.36 |

- Xense readings did not consistently increase with the Robotiq force command.
- Material, contact area and silicone deformation can affect the response.
- Actual grip force was not independently measured. Do not use these readings for force calibration.
