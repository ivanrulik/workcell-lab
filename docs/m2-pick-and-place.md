# M2 simulated vacuum pick-and-place

M2 moves the orange workpiece from the source to the destination in the Intrinsic-managed Gazebo scene. A run passes when the part reaches the destination within tolerance, settles on its support, and the simulated arm returns to its home joint pose.

## Run it

Deploy the pinned M1 cell in simulation mode and follow its [Gazebo and grpcurl setup](m1-local-simulation.md). Copy the repository's `simulation/m2` directory to `~/project/m2` in the Ubuntu guest. Keep the managed Gazebo viewer open. The runner uses Python's standard library and the `protoc` and schemas from the pinned M1 build.

```bash
python3 ~/project/m2/run.py
```

This command requires the guest's local Kubernetes context, enabled ICON instance `icon` on `localhost:17080`, and managed Gazebo partition `intrinsic_sim`. It verifies the simulator binary, Gazebo HAL stub image, simulated ICON ticks, readiness and the arm/tool entities before sending commands. It refuses an arm that already has an ICON session. The runner creates two static supports and a dynamic 0.10 kg workpiece, replacing its own old part if present. After a nominal run, restart the managed M1 scene before another run because Gazebo keeps the detached plugin loaded. If a run stops after plugin installation, restart the scene before retrying.

To exercise the failure branch first, run:

```bash
python3 ~/project/m2/run.py --miss
```

That offsets the workpiece by +100 mm on world Y. Expect a nonzero exit with `Grasp unconfirmed; transfer skipped, arm returned home`. The runner checks that the workpiece stayed at the offset source. Run the nominal command again to put the part at the destination.

## Frames and checks

The reference frame is the managed Gazebo `default` world, in metres. M2 uses application frames referenced to those axes. The source and destination are workpiece-centered frames. The approach and home are tool frames at the VGC10 distal-face center, resolved from the simulated `tool0` pose and the verified 0.1005 m local-Z offset.

| Frame | Definition |
| --- | --- |
| `source` | Part center at `(0.5400, 0.0000, 0.7745)`. Its top face is 20 mm higher. |
| `destination` | Part center at `(0.445681, -0.304907, 0.7745)` and yaw −0.6 rad. The same world-Z rotation maps the source center here. |
| `source_approach` | Downward-facing tool above the source. A3 decreases by 0.20 rad and A5 increases by 0.20 rad from the contact joint goal, lifting the workpiece about 102 mm. |
| `destination_approach` | Same raised joint pose with A1 advanced by 0.6 rad. |
| `home` | Nominal tool pose for joint targets `(0, −π/2, π/2, 0, 0, 0)` rad. |

The workpiece is 75 × 75 × 40 mm. An 8 mm Euclidean tolerance on grasp and final center is roughly one tenth of the part width, leaves room for contact pose error, and is well below the 100 mm deliberate miss and 319 mm station separation. A grasp also requires the tool's local +Z axis to point down within about 5°. Final orientation must be within 3° of the destination yaw to allow for small settling shifts. Release requires a Gazebo `detached` event before retraction, less than 1 mm settled part drift over a 0.5 s observation at home, and at least 75 mm tool-to-part separation. Each arm move checks sensed joint arrival within 0.003 rad per joint for three consecutive samples.

## Execution and fidelity

A small blocking sequence tree advances through approach, descend, vacuum-on and geometric grasp confirmation, lift and lift confirmation, transfer, descend, vacuum-off, retract, home, and final assertions. A failed grasp condition short-circuits the carry sequence and takes the retreat/home branch. Motion uses Core's ICON `intrinsic.point_to_point_move` action with caps of 0.4 rad/s, 0.6 rad/s², and 2 rad/s³, reduced further if the application limits are tighter.

The runner requests the statically linked Gazebo `DetachableJoint` against KUKA `tool0` and the designated workpiece `body` only after the geometric gate passes. The managed Gazebo 10.5.0 source lacks the later `initial_attach` parameter, so the system is absent before a confirmed geometric grasp and starts attached when loaded. The runner waits for Gazebo's `attached` event before lifting, samples the tool-to-box transform during carry, and waits for `detached` before retraction. Gazebo's solver moves the box under a fixed joint with gravity and contact on the supports. The runner sends no workpiece pose updates. The solver models neither vacuum pressure nor force-dependent seal failure. The workpiece stays in the managed Gazebo world, outside Core's ObjectWorld and collision planning.

## Observed result

On the preserved Ubuntu guest, the deliberate 100 mm miss exited with status 1, left the part at its offset source, and returned home without loading the joint or visiting either destination target. The nominal run received both joint state events and lifted the box 0.1018 m. In 38 carry samples the maximum drift relative to the attached tool was 0.000027 m and 0.0136°. The settled center was `(0.445683358, -0.304908057, 0.774499938)` m in Gazebo `default`, with yaw about −0.600 rad. The arm returned home and the tool finished 0.4673 m from the box.
