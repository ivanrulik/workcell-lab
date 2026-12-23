# M2 simulated vacuum pick-and-place

This guide records the M2 verification and restart procedure. For the current runner's repeated-cycle behavior, see [M3 repeated cycles](m3-repeatable-cycles.md).

M2 moves the orange workpiece from the source to the destination in the Intrinsic-managed Gazebo scene. A run passes when the part reaches the destination within tolerance, settles on its support, and the simulated arm returns to its home joint pose.

## Run it

Deploy the pinned M1 cell in simulation mode and follow its [Gazebo and grpcurl setup](m1-local-simulation.md). Copy the repository's `simulation/m2` directory to `~/project/m2` in the Ubuntu guest. The managed Gazebo viewer is optional. The runner uses Python's standard library and the `protoc` and schemas from the pinned M1 build.

```bash
python3 ~/project/m2/run.py
```

This command requires the isolated M1 guest with one Kubernetes node named `workcell-lab-m1`, the local API at `127.0.0.1:6443` from `~/.kube/config`, and the managed Gazebo partition `intrinsic_sim`. It verifies that the simulator, ICON and HAL pods share that node, checks the simulator executable, HAL stub image, shared HAL socket location and live Gazebo transport providers, and checks simulator logs for the ICON ticks. It opens a temporary loopback port-forward to port 9090 of the verified ICON pod. Motion never uses the independent `localhost:17080` solution-management endpoint. The runner refuses a busy arm and creates only the two M2 supports and dynamic 0.10 kg box.

To exercise the failure branch first, run:

```bash
python3 ~/project/m2/run.py --miss
```

That offsets the workpiece by +100 mm on world Y. Expect a nonzero exit with `Grasp unconfirmed; transfer skipped, arm returned home`. The runner checks that the workpiece stayed at the offset source. Run the nominal command again to put the part at the destination.

### Restart after a nominal run or uncertain attachment

Gazebo retains the plugin after release. The runner records a local attempt marker keyed to the simulator pod UID and container ID before requesting attachment. An attempted attach or an uncertain detach requires a fresh managed scene before retrying. On confirmation failure the runner exits without issuing further arm motion. Leave the marker in place.

From the guest, restart using the existing built M1 launcher:

```bash
set -eu
old=$(kubectl -n app-resources get pod rs-gazebo-simulator-0 -o jsonpath='{.metadata.uid}')
~/bin/inctl solution stop --address localhost:17080
if kubectl -n app-resources get pod rs-gazebo-simulator-0 >/dev/null 2>&1; then
  kubectl -n app-resources wait --for=delete pod/rs-gazebo-simulator-0 --timeout=120s
fi
cd ~/intrinsic-core
bazel-bin/workcell_lab/workcell_lab --address localhost:17080 --operation_mode=sim
kubectl -n app-resources wait --for=condition=Ready \
  pod/rs-gazebo-simulator-0 pod/rs-icon-0 pod/rs-kuka-rsi-hal-module-0 --timeout=120s
new=$(kubectl -n app-resources get pod rs-gazebo-simulator-0 -o jsonpath='{.metadata.uid}')
test -n "$new" && test "$new" != "$old"
printf 'Simulator pod UID %s -> %s\n' "$old" "$new"
```

The next runner invocation checks the new pod and container identity and refuses a scene that still exposes the M2 joint state topic. If the old pod is already gone, redeploy from the existing launcher and compare the new UID with the identity printed in the prior run log.

## Frames and checks

The reference frame is the managed Gazebo `default` world, in metres. M2 uses application frames referenced to those axes. The source and destination are workpiece-centered frames. The approach and home are tool frames at the VGC10 distal-face center, resolved from the simulated `tool0` pose and the verified 0.1005 m local-Z offset.

| Frame | Definition |
| --- | --- |
| `source` | Part center at `(0.5400, 0.0000, 0.7745)`. Its top face is 20 mm higher. |
| `destination` | Part center at `(0.445681, -0.304907, 0.7745)` and yaw −0.6 rad. The same world-Z rotation maps the source center here. |
| `source_approach` | Downward-facing tool above the source. A3 decreases by 0.20 rad and A5 increases by 0.20 rad from the contact joint goal, lifting the workpiece about 102 mm. |
| `destination_approach` | Same raised joint pose with A1 advanced by 0.6 rad. |
| `home` | Nominal tool pose for joint targets `(0, −π/2, π/2, 0, 0, 0)` rad. |

The workpiece is 75 × 75 × 40 mm. An 8 mm Euclidean tolerance on grasp and final center is roughly one tenth of the part width, leaves room for contact pose error, and is well below the 100 mm deliberate miss and 319 mm station separation. A grasp also requires the tool's local +Z axis to point down within about 5°. Release requires a Gazebo `detached` event before retraction. After home, five observations with at least 0.5 s between the first and last require placement within 8 mm and 3°, tool separation of at least 75 mm, and at most 1 mm and 0.5° drift from the first sample. This is a sampled settling check. Each arm move checks six finite sensed joint positions within 0.003 rad of their goals for three consecutive samples.

## Execution and fidelity

A small blocking sequence tree advances through approach, descend, vacuum-on and geometric grasp confirmation, lift and lift confirmation, transfer, descend, vacuum-off, retract, home, and final assertions. A failed grasp condition short-circuits the carry sequence and takes the retreat/home branch. Motion uses Core's ICON `intrinsic.point_to_point_move` action with caps of 0.4 rad/s, 0.6 rad/s², and 2 rad/s³, reduced further if the application limits are tighter.

The runner requests the statically linked Gazebo `DetachableJoint` against KUKA `tool0` and the designated workpiece `body` only after the geometric gate passes. The managed Gazebo 10.5.0 source lacks the later `initial_attach` parameter, so the system is absent before a confirmed geometric grasp and starts attached when loaded. The runner waits for Gazebo's `attached` event before lifting, samples the tool-to-box transform during carry, and waits for `detached` before retraction. Gazebo's solver moves the box under a fixed joint with gravity and contact on the supports. The runner sends no workpiece pose updates. The solver models neither vacuum pressure nor force-dependent seal failure. The workpiece stays in the managed Gazebo world, outside Core's ObjectWorld and collision planning.

## Observed result

On the preserved Ubuntu guest, stopping and redeploying M1 produced a new Gazebo pod UID and container ID. On that fresh scene, the deliberate 100 mm miss exited with status 1, left the part at its offset source, and returned home without loading the joint or visiting either destination target. The nominal run received both joint state events and lifted the box 0.1018 m. In 37 carry samples the maximum drift relative to the attached tool was 0.000006 m and 0.0078°. The final settled center was `(0.445681138, -0.304906886, 0.774499993)` m in Gazebo `default`, with yaw about −0.600 rad. The arm returned home and the tool finished 0.4673 m from the box.

Run the offline regressions with `python3 -B -m unittest discover -s simulation/m2` from the project root. These cover binding rejection, missing joint events, retry guarding, truncated and nonfinite telemetry, and angular settling. Confirmation timeouts were injected offline. The guest and Core build cache were reused.
