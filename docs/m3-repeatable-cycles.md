# M3 repeatable simulation cycles

M3 reuses the pinned [M2 cell, frames, and verification tolerances](m2-pick-and-place.md). The runner supports repeated cycles on one managed Gazebo server and preserves the simulated-target binding, grasp gate, state acknowledgements, home verification and five-sample placement and settling checks.

Use the [M1 setup](m1-local-simulation.md) on the isolated Ubuntu guest. Copy this branch's `simulation/m2` directory to `~/project/m2`. After staging the M1 package, build it with the detached-start patch against Core `20261022.0` and Gazebo Sim `10.5.0`:

```bash
cd ~/intrinsic-core
bash ~/project/m2/gazebo_patch/stage.sh "$PWD"
~/bin/bazel build --jobs=4 --local_resources=memory=8192 //workcell_lab:workcell_lab
```

This stages a Gazebo module override in the guest's Core checkout. Follow the [managed stop and redeploy procedure](m2-pick-and-place.md#restart-after-a-nominal-run-or-uncertain-attachment) if a cell is already running. For a first deployment, start at the built launcher command in that procedure and wait for the simulator, ICON and simulated hardware module pods to be ready. Run:

```bash
python3 ~/project/m2/run.py --cycles 3
```

The runner prints the server pod UID and container ID for each cycle and refuses to continue if Gazebo or ICON changes identity. It uses an independent ICON control session for each cycle. Between cycles it resets the same dynamic box to the source with a single Gazebo pose request and checks the resulting position and orientation. The retained DetachableJoint stays detached during that reset. On the first valid grasp the runner installs the system in its detached state and waits for both joint endpoints to appear. Every grasp explicitly requests attachment once, after the listener is armed. Each carry requires an attached event before lift and a detached event before retraction. There are no box pose updates during carry.

The guest-local record identifies the detached workpiece only after the full cycle passes. Before issuing an attachment request the runner records unknown state. A missing acknowledgement, unknown record, missing joint state topic for a recorded attachment system, or changed workpiece identity stops further cycling. Use the [managed restart procedure](m2-pick-and-place.md#restart-after-a-nominal-run-or-uncertain-attachment) if the state is unknown. A retained system created before this branch may require that restart once.

The runner requires exclusive control of the M2 joint topics and workpiece. Avoid concurrent pose writes, model replacement, or external attach and detach commands. The reset checks the recorded box ID before mutation, sends an ID-only pose request, then checks identity and pose in subsequent telemetry. Gazebo queues the pose write. The service reply alone does not establish the resulting pose.

Joint transitions check the simulator pod's state publisher and command subscriber in Gazebo discovery. The runner rejects other state subscribers and command publishers, waits for its own state subscription to appear, and requires the listener to be alive with no queued output immediately before issuing a command. It reads one state event and checks the publisher again. The stock state message carries no request ID, so this confirmation depends on exclusive joint control. A missing, early or mismatched event requires a restart before further motion.

During review verification, the stricter runner passed three nominal cycles on a retained joint in the same server with box 55. The maximum sampled drift was 30 µm and 0.0136°. After the guest went offline, first attach timed out twice under f880782. The first timeout followed a container restart under the same pod UID. The second followed a full redeploy with a new pod UID. The runner stopped before lift and required a restart in both cases. The lazy install advertises its publisher and can emit its first event before the transport connection is ready. After a further redeploy, the 100 mm missed grasp and subsequent nominal recovery passed on that server with the same box. Those runs predate the detached-start patch. The stock 10.5.0 plugin starts with an attach request already pending and publishes its one-shot state from the first eligible simulation update. The patch separates installation from the request. It exposes a distinct plugin alias so an unpatched simulator cannot silently auto-attach.

Three additional cycles passed after that recovery with the same Gazebo pod UID, container ID and box ID throughout the miss, recovery and three-cycle run. The three final centers were `(0.445681070, -0.304906848, 0.774499900)`, `(0.445681791, -0.304907387, 0.774499189)` and `(0.445680353, -0.304906920, 0.774499435)` m. Maximum sampled drift in those three cycles was 27 µm and 0.0145°.

To demonstrate a recoverable geometric miss, move the box 100 mm off the contact target, then run a nominal cycle again in the same scene:

```bash
python3 ~/project/m2/run.py --miss
python3 ~/project/m2/run.py
```

The first command intentionally exits nonzero after retreating home without transfer. Run the second separately after confirming the miss diagnostic. Both fixed stations and joint targets are inherited from M2. Configurable stations and automatic recovery from an interrupted or ambiguous attachment remain outside this increment.

## Detached-start validation

The acceptance run used Core `20261022.0` with Gazebo Sim `10.5.0` plus the detached-start patch. The managed simulator image digest was `sha256:2672f0755beef536461a579496a81be7325f6c39eac806ec52622fbe21058af6`.

For each independently stopped and redeployed scene, run `--cycles 3`, then the expected nonzero `--miss`, then one nominal invocation. Compare the pod UID and container ID across all five attempts per scene and confirm both change at every redeploy. Each invocation checks the Gazebo HAL stub and its binding to the local ICON control endpoint before motion.

Each of the three deployments passed all three consecutive cycles and the nominal recovery. On each 100 mm miss, the runner returned home with the workpiece at the offset source and issued neither attach nor transfer. Within each deployment the server identity stayed constant and the runner retained box entity 55. All 12 successful carries confirmed attach before lift and detach before retreat, lifted 0.1018 m and passed the settled pose, release and home checks.

| Scene | Gazebo pod UID | Container ID prefix | Successful cycles | Largest carry drift |
| --- | --- | --- | --- | --- |
| 1 | `bf88f1e3-4266-4255-a7cb-3d1997e3c638` | `d02a1c6f5ff0` | 3 + recovery | 30 µm, 0.0132° |
| 2 | `1625484a-31af-4086-9488-ba2ee31f76b2` | `94f187beab13` | 3 + recovery | 27 µm, 0.0145° |
| 3 | `ce3c34bf-282a-4814-aa67-ef00aaf100d4` | `b351276edc52` | 3 + recovery | 30 µm, 0.0130° |

The largest sampled final center error was 2.40 µm relative to the Gazebo world destination. After the last recovery the settled center was `(0.445681791, -0.304907387, 0.774499189)` m with a 0.4673 m tool separation. No attach confirmation timed out during these attempts. Confirmation still depends on exclusive joint control, and the three starts do not establish a long-run failure rate.

The first-grasp ordering test failed against the previous runner, which used the plugin installation as the attach trigger. All 18 offline tests passed on the host and guest with the fix. The staged Bazel target rebuilt successfully on the preserved guest. A clean guest install was outside this rerun.

## Earlier managed Gazebo acceptance

On the preserved Ubuntu guest, all three cycles passed in a single `--cycles 3` invocation. The Gazebo pod UID and container ID stayed the same, and every cycle used workpiece entity 55. Each run confirmed attachment, lifted 0.1018 m, confirmed detachment, returned home and passed the five-sample settled-placement checks.

| Cycle | Settled center in Gazebo world (m) | Carry samples | Maximum relative drift |
| --- | --- | --- | --- |
| 1 | `(0.445683358, -0.304908057, 0.774499938)` | 38 | 30 µm, 0.0092° |
| 2 | `(0.445681791, -0.304907387, 0.774499189)` | 38 | 30 µm, 0.0092° |
| 3 | `(0.445683358, -0.304908057, 0.774499938)` | 39 | 30 µm, 0.0092° |

The next run on the same server exercised the 100 mm miss. It exited with status 1, skipped attachment and transfer, left the box at the offset source, and returned home. A subsequent nominal run on that server and box passed, with final center `(0.445680353, -0.304906920, 0.774499435)` m.

Offline, `python3 -B -m unittest discover -s simulation/m2` passed 11 tests, including regressions for retained workpiece identity and reattach without reinstalling the plugin. Logs and the viewer-only clip stayed on the test host.
