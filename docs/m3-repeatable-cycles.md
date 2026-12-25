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

The guest-local record identifies the workpiece as detached after an acknowledged detach. Before issuing an attachment request the runner records unknown state. A missing acknowledgement, unknown record, missing joint state topic for a recorded attachment system, or changed workpiece identity stops further cycling. Use the [managed restart procedure](m2-pick-and-place.md#restart-after-a-nominal-run-or-uncertain-attachment) if the state is unknown. A retained system created before this branch may require that restart once.

The runner requires exclusive control of the M2 joint topics and workpiece. Avoid concurrent pose writes, model replacement, or external attach and detach commands. The reset checks the recorded box ID before mutation, sends an ID-only pose request, then checks identity and pose in subsequent telemetry. Gazebo queues the pose write. The service reply alone does not establish the resulting pose.

Joint transitions check the simulator pod's state publisher and command subscriber in Gazebo discovery. The runner rejects other state subscribers and command publishers, waits for its own state subscription to appear, and requires the listener to be alive with no queued output immediately before issuing a command. It reads one state event and checks the publisher again. The stock state message carries no request ID, so this confirmation depends on exclusive joint control. A missing, early or mismatched event requires a restart before further motion.

During review verification, the stricter runner passed three nominal cycles on a retained joint in the same server with box 55. The maximum sampled drift was 30 µm and 0.0136°. After the guest went offline, first attach timed out twice under f880782. The first timeout followed a container restart under the same pod UID. The second followed a full redeploy with a new pod UID. The runner stopped before lift and required a restart in both cases. The lazy install advertises its publisher and can emit its first event before the transport connection is ready. After a further redeploy, the 100 mm missed grasp and subsequent nominal recovery passed on that server with the same box. Those runs predate the detached-start patch. The stock 10.5.0 plugin starts with an attach request already pending and publishes its one-shot state from the first eligible simulation update. The patch separates installation from the request. It exposes a distinct plugin alias so an unpatched simulator cannot silently auto-attach.

Three additional cycles passed after that recovery with the same Gazebo pod UID, container ID and box ID throughout the miss, recovery and three-cycle run. The three final centers were `(0.445681070, -0.304906848, 0.774499900)`, `(0.445681791, -0.304907387, 0.774499189)` and `(0.445680353, -0.304906920, 0.774499435)` m. Maximum sampled drift in those three cycles was 27 µm and 0.0145°.

To demonstrate a recoverable geometric miss, move the box 100 mm off the contact target, then run a nominal cycle again in the same scene:

```bash
python3 ~/project/m2/run.py --miss
python3 ~/project/m2/run.py
```

The first command intentionally exits nonzero after retreating home without transfer. Run the second separately after confirming the miss diagnostic. See [configurable stations and recovery](#configurable-stations-and-recovery) for alternate placements and the interruption procedure.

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

## Configurable stations and recovery

Run from the staged guest directory. A station file specifies the source and destination A1 angles in radians. The runner maps both centers onto a downward-facing pose family at radius 0.540 m and box-center height 0.7745 m in the Gazebo `default` world. An angle `a` maps to `(0.540 cos(a), -0.540 sin(a), 0.7745)`. The box starts with zero yaw and settles at yaw `source_a1_rad - destination_a1_rad`. The approach raises the TCP by about 102 mm and draws it about 15 mm toward the base.

```bash
cd ~/project/m2
python3 run.py --stations stations/default.json --cycles 3
```

For the alternate configuration, stop and redeploy the managed scene using the [restart procedure](m2-pick-and-place.md#restart-after-a-nominal-run-or-uncertain-attachment), then run:

```bash
cd ~/project/m2
python3 run.py --stations stations/alternate.json --cycles 2
python3 run.py --stations stations/alternate.json --miss
python3 run.py --stations stations/alternate.json
```

The input bounds are −0.10 to +0.10 rad for source A1, +0.50 to +0.75 rad for destination A1, and at least 0.245 m of world-Y separation between support centers. The managed runs exercised the default pair `(0.00, 0.60)` and the alternate pair `(-0.08, 0.70)`. Other accepted pairs, including the boundaries, have no recorded managed run. The runner checks joint goals against the simulated ICON application limits, measures the TCP position within 8 mm and the downward direction at approach and contact, and validates five settled part samples. These are waypoint and final-pose checks. Swept-path clearance and a verified carry-drift bound are outside their scope. Changing a loaded support layout requires redeployment.

- **Failed grasp** exits after retreat and verified return home. The box must remain at the offset source. Run the same station file without `--miss` to retry.
- **Unreachable station** means the configuration is outside the station envelope or a joint target exceeds the limits reported by ICON. For the envelope case run `python3 run.py --stations stations/unreachable.json`. The runner rejects it before contacting Gazebo or ICON. Use a valid configuration.
- **Interrupted cycle** exits on SIGINT or SIGTERM. To exercise an interruption, send SIGINT to the guest runner immediately after it logs `Gazebo fixed joint: attached`. Invoke the same command again to exercise read-only reconciliation and refusal. The simulator identity, workpiece ID and joint topic provider must still match. The pinned joint system publishes transition events but the runner has no authoritative current-state query after losing acknowledgement. A matching pose by itself does not prove a rigid joint or a release.
- An acknowledged detach is recorded before retreat. A later invocation may proceed if it proves this detached checkpoint still applies to the same simulator and box, sees the expected state publisher, and verifies stationary home before registering actions or resetting the box. The gate requires three enabled-arm status samples with increasing ICON timestamps, spaced by at least 80 ms, each with six finite sensed positions and velocities. Every joint must be within 0.003 rad of home and below 0.001 rad/s in both reported velocity and speed calculated from consecutive timestamped positions. An arm moving inside the home tolerance can retry once it settles at home. A pending transition, home that cannot be verified after settling, unexpected provider or changed entity requires the [managed stop and redeploy procedure](m2-pick-and-place.md#restart-after-a-nominal-run-or-uncertain-attachment). Verify the new pod and container IDs before running nominal again. Leave the old checkpoint in place. Reconciliation sends no motion, pose reset, attach or detach command.

To reproduce the attached interruption with repeatable timing, use this supervisor from `~/project/m2` on the alternate scene:

```bash
python3 - <<'PYTHON'
import signal
import subprocess

with subprocess.Popen(
    ["python3", "run.py", "--stations", "stations/alternate.json"],
    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
) as runner:
    interrupted = False
    for line in runner.stdout:
        print(line, end="")
        if not interrupted and line.strip() == "Gazebo fixed joint: attached":
            runner.send_signal(signal.SIGINT)
            interrupted = True
    assert interrupted and runner.wait() == 1
PYTHON
python3 run.py --stations stations/alternate.json
```

The last command is the expected refusal. Follow the managed restart procedure and run it again to test recovery on a fresh server.

The guest runner uses an exclusive lock per simulator instance. The procedure still requires exclusive control of the simulator and workpiece from other tools.

### Station and recovery verification

On the preserved Ubuntu 26.04.1 guest with Core `20261022.0` and the patched Gazebo Sim `10.5.0` image above, the runner verified the local Gazebo stub and ICON binding before each motion test. The 22 offline tests passed on host and guest.

| Run | Gazebo pod UID / container ID prefix | Result and final box center in world metres |
| --- | --- | --- |
| Default, three cycles | `3dabb902-890e-497c-b0d0-044523480d85` / `02c3f1a6acf78` | All passed on box 55, ending at `(0.445683358, -0.304908057, 0.774499938)`. |
| Alternate, two cycles | `30cab7f1-96e3-4dc3-ac39-baa0a5467dd5` / `1c0eff8dae58` | Both passed on box 55, ending at `(0.413015394, -0.347877915, 0.774499189)`. |
| Alternate, 100 mm miss, then nominal | same alternate server and box | Miss skipped attachment and transfer and returned home. Retry placed the box at `(0.413014000, -0.347877278, 0.774499435)`. |
| Unreachable configuration | rejected before simulator access | Exit 1 with the station envelope diagnostic. |
| Alternate, interruption just after attach confirmation | same alternate server and box | SIGINT stopped before lift. Immediate retry verified the simulator and box and refused to move or reset. Before and after the refusal, tool and box center differences were about 0.46 µm and 5.92 µm. |
| Alternate, nominal after restart | `dbeab5a1-4c2d-4215-bed0-bf80613a4623` / `c8508f3fe6f6` | Verified new pod and container IDs, then passed at `(0.413015394, -0.347877915, 0.774499189)`. |

All seven completed cycles verified lift, release, settled placement and return home. Maximum sampled carry drift was 30 µm and 0.0155°. The final alternate scene remained running with the arm home and the box released. The live interruption exercised SIGINT with a pending attachment. SIGTERM and interruption after acknowledged detach were outside the live rerun.

### Stationary-home review verification

All 25 offline tests passed on host and guest. Run `python3 -B -m unittest discover -s simulation/m2 -q` on the host, or use `-s ~/project/m2` on the guest. The moving-at-home regression failed against the previous PR head. The new tests cover stale timestamps, missing velocities, nonfinite speeds and changing positions despite zero reported velocity.

In the managed alternate scene, a low-speed A1 jog showed that the simulated HAL can report zero sensed velocity during motion. On the repeated probe, A1 advanced from 0.000353 to 0.000537 rad in 92 ms, while reported velocity remained zero. The production stationary-home check calculated 0.002000 rad/s and refused to register actions or reset the box. The probe exercised this guard with live ICON responses and monitored registration and reset calls. An earlier probe crossed the home tolerance before sampling and was also refused. After the short jog returned home, the guard accepted three fresh stationary samples, and a nominal alternate cycle passed on the same server (pod `389f75f3-a190-49f3-a35a-ef66246ef198`, container prefix `190fc9567486`).

The managed rerun used Core `20261022.0` and patched Gazebo Sim `10.5.0` with the image digest listed above. Host and guest source hashes matched for the runner, offline tests and three station files. The runner SHA-256 was `b7b6afd1849303210e6d14f333067f5f4ac0bdcd9442aa713486392be3358b33`.

| Run | Gazebo pod UID / container ID prefix | Result |
| --- | --- | --- |
| Default, three cycles | `d1c1275b-6d8a-4a09-8ff5-4309e9f96568` / `1dd4a60a7206` | Three passes on box 55. |
| Alternate, two cycles | `841e54d0-9e4c-422f-8329-6ef186d5ac2a` / `86fd96869173` | Two passes on box 55. |
| Alternate, 100 mm miss and retry | Same alternate server and box | Expected miss and return home, then successful transfer. |
| Unreachable input | No simulator access | Rejected at station input validation. |
| SIGINT immediately after attach acknowledgement | Same alternate server and box | Next invocation refused motion and reset while attachment state was unknown. |
| Alternate after redeploy | `5b419057-f84c-4534-8122-73528b059743` / `7253977b44bb` | New server and successful transfer. |

SIGTERM, interruption after an acknowledged detach, power-loss durability and station boundary configurations remain untested in this rerun.
