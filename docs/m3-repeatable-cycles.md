# M3 repeatable simulation cycles

M3 reuses the pinned [M2 cell, frames, and verification tolerances](m2-pick-and-place.md). The runner supports repeated cycles on one managed Gazebo server and preserves the simulated-target binding, grasp gate, state acknowledgements, home verification and five-sample placement and settling checks.

From the isolated Ubuntu guest after deploying the M1 cell, copy this branch's `simulation/m2` directory to `~/project/m2`, then run:

```bash
python3 ~/project/m2/run.py --cycles 3
```

The runner prints the server pod UID and container ID for each cycle and refuses to continue if Gazebo or ICON changes identity. It uses an independent ICON control session for each cycle. Between cycles it resets the same dynamic box to the source with a single Gazebo pose request and checks the resulting position and orientation. The retained DetachableJoint stays detached during that reset. On the first valid grasp the system is loaded, then on subsequent grasps it receives the pinned plugin's attach command. Each carry requires an attached event before lift and a detached event before retraction. There are no box pose updates during carry.

The guest-local record identifies the detached workpiece only after the full cycle passes. Before issuing an attachment request the runner records unknown state. A missing acknowledgement, unknown record, missing joint state topic for a recorded attachment system, or changed workpiece identity stops further cycling. Use the [managed restart procedure](m2-pick-and-place.md#restart-after-a-nominal-run-or-uncertain-attachment) if the state is unknown. A retained system created before this branch may require that restart once.

To demonstrate a recoverable geometric miss, move the box 100 mm off the contact target, then run a nominal cycle again in the same scene:

```bash
python3 ~/project/m2/run.py --miss
python3 ~/project/m2/run.py
```

The first command intentionally exits nonzero after retreating home without transfer. Run the second separately after confirming the miss diagnostic. Both fixed stations and joint targets are inherited from M2. Configurable stations and automatic recovery from an interrupted or ambiguous attachment remain outside this increment.

## Managed Gazebo acceptance

On the preserved Ubuntu guest, all three cycles passed in a single `--cycles 3` invocation. The Gazebo pod UID and container ID stayed the same, and every cycle used workpiece entity 55. Each run confirmed attachment, lifted 0.1018 m, confirmed detachment, returned home and passed the five-sample settled-placement checks.

| Cycle | Settled center in Gazebo world (m) | Carry samples | Maximum relative drift |
| --- | --- | --- | --- |
| 1 | `(0.445683358, -0.304908057, 0.774499938)` | 38 | 30 µm, 0.0092° |
| 2 | `(0.445681791, -0.304907387, 0.774499189)` | 38 | 30 µm, 0.0092° |
| 3 | `(0.445683358, -0.304908057, 0.774499938)` | 39 | 30 µm, 0.0092° |

The next run on the same server exercised the 100 mm miss. It exited with status 1, skipped attachment and transfer, left the box at the offset source, and returned home. A subsequent nominal run on that server and box passed, with final center `(0.445680353, -0.304906920, 0.774499435)` m.

Offline, `python3 -B -m unittest discover -s simulation/m2` passed 11 tests, including regressions for retained workpiece identity and reattach without reinstalling the plugin. Logs and the viewer-only clip stayed on the test host.
