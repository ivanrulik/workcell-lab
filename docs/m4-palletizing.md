# M4 simulated palletizing

M4 uses the [managed M1 scene](m1-local-simulation.md) with Core `20261022.0` and the [M3 detached-start patch](m3-repeatable-cycles.md). Stage the complete `simulation/m2` directory on the isolated Ubuntu guest. Start with a newly deployed managed scene using the [M2 stop and redeploy procedure](m2-pick-and-place.md#restart-after-a-nominal-run-or-uncertain-attachment). Use the existing patched build when available.

From the staged directory:

```bash
python3 -B palletize.py
python3 -B palletize.py --status
```

The first command fills remaining slots in row order. The second reports occupancy after rechecking the simulator, workpiece IDs and poses. Run an individual slot with `--slot r1c1`. Use `--grid path/to/grid.json` to select a different layout on a fresh scene. The [default grid](../simulation/m2/tray.json) has two rows and columns. Columns advance along world +X and rows along world −Y. The JSON origin is the first box center in XY. The box-center Z remains 0.7745 m. Each axis has one or two slots with 0.125–0.17 m pitch. Slot centers must lie within X `[0.32, 0.55]` m and Y `[-0.50, -0.28]` m. These are input bounds. The default centers are `(0.35, -0.31)`, `(0.48, -0.31)`, `(0.35, -0.44)` and `(0.48, -0.44)` m.

The runner computes contact and 102 mm higher approach targets with a planar IK solve from the pinned KUKA asset. ICON checks joint target limits. The runner checks the measured TCP at each waypoint and checks that the tool faces down. Each transfer requires stationary home before registration or source mutation, grasp acknowledgement before lift, sampled tool-relative hold within 8 mm and 3°, and detach acknowledgement before retreat. Stationary home and five settled box samples precede occupancy commit. Earlier boxes are rechecked by ID and pose over five samples. Each sample must remain within 1 mm and 0.5° of the recorded settled pose, using the same tolerances as the within-run settling check. The original baseline is retained across runs to detect accumulated drift. For every occupied slot, the runner checks the state publisher and the subscribers on both attach and detach against the verified Gazebo provider and refuses unexpected endpoint wiring. These observations cover the sampled points and the default arrangement. Swept clearance and general collision planning remain unverified.

## Failure and retry

To exercise a miss on a partially filled default tray:

```bash
python3 -B palletize.py --slot r1c1
python3 -B palletize.py --slot r1c2 --miss
python3 -B palletize.py --status
python3 -B palletize.py --slot r1c2
python3 -B palletize.py
python3 -B palletize.py --status
```

The miss exits nonzero after returning home and verifying the box at its offset source. It leaves the slot unoccupied. A retry of that slot resets only its ungrasped source box by entity ID. A normal cycle spawns a new box at the nominal source. Each placed box retains its own model name, entity ID and Gazebo joint topics. There are no pose writes during carry or to placed boxes.

A pending checkpoint, changed simulator or layout, unexpected model or joint topics, changed workpiece identity, or unverified placement blocks automatic continuation. For a pending attempt or changed layout, redeploy the managed scene. The checkpoint lives under `~/.local/state/workcell-lab/m2/` with suffix `.pallet.json` and is scoped to the Gazebo pod and container identities. Keep old checkpoints. Legacy checkpoints lack a committed pose baseline and require managed redeployment before using this runner. Verification assumes exclusive access to the simulator's object and joint interfaces. Use the separate managed viewer for inspection.

## Verification

The preserved Ubuntu guest reused the managed Core and Bazel cache. Patched Gazebo Sim 10.5.0 ran image digest `sha256:2672f0755beef536461a579496a81be7325f6c39eac806ec52622fbe21058af6`. All placements, the miss and recovery used Gazebo pod `b8506c51-e950-40d5-b950-63d33af5f7ed`, container prefix `1025d44aadc43` and ICON pod `5f05fb35-beda-4867-82b5-608533ea6c38`.

| Slot | Workpiece entity | Final center in Gazebo world (m) | Final yaw (rad, nominal rounded) |
| --- | --- | --- | --- |
| r1c1 | 55 | (0.350001, −0.310001, 0.774500) | −0.725 |
| r1c2 | 60 | (0.480039, −0.310017, 0.774500) | −0.573 |
| r2c1 | 65 | (0.350003, −0.439991, 0.774500) | −0.899 |
| r2c2 | 70 | (0.480004, −0.440025, 0.774500) | −0.742 |

The final pose snapshot matched all four recorded centers. The largest observed sampled carry drift across the four placements was 17 µm and 0.0135°. Each carry lifted 0.1018 m. A new runner refused occupied `r1c1`. Invalid `r9c9` exited before cluster access. After the deliberate 100 mm miss in `r1c2`, a separate status process verified 1/4 occupancy. The next process reset and successfully moved entity 60. A separate final status process verified 4/4 occupancy. The GUI remained open with the arm home and four boxes on the tray.

On the host, `python3 -B -m unittest discover -s simulation/m2 -q` passed 30 tests. On the guest, `python3 -B -m unittest discover -q` from the staged directory passed the same 30. Local evidence includes exact commands, matched host and guest hashes, runner logs, final pose and pod snapshots, and a viewer-window-only recording of the final placement.

Live interruption after a tray slot went pending, changed layout, power loss and resuming occupancy across a simulator restart were outside this run. The offline suite exercised a pending checkpoint before a simulated scene write and verified refusal on reopening it.

### Occupancy review verification

The review rerun used the same patched image on preserved Ubuntu guest with Gazebo pod `07a78846-110c-445e-99f9-f530cf8e7498`, container prefix `d101fd846272c`, and ICON pod `89fb383e-6723-4c9b-bff0-0b1fd2caecd5`. It used the commands in [Failure and retry](#failure-and-retry) with separate status and refusal checks after the first placement. The occupied slot refused a second `--slot r1c1`. The command `--slot r9c9` refused before simulator access. The deliberate miss left occupancy at 1/4 and the retry reused source entity 60. All four placements passed on that scene using entities 55, 60, 65 and 70. Maximum sampled carry drift was 25 µm and 0.0280° across these placements.

The host and guest offline commands above each passed 32 tests. Regression cases reject unexpected, absent or foreign attach and detach endpoints, translation and orientation drift from a reopened checkpoint, legacy checkpoints, and oversized integer coordinates or pitch before runtime access. These negative cases were exercised offline. The live rerun used expected wiring and an unchanged layout. Live pending interruption, occupancy across simulator restart, between-sample motion and swept clearance remain unverified.
