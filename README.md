# Workcell Lab

A simulation-first learning project for building a small robotics application with [Intrinsic Core](https://github.com/intrinsic-ai/intrinsic-core). The first planned application uses a simulated KUKA KR 10 R1100-2 and a model of the commercial OnRobot VGC10 vacuum gripper to move a part between two stations.

**Status:** The M1 KUKA and VGC10 proxy workcell ran locally in Intrinsic Core and Gazebo. See the local simulation record for the setup and evidence.

## Why this project exists

The goal is to learn the Intrinsic Core workflow in a workcell small enough to understand end to end: define assets and frames, deploy in simulation, execute a behavior tree, and verify the outcome. Each milestone should produce something observable and document what was learned. The application may later serve as a starting point for work, but this first version targets learning in simulation.

## Planned use of Intrinsic Core

- **Deployment and simulation.** Use the local Core runtime and its Bazel solution deployment workflow. Start from the KUKA KR 10 R1100-2 asset and ICON controller configuration documented in the upstream swap tutorial. OMTS is a reference solution, and its packaged KUKA cell is a stub.
- **Application logic.** The upstream Python [Solution Building Library](https://github.com/intrinsic-ai/intrinsic-core/blob/main/.agents/skills/intrinsic-core-solution-building/SKILL.md) (`intrinsic.solutions`) is the reference API for connecting to the deployed solution, composing a behavior tree from installed skills, running it through the Executive, and querying ObjectWorld for frames and the final part pose. Core's motion planning and ICON control sit below the application layer. The exact motion skills and direct API dependencies will be selected during implementation.
- **Vacuum tool.** Evaluate the Core suction-gripper interface or use a simulation adapter for vacuum commands, grasp indication, and simulated attachment and release. M1 defines a VGC10 envelope proxy and a provisional simulated mount.

The M1 setup pins a Core release and defines a provisional simulation cell.

## Planned first run

1. Start a local Intrinsic Core runtime and deploy the KUKA workcell in simulation.
2. Inspect the robot, tool, part, and station frames.
3. Run a pick-and-place cycle: approach, enable suction, confirm grasp state, transfer, release, and return home.
4. Check the final world state and produce a clear pass or failure result.

See the [roadmap](docs/roadmap.md) for milestones and acceptance criteria. No physical robot motion is part of the initial scope.

## Documentation

- [Engineering principles](docs/engineering-principles.md) govern design and review.
- [M1 local simulation](docs/m1-local-simulation.md) records the pinned setup, workcell geometry, and verification.
- [M2 simulated pick-and-place](docs/m2-pick-and-place.md) gives the run command, acceptance checks and simulation limits.
- [M3 repeated cycles](docs/m3-repeatable-cycles.md) describes same-scene reattachment and missed-grasp recovery.
- [M4 simulated palletizing](docs/m4-palletizing.md) gives tray configuration, occupancy recovery and verification.
- [Decisions](docs/decisions/README.md) explain durable choices and their tradeoffs.
- [Change records](docs/changes/README.md) connect each commit or PR to decisions and verification.
- [Agent guidance](AGENTS.md) describes the repository workflow for contributors and coding agents.

## Upstream references

- [Intrinsic Core getting started](https://github.com/intrinsic-ai/intrinsic-core/blob/main/developer_resources/learn/tutorials/getting_started.md)
- [KUKA asset swap tutorial](https://github.com/intrinsic-ai/intrinsic-core/blob/main/developer_resources/learn/tutorials/swap_assets.md)
- [Open Machine Tending Solution](https://github.com/intrinsic-ai/intrinsic-omts)
- [OnRobot VGC10 product and technical data](https://onrobot.com/en/products/vgc10)

This is an independent learning project. “Intrinsic” and “Intrinsic Core” are trademarks of Intrinsic Innovation LLC; OnRobot and KUKA retain their respective marks. Compatibility with a physical KUKA KR 10 R1100-2 and VGC10 assembly has not been verified.
