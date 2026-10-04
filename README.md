# Workcell Lab

A simulation-first learning project for building a small robotics application with [Intrinsic Core](https://github.com/intrinsic-ai/intrinsic-core). The first planned application uses a simulated KUKA KR 10 R1100-2 and a model of the commercial OnRobot VGC10 vacuum gripper to move a part between two stations.

**Status:** foundation and roadmap only. This repository does not yet deploy a solution or run the pick-and-place cycle.

## Why this project exists

The goal is to learn the Intrinsic Core workflow in a workcell small enough to understand end to end: define assets and frames, deploy in simulation, execute a behavior tree, and verify the outcome. Each milestone should produce something observable and document what was learned. The application may later serve as a starting point for work, but this first version targets learning in simulation.

## Planned first run

1. Start a local Intrinsic Core runtime and deploy the KUKA workcell in simulation.
2. Inspect the robot, tool, part, and station frames.
3. Run a pick-and-place cycle: approach, enable suction, confirm grasp state, transfer, release, and return home.
4. Check the final world state and produce a clear pass or failure result.

See the [roadmap](docs/roadmap.md) for milestones and acceptance criteria. No physical robot motion is part of the initial scope.

## Documentation

- [Engineering principles](docs/engineering-principles.md) govern design and review.
- [Decisions](docs/decisions/README.md) explain durable choices and their tradeoffs.
- [Change records](docs/changes/README.md) connect each commit or PR to decisions and verification.
- [Agent guidance](AGENTS.md) describes the repository workflow for contributors and coding agents.

## Upstream references

- [Intrinsic Core getting started](https://github.com/intrinsic-ai/intrinsic-core/blob/main/developer_resources/learn/tutorials/getting_started.md)
- [KUKA asset swap tutorial](https://github.com/intrinsic-ai/intrinsic-core/blob/main/developer_resources/learn/tutorials/swap_assets.md)
- [Open Machine Tending Solution](https://github.com/intrinsic-ai/intrinsic-omts)
- [OnRobot VGC10 product and technical data](https://onrobot.com/en/products/vgc10)

This is an independent learning project. “Intrinsic” and “Intrinsic Core” are trademarks of Intrinsic Innovation LLC; OnRobot and KUKA retain their respective marks. Compatibility with a physical KUKA KR 10 R1100-2 and VGC10 assembly has not been verified.
