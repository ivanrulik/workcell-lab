# Roadmap

The roadmap uses M for milestone. Each milestone ends with a visible result and a short change record.

## M0 — Repository foundation

- State the use case, scope, engineering principles, and documentation workflow.
- Record initial robot, tool, and simulation decisions.
- **Done when:** the repository has a readable entry point and the first commit can be traced to its decision and change records.

## M1 — Reproducible simulation setup

- Pin an Intrinsic Core release and verify the build and runtime requirements on a supported Ubuntu x86-64 host.
- Deploy the KUKA KR 10 R1100-2 in a small workcell with a source-backed VGC10 model and documented mounting transform.
- Keep vendor CAD provenance and redistribution rights explicit; use a lawful source or a dimension-based model if needed.
- **Done when:** another developer can follow the instructions to deploy the cell, inspect its frames, and see the correct robot/tool geometry in simulation.

## M2 — First application: vacuum pick-and-place

- Define source, destination, approach, and home frames plus one simple flat-topped workpiece.
- Implement a behavior tree for approach, grasp command, grasp confirmation, lift, transfer, release, and return.
- Use Intrinsic Core's suction gripper interface or a documented simulation adapter. Make the limits of the suction model visible.
- **Done when:** one command runs a full simulated cycle and a check reports whether the workpiece reached the destination and the gripper released it.

## M3 — Repeatable task and recovery

- Support configurable source/destination positions and multiple cycles.
- Report failed grasp, unreachable pose, and interrupted execution with useful diagnostics.
- **Done when:** normal and intentionally failed scenarios produce distinct, understandable results. See the [M3 station and recovery runbook](m3-repeatable-cycles.md#configurable-stations-and-recovery).

## M4 — Palletizing

- Add a configurable grid of destination poses and track occupied slots.
- **Done when:** the same pick-and-place logic fills a small simulated tray without hard-coded per-slot motions.

## M5 — Camera-guided picking and inspection

- Replace the known pick pose with perception-based localization; add an inspection result.
- Document GPU and model requirements before making this a standard path.
- **Done when:** a simulated part can be localized and handled from more than one starting pose, with measured success and failure cases.

See the [M5 runbook](m5-native-perception.md) for setup and verification status.

## M6 — Additional robot and physical deployment study

- Evaluate Fairino support as a separate integration, starting from its published ROS 2 tooling and Intrinsic Core's hardware abstraction requirements.
- Design any physical KUKA or Fairino deployment as a new, reviewed milestone with verified tool mounting, I/O, limits, and recovery behavior.
- **Done when:** the integration requirements and evidence are documented; physical operation is not implied by simulation success.

## Current constraints

- Intrinsic Core's getting-started path specifies Ubuntu 26.04 and substantial local resources. The Core runtime and ObjectWorld geometry checks ran in an isolated Ubuntu guest on Omarchy. See [M1 local simulation](m1-local-simulation.md) for the state of the Gazebo deployment.
- The upstream KUKA swap tutorial demonstrates simulation. The OMTS KUKA config is a stub, so M1 stages a separate cell package using the upstream arm asset and KUKA ICON configuration.
- VGC10 is a real product with vendor technical data and a STEP model, but an Intrinsic-specific VGC10 integration and exact KR 10 mounting assembly are **not yet verified**.
