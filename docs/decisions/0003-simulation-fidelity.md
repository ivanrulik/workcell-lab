# 0003 — Vacuum simulation fidelity

Status: Accepted
Date: 2026-10-03
Change: [0001 foundation](../changes/0001-foundation.md)

## Context

The learning task needs an observable vacuum grasp and release. Intrinsic Core has suction-gripper command and indication signals, but a successful object attachment in simulation does not establish a physical seal or real tool driver behavior.

## Decision

The first application will represent vacuum on/off and grasp indication, with simulated object attachment and detachment. Verification will check the command sequence, reported grasp state, and final object pose. Documentation and result output must identify these as simulation checks.

## Consequences

The application can teach end-to-end control flow without inventing a claim of pressure, airflow, cup deformation, surface porosity, or physical grasp reliability. More detailed vacuum physics or hardware integration requires a separate decision and test plan.

## Sources

- [Intrinsic Core suction-gripper signals](https://github.com/intrinsic-ai/intrinsic-core/blob/main/intrinsic_hardware/intrinsic/hardware/gripper/service_asset/gripper_service_signals.proto)
- [OnRobot VGC10 technical data](https://onrobot.com/en/products/vgc10)
