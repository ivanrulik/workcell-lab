# 0008 — Generate tray slots and retain verified occupancy

Status: Accepted

Change: [0012](../changes/0012-m4-palletizing.md)

## Context

M4 needs to fill a small tray in the managed KUKA simulation and keep each earlier placement as the source is replenished.

## Decision

Generate a rectangular grid in the Gazebo world. Compute downward-facing contact and approach joints from the pinned KR 10 R1100-2 geometry on the elbow branch used by M3. Run the shared guarded pick-and-place cycle per slot. Use a new dynamic workpiece and detachable-joint namespace for each slot, with a common source support and a static tray plate.

Bind a durable checkpoint to the Gazebo instance, ICON instance, layout, support IDs, placed workpiece IDs and settled poses. Recheck the occupied slots against those baseline poses and bind their state, attach and detach endpoints to the managed Gazebo instance. Require redeployment for legacy checkpoints without a baseline. Flush a pending slot before scene mutation. After acknowledged release, stationary home and settled pose verification, recheck every occupied slot before recording completion. A verified geometric miss keeps its unattached source part for an ID-checked retry. Any other interrupted pending cycle requires redeployment.

## Consequences

A fresh runner can reconcile occupancy on the same managed scene without moving placed objects. Simulator redeployment starts a new tray. M3 and M4 share an exclusive lock and require separate scenes. Joint goals and measured waypoints constrain this simulation exercise. Swept clearance, suction physics and hardware control are outside its scope.

The geometry comes from `intrinsic_control/intrinsic/models/robot_definitions/kuka/kr10_r1100_2/kr10_r1100_2_base.xacro` in [Intrinsic Core 20261022.0](https://github.com/intrinsic-ai/intrinsic-core/tree/20261022.0).
