# 0007 — Bound station configuration and reconcile before motion

Status: Accepted

## Context

M3 needs relocatable stations and distinct recovery outcomes on the pinned simulated robot.

## Decision

Expose the A1 angle for each station within the verified downward-facing contact and approach pose family. Check support center separation as an input bound, ICON joint limits and measured TCP poses in the Gazebo world. Keep supports fixed for each managed scene and permit repeat cycles within that scene.

Record pending attachment before installing or commanding the joint and confirmed detach before retreat. Reconcile against simulator identity, box identity, provider and three fresh samples of measured stationary home state before resuming. Require a managed restart if the runner lacks proof of detachment or the arm is off home. The stock transition topics are an event stream and cannot answer a fresh current-state query.

## Consequences

The station files cover a small reproducible planar arc. Arbitrary poses require an inverse kinematics and collision-planning design. Confirmed detached state can survive an interrupted process, provided the verified arm is home. The runner never retries an ambiguous attachment.

## Sources

- [M3 runbook](../m3-repeatable-cycles.md#configurable-stations-and-recovery)
- [Decision 0006](0006-m3-reattach.md)
