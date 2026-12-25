# 0011 — Prove stationary home before a detached reset

Decision: [0007](../decisions/0007-m3-stations-and-recovery.md). PR: [#4](https://github.com/ivanrulik/workcell-lab/pull/4).

Require three fresh ICON status samples with complete, finite sensed positions and velocities before registering motion or resetting the box. Compare consecutive timestamped positions as well because the simulated HAL can report zero sensed velocity during motion. Refuse a reset while a joint is moving even if all positions are within the home tolerance. Clarify which station configurations ran in managed simulation and what the input bounds and waypoint checks establish.

The [M3 runbook](../m3-repeatable-cycles.md#stationary-home-review-verification) records the offline and managed verification, and the remaining limits.
