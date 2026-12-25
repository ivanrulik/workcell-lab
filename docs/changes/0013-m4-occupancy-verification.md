# 0013 — Verify occupied-slot wiring and committed poses

Decision [0008](../decisions/0008-m4-palletizing.md). PR [#5](https://github.com/ivanrulik/workcell-lab/pull/5).

Verify attach and detach wiring for occupied slots before another transfer. Store the settled pose with each committed entity and refuse drift beyond the existing settling tolerances, including on reopen. Legacy checkpoints require redeployment. Reject oversized grid numbers before runtime access.

The [M4 runbook](../m4-palletizing.md#occupancy-review-verification) records verification and remaining limits.
