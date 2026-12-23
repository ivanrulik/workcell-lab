# 0006 — Bind and verify the M2 simulation cycle

Decision: [0005](../decisions/0005-m2-vacuum-adapter.md)

Bind ICON commands to the verified local simulator deployment. Require complete finite joint telemetry, wait for joint state subscriber discovery and confirmation, preserve a scene-specific attempt marker, and check position, orientation, separation and stability through the final settled sample.

Nine offline regressions passed. In the preserved Ubuntu guest, the documented stop/redeploy procedure changed the simulator pod UID and container ID. The restarted scene passed the deliberate 100 mm miss, nominal attach/lift/transfer/detach/home, and refusal of a second nominal run. The [M2 runbook](../m2-pick-and-place.md) records the final measured pose and carry drift.

The confirmation-loss cases were simulated offline. A fresh guest install, repeated cycles without a scene restart, and physical equipment remain outside verification.
