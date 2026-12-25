# 0012 — Fill a simulated tray with unique workpieces

Decision [0008](../decisions/0008-m4-palletizing.md).

Generate a small Cartesian grid and use the M3 cycle with computed destination joints and a distinct workpiece and attachment namespace for each slot. Preserve verified occupancy across runner processes and refuse pending or inconsistent state.

The [M4 runbook](../m4-palletizing.md) records commands, the managed and offline verification, and remaining limits.
