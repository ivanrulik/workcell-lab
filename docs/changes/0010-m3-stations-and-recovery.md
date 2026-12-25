# 0010 — Validate station layouts and reconcile interruptions

Decision: [0007](../decisions/0007-m3-stations-and-recovery.md).

Configure the source and destination along a bounded downward-facing pose family. Verify joint limits, support layout, measured tool frames and settled placement. Persist transition checkpoints, reconcile against the same simulator and box, and require a restart whenever attachment or home cannot be verified.

Verification and measured outcomes are recorded in the [M3 runbook](../m3-repeatable-cycles.md#station-and-recovery-verification). Station settings are limited to the specified arc and fixed height. The local tests do not qualify arbitrary poses, physical equipment or vacuum physics.
