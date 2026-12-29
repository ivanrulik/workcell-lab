# Change records

Create one record for **each commit**, or one for a PR that will be squash-merged into one commit. This gives the repo an auditable path from a change to the decision behind it and the evidence that it worked. Use a numbered, descriptive filename. The Git commit or PR links to the record through its title/body; the record can link back to a PR when one exists.

Include:

- **Change unit:** commit subject or PR number/title.
- **Intent and result:** what the change was meant to accomplish and what it actually adds.
- **Decisions:** links to new or updated decision records, or `none`.
- **Verification:** exact checks run and outcomes; say `not run` when applicable.
- **Limits and next step:** important remaining uncertainty and the next useful action.

Keep these records short. They are navigation and evidence, not a copy of the diff. Update the [index](#index) when adding one.

## Index

| Record | Change unit | Decisions |
| --- | --- | --- |
| [0001](0001-foundation.md) | Initial foundation commit | [0001](../decisions/0001-project-scope.md), [0002](../decisions/0002-robot-and-tool.md), [0003](../decisions/0003-simulation-fidelity.md) |
| [0002](0002-github-publication.md) | Clarify Intrinsic Core scope and GitHub workflow | none |
| [0003](0003-m1-local-simulation.md) | Start the local Intrinsic Core simulation | [0004](../decisions/0004-m1-core-and-proxy.md) |
| [0004](0004-m1-verification-runbook.md) | Reproduce managed Gazebo viewing and frame checks | none |
| [0005](0005-m2-pick-and-place.md) | Simulate one vacuum pick-and-place cycle | [0005](../decisions/0005-m2-vacuum-adapter.md) |
| [0006](0006-m2-verification.md) | Bind and verify the M2 simulation cycle | [0005](../decisions/0005-m2-vacuum-adapter.md) |
| [0007](0007-m3-repeatable-cycles.md) | Repeat cycles with the retained Gazebo joint | [0006](../decisions/0006-m3-reattach.md) |
| [0008](0008-m3-bind-reset-and-confirmation.md) | Bind simulation resets and joint acknowledgements | [0006](../decisions/0006-m3-reattach.md) |
| [0009](0009-m3-detached-start.md) | Arm confirmation before the first Gazebo attach | [0006](../decisions/0006-m3-reattach.md) |
| [0010](0010-m3-stations-and-recovery.md) | Validate station layouts and reconcile interruptions | [0007](../decisions/0007-m3-stations-and-recovery.md) |
| [0011](0011-m3-stationary-home.md) | Prove stationary home before a detached reset | [0007](../decisions/0007-m3-stations-and-recovery.md) |
| [0012](0012-m4-palletizing.md) | Fill a simulated tray with unique workpieces | [0008](../decisions/0008-m4-palletizing.md) |
| [0013](0013-m4-occupancy-verification.md) | Verify occupied-slot wiring and committed poses | [0008](../decisions/0008-m4-palletizing.md) |
| [0014](0014-m5-native-perception.md) | Stage native RGB-D source selection for M5 | [0009](../decisions/0009-m5-native-perception.md) |
| [0015](0015-m5-acceptance-review.md) | Bind M5 acceptance to the warmed estimator and calibrated streams | none |

## Template

```markdown
# NNNN — Short change title

Change unit: commit subject or PR number/title
Date: YYYY-MM-DD
Decisions: links or none

## Intent and result
What was needed, and what now exists?

## Verification
Which commands or reviews ran, and what were the outcomes?

## Limits and next step
What remains unverified, and what comes next?
```
