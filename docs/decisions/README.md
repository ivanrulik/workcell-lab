# Decision records

Number records in order: `0001-short-title.md`, `0002-short-title.md`, and so on. Each record states its status, context, decision, consequences, and sources. Link relevant records from the change record for the commit or PR that made them.

Status values: **Accepted**, **Proposed**, **Superseded**. Keep a superseded record and link its replacement so the history remains understandable.

## Index

| ID | Decision | Status |
| --- | --- | --- |
| [0001](0001-project-scope.md) | Simulation-first learning project and initial task | Accepted |
| [0002](0002-robot-and-tool.md) | KUKA KR 10 R1100-2 and OnRobot VGC10 | Accepted |
| [0003](0003-simulation-fidelity.md) | Explicit vacuum simulation limits | Accepted |
| [0004](0004-m1-core-and-proxy.md) | Intrinsic Core release and M1 tool geometry | Accepted |
| [0005](0005-m2-vacuum-adapter.md) | M2 Gazebo vacuum adapter | Accepted |
| [0006](0006-m3-reattach.md) | Reattach the retained Gazebo joint | Accepted |
| [0007](0007-m3-stations-and-recovery.md) | Configurable stations and interruption recovery | Accepted |
| [0008](0008-m4-palletizing.md) | Generate tray slots and retain verified occupancy | Accepted |
| [0009](0009-m5-native-perception.md) | Use native Intrinsic RGB-D for source selection | Proposed |

## Template

```markdown
# NNNN — Short decision title

Status: Proposed | Accepted | Superseded
Date: YYYY-MM-DD
Change: docs/changes/NNNN-short-title.md

## Context
What problem or constraint requires a decision?

## Decision
What was chosen?

## Consequences
What does this enable, cost, or leave uncertain?

## Sources
- Link to evidence, if applicable.
```
