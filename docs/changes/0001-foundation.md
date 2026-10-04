# 0001 — Repository foundation

Change unit: initial foundation commit
Date: 2026-10-03
Decisions: [0001 project scope](../decisions/0001-project-scope.md), [0002 robot and tool](../decisions/0002-robot-and-tool.md), [0003 simulation fidelity](../decisions/0003-simulation-fidelity.md)

## Intent and result

Establish `workcell-lab` as a documented learning project before implementing a solution. This commit adds a repository entry point, roadmap, concise project-specific engineering principles, agent guidance, decision records, and the change-record workflow.

## Verification

- Checked that the documentation files and internal links exist.
- Reviewed the first commit's file list and Git status.
- Intrinsic Core build and simulation: **not run**; the initial development host is Omarchy, while the upstream getting-started path specifies Ubuntu.

## Limits and next step

No application or runtime configuration exists yet. Next, prepare a supported Ubuntu x86-64 environment, pin a Core release, and validate a KUKA workcell deployment. Confirm VGC10 geometry provenance and mounting assumptions before adding its model.
