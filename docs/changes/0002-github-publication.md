# 0002 — GitHub publication and Intrinsic Core scope

Change unit: docs: clarify Intrinsic Core scope and GitHub workflow

Date: 2026-12-21

Decisions: none

## Intent and result

Identify GitHub pull requests as the review workflow and document the upstream deployment, application, and vacuum interfaces relevant to the planned simulation. Explain the M labels in the roadmap.

## Verification

- Checked local Markdown links and the staged diff with `git diff --cached --check`.
- Checked the cited Core setup, KUKA swap, Solution Building Library, suction-gripper signals, and OMTS configuration documentation against upstream.
- Reviewed the tracked files and main history for credentials and private assets before publication.

## Limits and next step

No Core build or simulation ran. M1 will pin a Core release and verify the simulated cell.
