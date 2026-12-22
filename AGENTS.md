# Repository guidance

Read [engineering principles](docs/engineering-principles.md) before making design or implementation changes. Keep changes small enough to verify and explain.

## Project intent

Build a simulation-first Intrinsic Core learning application with a KUKA KR 10 R1100-2 and a commercially available OnRobot VGC10 vacuum gripper. Follow the [roadmap](docs/roadmap.md). Do not describe an unimplemented or unverified integration as working.

## Working rules

1. Start with the user-visible behavior and an observable acceptance criterion.
2. Prefer existing Intrinsic Core APIs and assets. Pin upstream dependencies to a tested release and record updates as decisions.
3. Model the real tool's documented geometry and basic command/state behavior. Distinguish simulated attachment from validated vacuum physics or physical hardware control.
4. Keep third-party CAD and other vendor assets out of the repository until their source, license, and redistribution terms are checked. Record provenance and transformations.
5. Keep physical robot control outside the initial scope. A future hardware mode needs its own design and verification.
6. Match tests to risk. Record exactly what ran and what could not run.

## Decisions and change records

- Add or update an entry under [docs/decisions](docs/decisions/README.md) when a durable choice changes architecture, dependencies, robot/tool selection, simulation behavior, or project scope.
- For **each commit**, add one record under [docs/changes](docs/changes/README.md), or update the record for that commit before committing. State the change, decision IDs (or “none”), verification, and remaining limits. A PR may use one record for the PR when its commits will be squash-merged; link the PR and list the decisions it contains.
- Keep records truthful. Do not mark a simulation or integration test passed unless it ran.
- Complete the [pull request template](.github/PULL_REQUEST_TEMPLATE.md) when opening a GitHub pull request.

## Documentation map

- `docs/roadmap.md`: planned learning milestones and acceptance criteria.
- `docs/engineering-principles.md`: project working guidelines.
- `docs/decisions/`: numbered decision records; update status when decisions change.
- `docs/changes/`: one record per commit or squash-merged PR, connecting changes to decisions and verification.
