# 0001 — Project scope

Status: Accepted
Date: 2026-10-03
Change: [0001 foundation](../changes/0001-foundation.md)

## Context

The owner wants to learn Intrinsic Core through a useful example that could inform later work. Intrinsic Core already supplies SDK examples, and OMTS is a larger machine tending reference application. A smaller complete application gives a clearer first learning path.

## Decision

Create `workcell-lab` as a simulation-first learning repository. The first application will perform vacuum pick-and-place between two known stations and verify the result. Palletizing, camera-guided picking, fault recovery, Fairino evaluation, and physical deployment belong on the roadmap rather than the first milestone.

## Consequences

The first version can focus on solution configuration, frames, motion, tool state, behavior trees, and verification. It does not claim hardware readiness. Each milestone needs a visible outcome and documented limits.

## Sources

- [Intrinsic Core](https://github.com/intrinsic-ai/intrinsic-core)
- [Intrinsic SDK examples](https://github.com/intrinsic-ai/sdk-examples)
- [Open Machine Tending Solution](https://github.com/intrinsic-ai/intrinsic-omts)
