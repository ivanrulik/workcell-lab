# 0006 — Reattach the retained Gazebo joint

Status: Accepted

Change: [M3 repeated cycles](../m3-repeatable-cycles.md)

Use the pinned Gazebo 10.5.0 DetachableJoint attach topic after the initial lazy install. Keep the same dynamic box and retain its entity identity, so the plugin can reattach its cached child link. Reset the detached box at the source between cycles. Keep all attachment and placement checks from M2, with a guest-local per-server record that permits reuse only after a fully verified return and release.

This extends the one-cycle operating limit in [Decision 0005](0005-m2-vacuum-adapter.md). Uncertain state still requires a restart. No pressure model or collision planner is introduced.

Use ID-only pose writes, verify the box before and after reset, and bind joint endpoints to the verified Gazebo pod. Establish a live one-event listener before commanding a transition. The stock event lacks request correlation, so the runner requires exclusive joint control.

- [Gazebo Sim 10 DetachableJoint](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1DetachableJoint.html)
