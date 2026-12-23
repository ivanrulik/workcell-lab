# 0009 — Arm confirmation before the first Gazebo attach

Decision: [0006](../decisions/0006-m3-reattach.md). PR: [#3](https://github.com/ivanrulik/workcell-lab/pull/3).

Backport detached startup to the pinned Gazebo Sim 10.5.0 system in Core 20261022.0. On the first valid grasp, install the detached system, verify both topic endpoints, then send one attach command with the existing armed confirmation listener. The separate plugin alias prevents the stock system from attaching on load if the patch is absent. An uncertain transition still requires a managed restart.

The first-grasp ordering regression failed against the f880782 runner, which installed the system without sending an explicit command after discovery. All 18 offline tests passed with the fix. The cached Bazel build of the local M1 launcher completed with the patched simulator package.

Three independent managed Gazebo deployments each passed first attach, three consecutive cycles, an intentional 100 mm miss with transfer skipped, and a nominal recovery. The [M3 guide](../m3-repeatable-cycles.md#detached-start-validation) records server identities, image digest and measured placement and drift. The final managed scene remained running. Fresh guest provisioning and long-duration reliability were outside this rerun.
