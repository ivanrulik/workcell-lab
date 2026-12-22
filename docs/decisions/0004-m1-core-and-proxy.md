# 0004 — Intrinsic Core release and M1 tool geometry

Status: Accepted

Date: 2026-12-21

Change: [0003 M1 local simulation setup](../changes/0003-m1-local-simulation.md)

Use Intrinsic Core [20261022.0](https://github.com/intrinsic-ai/intrinsic-core/releases/tag/20261022.0) at `50927e35c5c85992b2a4d0b91dabb9cf4172b2d5`. Use the Core release's own example as the upstream smoke scene and start the workcell from a minimal Bazel package in the same source tree. The [OMTS 20261102.0 release](https://github.com/intrinsic-ai/intrinsic-omts/tree/20261102.0) pins the same Core revision and supplies the KUKA ICON configuration. This keeps OMTS perception workloads out of the M1 cell.

Use the upstream KR 10 R1100-2 asset in place. Represent the VGC10 with an original primitive derived from the OnRobot datasheet's envelope and mass. The vendor links a STEP model, but redistribution terms for that file were not established. The deployed ObjectWorld and Gazebo checks verified the simulated mount. Its geometry remains provisional for physical fit. See [M1 setup and evidence](../m1-local-simulation.md).
