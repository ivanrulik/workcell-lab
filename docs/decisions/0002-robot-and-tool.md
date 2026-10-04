# 0002 — Robot and vacuum tool

Status: Accepted
Date: 2026-10-03
Change: [0001 foundation](../changes/0001-foundation.md)

## Context

The owner prefers KUKA or Fairino over a UR arm and wants an actual commercial vacuum end-of-arm tool. Intrinsic Core contains a KUKA KR 10 R1100-2 asset and a simulation swap tutorial. Fairino publishes ROS 2 tooling, but an Intrinsic Core Fairino hardware module was not found in the inspected upstream tree.

## Decision

Target the simulated **KUKA KR 10 R1100-2** and model the commercial **OnRobot VGC10** electric vacuum gripper. Use vendor specifications and CAD provenance for tool geometry. Choose a simple flat-topped part for the first pick-and-place cycle. Evaluate Fairino in a later milestone.

## Consequences

This choice exercises a documented KUKA path and a distinct suction-gripper workflow. A KUKA model in Core and a KUKA guide from OnRobot do **not** establish that the exact KR 10/VGC10 flange, electrical integration, or physical behavior is validated. Record those as separate checks before any physical deployment. Vendor CAD may need access or redistribution review before it can be committed.

## Sources

- [Intrinsic Core KUKA swap tutorial](https://github.com/intrinsic-ai/intrinsic-core/blob/main/developer_resources/learn/tutorials/swap_assets.md)
- [OMTS cell configuration status](https://github.com/intrinsic-ai/intrinsic-omts/blob/main/configs/README.md)
- [OnRobot VGC10](https://onrobot.com/en/products/vgc10)
- [OnRobot KUKA user manual](https://onrobot.com/sites/default/files/documents/User_Manual_for_KUKA_v1.1.2_EN_0.pdf)
- [Fairino ROS 2 project](https://github.com/FAIR-INNOVATION/frcobot_ros2)
