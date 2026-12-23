# 0005 — M2 Gazebo vacuum adapter

Status: Accepted

Change: [M2 pick-and-place](../m2-pick-and-place.md)

## Context

M1 supplies a geometry-only VGC10 proxy. The pinned Core suction wrapper skips the client connection in simulation. Core has a contact-driven fixed-joint gripper plugin with attach and detach status, but M1 has no such plugin configured on the proxy. It selects from contact candidates rather than taking an explicit workpiece target. The object-interaction moderator observes robot joints and can create joints to non-robot rest surfaces. It does not command a robot grasp.

## Decision

Use Core ICON for motion and the stock, statically registered Gazebo DetachableJoint for the one designated part. Core 20261022.0 builds its managed server against Gazebo Sim 10.5.0. The guest's 10.7.0 GUI is a separate client. The managed version attaches by default on plugin load, so delay loading the system into the KUKA model until the geometric gate passes. Wait for the simulator state events before lifting and retracting. This keeps the existing M1 deployment and avoids adding contact-based gripper configuration or a hardware service.

Bind motion to the verified ICON pod with a temporary local port-forward inside the isolated guest. Check the managed Gazebo providers against the simulator pod and keep a per-container attempt marker so a lost state event or missed topic discovery cannot silently enable another cycle in the same scene.

## Consequences

Gazebo simulates the rigid carry, gravity and support contact. The proximity gate and rigid joint approximate ideal attachment, with no vacuum pressure, seal dynamics or force-dependent failure. The box stays outside Core's ObjectWorld and collision planning. The plugin persists after release, so a fresh managed scene is required before another nominal cycle.

## Sources

- [Core's pinned Gazebo dependency](https://github.com/intrinsic-ai/intrinsic-core/blob/20261022.0/MODULE.bazel)
- [Core's fixed-joint gripper](https://github.com/intrinsic-ai/intrinsic-core/blob/20261022.0/intrinsic/simulation/gazebo/plugins/grippers/fixed_joint_gripper.cc)
- [Core's object-interaction moderator](https://github.com/intrinsic-ai/intrinsic-core/blob/20261022.0/intrinsic/simulation/gazebo/plugins/object_interaction_moderator.cc)
- [Gazebo Sim 10 DetachableJoint reference](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1DetachableJoint.html)
