# 0007 — Repeat cycles with the retained Gazebo joint

Decision: [0006](../decisions/0006-m3-reattach.md)

Add repeated cycles to the verified simulator runner. Reattach the retained stock DetachableJoint to the same dynamic workpiece and reset its pose only when detached.

Eleven offline tests and three consecutive same-server managed Gazebo cycles passed. A deliberate geometric miss skipped transfer and the next nominal cycle passed with the same server and box. See the [M3 guide](../m3-repeatable-cycles.md) for measured placement, carry drift, and remaining scope.
