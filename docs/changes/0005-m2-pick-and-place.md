# 0005 — Simulate one vacuum pick-and-place cycle

Decision: [0005](../decisions/0005-m2-vacuum-adapter.md)

Add the M2 sequence runner, dynamic box workpiece, supports and detachable fixed joint on the pinned managed M1 cell. See the [M2 guide](../m2-pick-and-place.md) for the command, named targets, tolerances and application limits.

Python AST and workpiece XML checks passed. In managed Gazebo, `run.py --miss` rejected the grasp and skipped transfer. The nominal `run.py` saw simulator attach and detach events, passed lift, final pose, orientation, release and home checks, and measured up to 27 μm relative translation drift during carry. The viewer-only clip and logs stayed on the test host. No fresh guest install, suction physics or hardware verification ran.
