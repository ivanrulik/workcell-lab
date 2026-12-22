# 0003 — Start the local Intrinsic Core simulation

Change unit: M1 simulation setup commit

Date: 2026-12-22

Decision: [0004](../decisions/0004-m1-core-and-proxy.md)

## Intent and result

Pin the Core release, reproduce its local runtime in a dedicated Ubuntu guest, and stage a minimal KUKA scene with a datasheet-based VGC10 envelope and flange mount.

## Verification

The upstream smoke scene and managed M1 workcell reached Ready in the isolated Ubuntu guest. ObjectWorld and live Gazebo agreed on the mount, and two simulated ICON base-joint trials moved and returned within the measured tolerances.

Before publication, both Bazel targets rebuilt from the guest cache without redeploying the scene. Bash syntax, ShellCheck, clean staging, refusal to overwrite the staged package, and the proxy geometry and inertia checks passed. See [M1 setup and evidence](../m1-local-simulation.md) for commands and measurements.

## Limits

The proxy approximates the tool envelope and includes a provisional mounting offset. Vacuum physics, tool I/O, collision-aware pick-and-place, and physical mounting are outside this change. The runtime setup was tested in one isolated guest.
