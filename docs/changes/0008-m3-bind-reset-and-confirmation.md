# 0008 — Bind simulation resets and joint acknowledgements

Decision: [0006](../decisions/0006-m3-reattach.md)

Use ID-only workpiece pose writes and reject replacement before the reset. Bind joint endpoints to the verified Gazebo pod and reject early output or an exited listener before sending the command.

Sixteen offline tests passed, including replacement-box, stale-listener and mismatched-provider regressions. These fault cases were injected offline. Gazebo state events carry no request ID and require exclusive joint control. A transition with uncertain state still requires a managed scene restart.

Three managed cycles passed on the retained joint, with one unchanged server identity. The guest then went offline. Two fresh-scene attempts after reboot failed closed when the first attach event timed out. After a further redeploy, the 100 mm geometric miss, nominal recovery and three additional consecutive nominal cycles passed on one unchanged server and box.
