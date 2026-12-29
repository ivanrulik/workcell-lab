# 0015 — Bind M5 acceptance to the warmed estimator and calibrated streams

Change unit: [PR #6 review follow-up](https://github.com/ivanrulik/workcell-lab/pull/6)
Date: 2026-12-29
Decisions: none

## Intent and result

Check the isolated managed cluster before registration using the motion
runner's kubeconfig. Bind the warmup log and registration and trial checks to
one estimator pod and container instance. Validate both streams in the stored
capture used by the estimator against the surveyed camera. Create a fresh
directory for each acceptance run.

## Verification

- `python -m unittest discover -s simulation/m2` passed 42 tests.
- `python -m unittest discover -s simulation/m5` passed 3 tests.
- Both M5 shell scripts passed `bash -n` and ShellCheck.
- `git diff --check` passed.

## Limits and next step

The new guards were checked offline. Live KVStore access by the runner and full
native camera-to-pick acceptance still require a warmed estimator in a managed
simulation. The prior live calibration and injected-pose trials are documented
in the [M5 staging record](0014-m5-native-perception.md).
