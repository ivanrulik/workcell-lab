# 0014 — Stage native RGB-D source selection for M5

Change unit: [PR #6](https://github.com/ivanrulik/workcell-lab/pull/6)
Date: 2026-12-29
Decisions: [0009](../decisions/0009-m5-native-perception.md)

## Intent and result

Stage a calibrated Gazebo RGB-D camera and an Intrinsic Executive capture and
pose-estimation sequence. Use an eligible pose estimate to select the source
joint target for the existing single-part simulated cycle. Apply camera-frame,
motion-envelope, simulator-state and first-dispatch timing checks.

## Verification

- `python -m unittest discover -s simulation/m2` passed 40 tests.
- `python -m unittest discover -s simulation/m5` passed 3 tests.
- `bash -n` passed on both M5 shell scripts.
- Prior managed Gazebo testing verified calibrated RGB-D projection against
  surveyed targets. Live trials with injected pose estimates passed pick and
  release from two source poses and refused the offset fixture at stationary home.

## Limits and next step

The native NVIDIA service exhausted VRAM during resident warmup on the tested
8 GiB GPU. Native object registration, pose inference and camera-to-pick
acceptance are pending. Run the [M5 acceptance procedure](../m5-native-perception.md#acceptance)
on a GPU that can complete resident warmup.
