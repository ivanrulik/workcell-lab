# 0009 Use native Intrinsic RGB-D for source selection

Status: proposed

Use Core's `capture_images` and `estimate_pose_multi_view` skills with the native
NVIDIA pose estimator. Follow the [OMTS 20261102.0 vision sequence](https://github.com/intrinsic-ai/intrinsic-omts/blob/20261102.0/src/hardware/vision.py)
and validate against the Core skill protocol definitions. Use the returned
`root_t_target` directly, with a surveyed ObjectWorld-to-Gazebo camera pose
check. The part center and upright orientation must fit the existing
single-station motion family. Simulator ground truth can veto motion.

M5 keeps the existing part fixture, motion limits, attachment verification, and
managed simulation guard. This constrains the first live acceptance to part
positions on the source arc. See the [M5 runbook](../m5-native-perception.md) for
the remaining deployment and validation work.

Use a fixed overhead Gazebo RGB-D sensor with one rendering geometry for both
streams, registered through the pinned MultiCameraPlugin and CameraService
simulation proxy. Stage the camera solution as a sibling package so the
baseline solution and deployment stay available unchanged.
