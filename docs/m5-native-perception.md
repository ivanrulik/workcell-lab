# M5 Native RGB-D source selection

The runner captures paired RGB and depth and passes that capture to the native
pose estimation skill in the same Intrinsic Executive operation. It verifies the
capture key, surveyed camera pose, sensor IDs, buffer and calibration dimensions,
and lens intrinsics for both streams. It also validates the estimate, simulator
identity and stationary home. The detected part center determines source A1. Gazebo truth can veto
motion. The first ICON start request must be dispatched within 10 seconds of
starting the Executive operation, including the Gazebo check and action
registration. The runner reads the same capture used by the estimator through Core's gRPC
KVStore. The motion deadline uses the runner clock.

## Build and deploy in an isolated simulation guest

Use [Core 20261022.0 at commit `50927e35c5c85992b2a4d0b91dabb9cf4172b2d5`](m1-local-simulation.md),
with M1 staged and the [M3 detached-start patch](m3-repeatable-cycles.md).
Follow the M1 instructions for Gazebo CLI and `~/bin/grpcurl`.
Use the pinned Core runtime, Bazel and `inctl`. In a disposable GPU-capable
guest, provision the runtime with the pinned Core
`intrinsic_runtime/setup_nvidia.sh` and verify Kubernetes exposes
`nvidia.com/gpu`. The setup script installs NVIDIA runtime components and
restarts K3s.

Set `REPO` and `CORE` to absolute paths in the guest and add its pinned
Bazel and `inctl` to PATH. Stage and build the solution, native launcher
and IOC Train registration launcher from the same Core checkout.

```sh
"$REPO/simulation/m5/stage-camera.sh" "$CORE"
cd "$CORE"
bazel build //workcell_lab_m5:workcell_lab_m5_camera \
  //workcell_lab_m5:native_pick \
  //intrinsic_perception/intrinsic/perception/service/ioc_train_service/tools:register_using_ioc_train_service
```

The sibling solution packages the cuboid scene object, IOC Train Service,
`capture_images` and `estimate_pose_multi_view`. Its `workcell_rgbd` hardware
device uses the stock ROS CameraService simulation proxy. The
`MultiCameraPlugin` maps RGB ID **1** and depth ID **4** to one 640×480
rendered sensor at world XYZ (0.54, 0, 1.45) m, looking down.

### Native estimator and model assets

Follow the [pinned NVIDIA estimator build instructions](https://github.com/intrinsic-ai/intrinsic-core/blob/50927e35c5c85992b2a4d0b91dabb9cf4172b2d5/intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/README.md).
Accept the SAM 3 model license and authenticate to Hugging Face in the export
environment. The pinned preparation script verifies the checkpoint hash and
pins the SAM 3 and exporter revisions. From the Core root, export the models
and build the stock full service image and three model bundles.

```sh
pkg=intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator
bash "$pkg/scripts/prepare_sam3_models.sh"
bazel build --config=intrinsic \
  --"//$pkg:build_full_image=True" --"//$pkg:download_weights=True" \
  "//$pkg:foundationpose_model_data_asset" "//$pkg:foundationstereo_model_data_asset" \
  "//$pkg:sam3_model_data_asset" "//$pkg:nvidia_pose_estimator_service_asset"
```

With the prior simulation stopped, launch the built camera solution. Install
all three Data bundles and then the Service bundle on that running solution,
before adding the NVIDIA instance. Use a fresh cluster or confirm the installed
bundles came from the same pinned build.

```sh
bazel-bin/workcell_lab_m5/workcell_lab_m5_camera --address localhost:17080 --operation_mode=sim
for bundle in foundationpose_model_data_asset foundationstereo_model_data_asset \
              sam3_model_data_asset nvidia_pose_estimator_service_asset; do
  inctl asset install --address=localhost:17080 "bazel-bin/$pkg/$bundle.bundle.tar" || exit 1
done
```

To reproduce the batch-7 configuration, use `protoc` with its system protobuf
includes and the Google APIs directory from the same Bazel build. The upstream
default routes hardware depth ID 4 and RGB ID 1 and binds the three model assets.

```sh
googleapis="$(bazel info output_base)/external/googleapis+"
config=$(mktemp)
sed 's/batch_size: 42/batch_size: 7/' "$pkg/configs/default_config.textproto" |
  protoc -I . -I intrinsic_apis -I "$googleapis" -I /usr/include \
    --encode=google.protobuf.Any "$pkg/proto/nvidia_service_config.proto" \
    google/protobuf/any.proto > "$config"
inctl service add --address=localhost:17080 --name=nvidia_pose_estimator_service \
  ai.intrinsic.nvidia_pose_estimator_service --config="$config"
```

Run these blocks in Bash with `set -euo pipefail`. The stock pinned service
compiles missing TensorRT plans and logs `Staged resident warmup completed`
when all resident contexts are ready. Use a GPU with sufficient VRAM for that
stage. For compatible prebuilt plans, follow the pinned README's cache packaging
procedure with one plan per model and matching GPU, TensorRT version and model
weights. The historical 8 GiB batch-7 retry reused separately compiled FP16 SAM 3
decoder plans. It reached resident initialization and failed a 209,339,392-byte
TensorRT context allocation. Batch 21 also failed warmup. The process can listen
after a warmup error, so acceptance requires the resident success marker and
checks for the warmup error message.

### Acceptance

Start acceptance with a fresh deployment and a warmed estimator service. The checked-in camera
calibration records the independently surveyed Gazebo mount in world coordinates
and a unit quaternion in x, y, z, w order. Set `EVIDENCE` to a new directory
path under an existing writable parent for each run. The wrapper creates the
directory and refuses to reuse an existing one.

```sh
"$REPO/simulation/m5/acceptance/run.sh" "$CORE" "$REPO" "$EVIDENCE"
```

Before registration, the wrapper verifies the isolated K3s simulation using
the motion runner's kubeconfig. It records the ready estimator pod UID,
container ID and name alongside the current container's warmup log and
checks the same identity across registration and all trials. IOC Train then registers the staged cuboid using the
`orange cuboid` prompt. The wrapper requires explicit save confirmation before
running the two positives and the offset negative.

The positives use fixture A1 of 0 and 0.08 rad and require distinct native A1
goals and a verified released placement. The negative requires one valid upright
native estimate outside the source translation envelope and within 8 mm of the
unchanged offset fixture in Gazebo. It verifies stationary home and exits before
registering any motion or issuing an attach command. An empty result, excessive
tilt, bad localization or transport error fails acceptance. Redeploy the managed
scene after uncertain state.

### Live calibration evidence

The initial live capture reported 277 px focal lengths and principal point
(160, 120) on both streams because the scene omitted explicit lens intrinsics.
The corrected managed capture on December 29, 2026 returned 640×480 RGB and depth,
matching optical poses, focal lengths of 554.25625842 px and principal point
(320, 240). The reported world camera position was (0.54, 0, 1.45) m.
On both streams, the optical-axis target projected within 0.707 px of the rendered
centroid. The off-axis target projected within 0.663 px. These were camera checks
with surveyed simulated targets. Live estimator registration, native pose
accuracy, both picks and offset refusal remain unverified.

### Offline checks

```sh
python -m unittest discover -s simulation/m2
python -m unittest discover -s simulation/m5
```
