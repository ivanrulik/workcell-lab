#!/usr/bin/env bash
set -Eeuo pipefail

core=$(realpath "${1:?Usage: run.sh CORE REPO EVIDENCE}")
repo=$(realpath "${2:?Repository path required}")
evidence=$(realpath -m "${3:?Fresh evidence directory path required}")
cd "$core"
package=bazel-bin/workcell_lab_m5
launcher="$package/native_pick"
register=bazel-bin/intrinsic_perception/intrinsic/perception/service/ioc_train_service/tools/register_using_ioc_train_service
estimator=io.github.ivanrulik.workcell_lab.m5_workpiece_estimator
calibration="$repo/simulation/m5/acceptance/camera.json"
stations="$repo/simulation/m2/stations/default.json"
protoc=bazel-out/linux_x86_64-opt-exec/bin/external/protobuf+/protoc
for executable in "$launcher" "$register" "$HOME/bin/grpcurl" "$protoc"; do
    [[ -x "$executable" ]] || { echo "Missing executable: $executable" >&2; exit 1; }
done
for command in gz kubectl nvidia-smi python3 timeout; do
    command -v "$command" >/dev/null || { echo "Missing command: $command" >&2; exit 1; }
done
for input in "$calibration" "$stations"; do
    [[ -r "$input" ]] || { echo "Missing readable input: $input" >&2; exit 1; }
done
"$launcher" --help >/dev/null
mkdir -- "$evidence"
nvidia-smi -L

# Use the runner's pinned kubeconfig and managed-simulation guard before any
# registration RPC. Read current logs from the same container we later trial.
m2_python() {
    PYTHONPATH="$repo/simulation/m2" python3 - "$@"
}

m2_python "$evidence" <<'PYTHON'
from pathlib import Path
import sys

import native_pick as native
import run as cell

evidence = Path(sys.argv[1])
cell.require_simulation()
identity = native.estimator_instance()
logs = cell.run(*cell.PODS, "logs", native.ESTIMATOR_POD, "--container", identity[2])
native.require_estimator(identity)
(evidence / "warmup.log").write_text(logs)
(evidence / "estimator-instance.txt").write_text(" ".join(identity) + "\n")
PYTHON
read -r pod_uid container_id container_name < "$evidence/estimator-instance.txt"
grep -F 'Staged resident warmup completed' "$evidence/warmup.log"
! grep -F 'Service warmup encountered an issue' "$evidence/warmup.log" || exit 1

check_estimator() {
    m2_python "$pod_uid" "$container_id" "$container_name" <<'PYTHON'
import sys
import native_pick as native
native.require_estimator(sys.argv[1:])
PYTHON
}

check_estimator

timeout 180 "$register" --address=localhost:17080 \
    --scene_object_id=io.github.ivanrulik.workcell_lab.m5_workpiece \
    --pose_estimator_id="$estimator" --refinement_iters=5 \
    --confidence_threshold=0.15 --visibility_threshold=0.15 \
    --text_prompt="orange cuboid" 2>&1 | tee "$evidence/registration.log"
# The pinned tool can return zero after an early RPC failure.
grep -Fx "Complete! Pose estimator $estimator saved." "$evidence/registration.log"
check_estimator

trial() {
    local name=$1
    shift
    check_estimator
    timeout 150 "$launcher" --core "$core" --camera workcell_rgbd \
        --perception nvidia_pose_estimator_service --estimator "$estimator" \
        --rgb-id 1 --depth-id 4 --camera-calibration "$calibration" \
        --estimator-instance "$pod_uid" "$container_id" "$container_name" \
        "$@" 2>&1 | tee "$evidence/$name.log"
    check_estimator
}
trial centered --stations "$stations"
trial alternate --stations "$stations" --fixture-yaw 0.08
trial negative --stations "$stations" --miss
grep -q 'PASS final part center' "$evidence/centered.log"
grep -q 'PASS final part center' "$evidence/alternate.log"
grep -q 'PASS native negative: localized outside source envelope' "$evidence/negative.log"
awk '/Native source A1:/ {if (n++ == 0) first=$4; else if (($4-first)^2 > .0025) distinct=1} END {exit !distinct}' "$evidence/centered.log" "$evidence/alternate.log"
