#!/usr/bin/env bash
set -euo pipefail
core=$(realpath "${1:?Pass the Intrinsic Core source directory}")
source=$(dirname "$(realpath "$0")")
cd "$core"
if ! grep -Fq 'bazel_dep(name = "gz-sim", version = "10.5.0")' MODULE.bazel; then
    echo 'Expected the pinned Gazebo Sim 10.5.0 dependency' >&2
    exit 1
fi
install -D "$source/BUILD" workcell_lab_m3_patch/BUILD
install -D "$source/initial_attach.patch" workcell_lab_m3_patch/initial_attach.patch
if ! grep -Fq '//workcell_lab_m3_patch:initial_attach.patch' MODULE.bazel; then
    cat >> MODULE.bazel <<'BAZEL'

single_version_override(
    module_name = "gz-sim",
    version = "10.5.0",
    patches = ["//workcell_lab_m3_patch:initial_attach.patch"],
    patch_strip = 1,
)
BAZEL
fi
