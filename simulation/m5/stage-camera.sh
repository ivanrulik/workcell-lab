#!/usr/bin/env bash
set -euo pipefail

core_dir=$(cd "${1:?Usage: stage-camera.sh PATH_TO_STAGED_CORE_TREE}" && pwd)
source_dir=$(cd "$(dirname "$0")" && pwd)
baseline="$core_dir/workcell_lab"
staging=$(mktemp -d "$core_dir/.workcell_lab_m5.XXXXXXXX")
trap 'rm -rf -- "$staging"' EXIT

cp "$baseline"/{mount.updates.pbtxt,manifest.textproto,vgc10_proxy.sdf,icon_config.textproto,kuka_rsi_config.textproto} "$staging"
mkdir "$staging/camera"
cp "$source_dir"/../m2/{run.py,native_pick.py,workpiece.sdf} "$staging"
cp "$source_dir/workpiece.textproto" "$staging"
cp "$source_dir"/camera/{rgbd.sdf,scene.textproto,device.textproto,data.textproto,mount.textproto} "$staging/camera"
{
    head -n 3 "$source_dir/camera/BUILD.fragment"
    cat "$baseline/BUILD"
    tail -n +4 "$source_dir/camera/BUILD.fragment"
} > "$staging/BUILD"

mv -T --update=none-fail -- "$staging" "$core_dir/workcell_lab_m5"
