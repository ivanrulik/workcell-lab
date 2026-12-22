#!/usr/bin/env bash
set -euo pipefail

core_dir=${1:?Usage: stage.sh PATH_TO_VERIFIED_CORE_RELEASE_TREE}
source_dir=$(cd "$(dirname "$0")" && pwd)
staging=$(mktemp -d "$core_dir/.workcell_lab.XXXXXXXX")
trap 'rm -rf -- "$staging"' EXIT

cp "$source_dir"/{BUILD,manifest.textproto,mount.updates.pbtxt,vgc10_proxy.sdf} "$staging"

curl -fsSL \
  https://raw.githubusercontent.com/intrinsic-ai/intrinsic-omts/343496162d5994aab22026ec9172d288aeaadd05/configs/kr_10/icon_config.textproto \
  -o "$staging/icon_config.textproto"

# Use the upstream simulated DIO layout and restrict real driver endpoints to loopback.
sed -E 's/((local_rsi_host|eki_address): )"[^"]+"/\1"127.0.0.1"/' \
  "$core_dir/intrinsic_control/intrinsic/icon/hardware_modules/kuka_rsi/kuka_rsi_default_config.textproto" \
  > "$staging/kuka_rsi_config.textproto"

# A failed download leaves no partial package, and reruns preserve existing files.
mv -T --update=none-fail -- "$staging" "$core_dir/workcell_lab"
