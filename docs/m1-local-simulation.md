# M1 local simulation

Acceptance requires a running Core service, an upstream smoke scene in Gazebo, and a KUKA KR 10 R1100-2 cell with the proxy attached to the flange. The deployed ObjectWorld must expose the arm, flange, proxy, and tool frame. Verify the relative transforms and inspect live Gazebo geometry or its pose and model information.

## Pinned inputs

| Input | Version or identity |
| --- | --- |
| [Intrinsic Core release](https://github.com/intrinsic-ai/intrinsic-core/releases/tag/20261022.0) | `20261022.0`, commit `50927e35c5c85992b2a4d0b91dabb9cf4172b2d5` |
| [OMTS source for the KUKA ICON config](https://github.com/intrinsic-ai/intrinsic-omts/tree/20261102.0/configs/kr_10) | `20261102.0`, commit `343496162d5994aab22026ec9172d288aeaadd05` |
| [Ubuntu guest image](https://cloud-images.ubuntu.com/releases/26.04/release/) | `ubuntu-26.04-server-cloudimg-amd64.img`, SHA-256 `3deac6366b7ab3a2f0c60e96292362ec707ea245c8a5d3cbdff02f5afaa6f1c0` |
| [Bazelisk](https://github.com/bazelbuild/bazelisk/releases/tag/v1.31.0) | `v1.31.0`, using Core's `.bazelversion` (`9.3.1`) |

Core asset SHA-256 values from the release metadata:

```text
4fd69800a9c3a14ad62310f6cc75442e4298dc7c2a1fd542774d882a6a2e9381  intrinsic-core.tar.gz
f5c560ff1189f96f05bb949133b134907ba977cb6f26b5fbdab582fa3b7ccd67  intrinsic-base-linux-amd64.tar
71267364b311ea5ef6ad96dcc520f5305debb0995f9c877abb77f801524d5b7c  inctl-linux-amd64
```

Verify the three downloads with `sha256sum -c` against the list above before installing.

## Isolated host setup

The test host ran Omarchy 4.6.1 on an Intel i7-13620H (10 cores, 16 threads) with 30 GiB reported RAM, about 20 GiB available before launch, 217 GiB available on Btrfs, and working KVM. Upstream specifies Ubuntu 26.04 x86-64 and 100 GB dedicated free space. It recommends at least 32 GiB RAM (64 GiB recommended) and permits trying smaller scenes at 16 GiB with limited build parallelism. Full OMTS simulation with perception needs a dedicated GPU. [Core setup requirements](https://github.com/intrinsic-ai/intrinsic-core/blob/20261022.0/developer_resources/learn/tutorials/getting_started.md)

The isolated guest has 8 vCPUs, 16 GiB RAM, a sparse 140 GiB QCOW2 disk, and a headless display. Run the following from a private VM directory outside the repository after downloading the guest image and matching `SHA256SUMS`. The checksum in the table identifies the exact tested image. Create a dedicated SSH key named `ssh_key` and a NoCloud seed ISO with volume label `cidata`. Its `user-data` is a `#cloud-config` document with the public key in the `ssh_authorized_keys` list. Its `meta-data` sets both `instance-id` and `local-hostname` to `workcell-lab-m1`.

```bash
xorriso -as mkisofs -output seed.iso -volid cidata -joliet -rock seed
qemu-img create -f qcow2 -F qcow2 -b ubuntu-26.04-server-cloudimg-amd64.img guest.qcow2 140G
cp /usr/share/edk2/x64/OVMF_VARS.4m.fd vars.fd
qemu-system-x86_64 -name workcell-lab-m1 -accel kvm -cpu host -machine q35 \
  -smp 8 -m 16384 \
  -drive if=pflash,format=raw,readonly=on,file=/usr/share/edk2/x64/OVMF_CODE.4m.fd \
  -drive if=pflash,format=raw,file=vars.fd \
  -drive if=virtio,format=qcow2,file=guest.qcow2 \
  -drive media=cdrom,readonly=on,file=seed.iso \
  -nic user,model=virtio-net-pci,hostfwd=tcp:127.0.0.1:22042-:22 \
  -display none -serial file:serial.log -pidfile qemu.pid -daemonize
ssh -i ssh_key -p 22042 ubuntu@127.0.0.1
```

The local instance is in `~/.local/share/workcell-lab-m1`. Run `~/.local/share/workcell-lab-m1/guest-ssh` to connect and `~/.local/share/workcell-lab-m1/guest-ssh 'sudo poweroff'` to stop it. Only SSH is forwarded and it binds to the host loopback. The Kubernetes setup and Ubuntu compatibility symlink live inside the guest.

## Install the runtime and build the scenes

Inside the guest, install `git git-lfs curl util-linux-extra` with apt. Put the verified Core tarballs, CLI and Bazelisk under `~/m1-downloads`; extract the source into `~/intrinsic-core` and install executables in `~/bin`.

```bash
mkdir -p ~/intrinsic-core ~/bin
tar xf ~/m1-downloads/intrinsic-core.tar.gz -C ~/intrinsic-core
install ~/m1-downloads/inctl-linux-amd64 ~/bin/inctl
install ~/m1-downloads/bazelisk-linux-amd64 ~/bin/bazel
export PATH="$HOME/bin:$PATH"
sudo ln -s /usr/lib/x86_64-linux-gnu/libxml2.so.16 /usr/lib/x86_64-linux-gnu/libxml2.so.2
```

This guest's cloud-image sudo permits commands without a password but `sudo -v` requires authentication. The documented Istio CDN URL returned HTTP 403 here. The following guest-local copy uses the command check `sudo -n true` and fetches Istio from its GitHub release with the upstream checksum guard intact. The release script pins k3s `v1.36.2+k3s1` and Istio `1.29.6`.

```bash
sed 's,^        sudo -v$,        sudo -n true,; s,https://storage.googleapis.com/istio-release/releases/,https://github.com/istio/istio/releases/download/,' \
  ~/intrinsic-core/intrinsic_runtime/setup_k3s.sh > ~/m1-downloads/setup_k3s-cloud.sh
bash ~/m1-downloads/setup_k3s-cloud.sh
```

Reconnect to pick up the `containerd` group and deploy Core. The release uses a local Zenoh volume at `/var/apps`; the guest image did not provide that path.

```bash
tar xf ~/m1-downloads/intrinsic-base-linux-amd64.tar -C ~/m1-downloads
sudo install -d -m 0755 /var/apps
~/m1-downloads/intrinsic-base
kubectl get pods -A
```

Start with the upstream `building_block` example, then stop it before deploying the M1 target. Copy this repository's `simulation/m1` directory to `~/project/m1` in the guest.

```bash
cd ~/intrinsic-core
~/bin/bazel run --jobs=4 --local_resources=memory=8192 \
  //intrinsic_runtime/example:ioc_example_application -- \
  --address localhost:17080 --operation_mode=sim
~/bin/inctl world print --address localhost:17080 --output=json
kubectl -n app-resources get pods
~/bin/inctl solution stop --address localhost:17080
~/project/m1/stage.sh "$PWD"
~/bin/bazel run --jobs=4 --local_resources=memory=8192 //workcell_lab:workcell_lab -- \
  --address localhost:17080 --operation_mode=sim
~/bin/inctl icon status --address localhost:17080 --instance_name icon
~/bin/inctl world print --address localhost:17080 --output=json
kubectl -n app-resources get pods
```

The upstream [asset swap](https://github.com/intrinsic-ai/intrinsic-core/blob/20261022.0/developer_resources/learn/tutorials/swap_assets.md), [SDF import](https://github.com/intrinsic-ai/intrinsic-core/blob/20261022.0/developer_resources/learn/tutorials/import_new_part.md), and [visualization](https://github.com/intrinsic-ai/intrinsic-core/blob/20261022.0/developer_resources/learn/tutorials/visualize_the_robot.md) tutorials explain the asset rules, ObjectWorld, and Gazebo GUI. The CLI world print reports the belief world. Collect Gazebo pod and model evidence as well to verify simulation.

## Proxy geometry and mount

The [OnRobot VGC10 v1.7 datasheet](https://onrobot.com/storage/datasheets/vgc10/datasheet_vgc10_v1.7_en.pdf) lists 101 × 100 × 100 mm and 0.814 kg. The proxy maps those dimensions to its local X, Y and Z axes as a uniform box for visual and collision geometry. Its origin is the centered mounting face, the box center is at local Z = 0.050 m, and `tool_frame` is at Z = 0.100 m. The box inertia is calculated from the listed mass and the proxy dimensions. The tool frame estimates the distal face center. Cup geometry, adapter shape, and suction are outside this model.

The Core KR 10 model defines `flange` coincident with `tool0`, fixed to `link_6`. Transforming the release's `link_6.stl` vertices by the SDF collision pose gives flange-relative Z from −0.023418 to +0.000403 m. The proxy sits at +0.0005 m on flange Z with identity rotation, leaving roughly 0.1 mm beyond that mesh bound. The expected flange-to-tool-frame Z is 0.1005 m. The [KUKA mesh provenance](https://github.com/intrinsic-ai/intrinsic-core/blob/20261022.0/third_party/kuka/kr10_r1100_2/README.md) identifies the upstream `kuka_agilus_support` package. The meshes stay in the pinned Core source tree under their [Apache 2.0 license](https://github.com/intrinsic-ai/intrinsic-core/blob/20261022.0/third_party/kuka/kr10_r1100_2/LICENSE). The staging script fetches the ICON configuration from the pinned [Apache 2.0 OMTS source](https://github.com/intrinsic-ai/intrinsic-omts/blob/343496162d5994aab22026ec9172d288aeaadd05/LICENSE) into the guest. The repository contains the original box proxy and references to upstream assets.


## Verified in the Ubuntu guest

- `kubectl get nodes -o wide` returned the local node Ready, with Ubuntu 26.04.1, kernel 7.0.0-48-generic (amd64), and containerd 2.3.2-k3s2.
- The verified Core release installer completed. `kubectl get chartassignments -A` reported all four assignments Ready and `kubectl get pods -n app-intrinsic-base` showed all 16 pods ready. A live `inctl world print --address localhost:17080 --output=json` returned the default world with its root object.
- Core's `SceneObjectImport/ImportSceneObject` accepted the VGC10 SDF and generated render and collision geometry with bounds `0.101 × 0.100 × 0.100 m` and centers at `Z = 0.050 m`. Marking the SDF frame with `intrinsic:create_attachment_entity` exposed `tool_frame` at `Z = 0.100 m` in the returned scene object.
- Core accepted a ZIP of its expanded KUKA SDF and release meshes as a scene object. For this import, the release's xacro 2.0.12 expanded `intrinsic_control/intrinsic/models/robot_definitions/kuka/kr10_r1100_2/kr10_r1100_2.sdf.xacro` from the Core tree root. The ZIP contained the expanded SDF and its 14 DAE/STL files under their existing `third_party/kuka/kr10_r1100_2` paths. Only the `model://third_party/` URI prefixes were rewritten to ZIP-relative `third_party/` paths. The import returned a `flange` attachment frame on `tool0`.
- In a cloned diagnostic ObjectWorld, `CreateObject` instantiated both imported models under the root with the same names as the M1 package. `UpdateWorldResources` applied [mount.updates.pbtxt](../simulation/m1/mount.updates.pbtxt). The mount update reparents first because reparenting to the attachment frame sets the child's relative pose. `GetTransform` returned flange-to-proxy `(0, 0, 0.0005) m` and flange-to-tool `(0, 0, 0.1005) m`, both with identity rotation. The checks use a 1 nm tolerance for floating-point transforms.
- The staging script reproduced the staged package on the guest and rejected overwriting an existing package. `protoc --encode` against the pinned Core schemas accepted the mount and scene-object manifest. The proxy XML, mass and uniform-box inertia passed static checks.

The import calls used gRPC on guest `localhost:17080`. Load the `scene_object_import.proto` and `object_world_service.proto` descriptors from the pinned Core sources using `protoc --include_imports --descriptor_set_out=...` with the release's Bazel googleapis dependency. Send `file.fileType` of `SDF` or `ZIP_BUNDLE` and base64 file contents in `file.data` to `intrinsic_proto.scene_object.v1.SceneObjectImport/ImportSceneObject`. Resolve the returned operation with `google.longrunning.Operations/GetOperation`. For diagnostic transform checks, clone `world` with a `clonedWorldHint`, create both objects from the respective `response.sceneObject` values with global aliases, then apply the mount file as `world_updates` in `UpdateWorldResources`. Query `GetTransform` between the named frames in that clone.

Local evidence is in `~/.local/share/workcell-lab-m1` on the Omarchy host. The clone ID is in `geometry-world-id` and its ObjectWorld dump is in `geometry-world.json`. The `*-import-result.json` and `flange-to-*.json` files contain the measurements. Use the same guest with `inctl world print --address localhost:17080 --world_id <clone-id>` to recheck the diagnostic world.

## Standalone Gazebo geometry check

The guest also runs a standalone headless Gazebo Jetty server. Its package versions are `gz-sim10-server=10.7.0-1~resolute` and `gz-transport15-cli=15.2.1-1~resolute` from [the OSRF Ubuntu repository](https://gazebosim.org/docs/jetty/install_ubuntu/). This uses the same Gazebo major version as Core's Bazel dependency (gz-sim 10.5.0). It exercises the geometry in an advancing Gazebo world while the upstream solution builds.

The generated world is `~/m1-downloads/gazebo-geometry-world.sdf` in the guest. It wraps the expanded KUKA SDF in a world named `workcell_lab_geometry` with Gazebo's Physics and SceneBroadcaster systems. The KUKA model is static and its Intrinsic controller plugins are removed. The proxy SDF link is added as `vgc10_proxy_link` with a pose of `0 0 0.0005 0 0 0` relative to `flange`, fixed to `tool0`. The proxy's `tool_frame` is attached to that link at its original 0.100 m offset. Mesh URIs resolve against the Core checkout using `GZ_SIM_RESOURCE_PATH`.

```bash
systemd-run --user --unit=m1-gazebo-geometry \
  --setenv=GZ_PARTITION=workcell_lab_geometry \
  --setenv=GZ_SIM_RESOURCE_PATH="$HOME/intrinsic-core" \
  /usr/libexec/gz/sim10/gz-sim-server -r -v 3 "$HOME/m1-downloads/gazebo-geometry-world.sdf"
GZ_PARTITION=workcell_lab_geometry gz service \
  -s /world/workcell_lab_geometry/scene/info --reqtype gz.msgs.Empty \
  --reptype gz.msgs.Scene --req '' --timeout 5000
GZ_PARTITION=workcell_lab_geometry gz topic -e -t /world/workcell_lab_geometry/stats -n 1
```

Gazebo reported seven KUKA visual meshes and the tool envelope dimensions from the SDF. The live `tool0` and proxy poses differed by 0.000500 m. The stats topic advanced from 7,206 to 28,067 iterations between observations, and the service was left running. The standalone server checks geometry and pose only. It has no Core solution or ICON connection.

## Managed deployment and live Gazebo

A guest-local `m1-deploy.service` runs the upstream smoke deployment, captures its ObjectWorld and pod list, and then builds and deploys M1 in simulation mode. If the M1 deployment command fails, the job attempts to restore the smoke scene. Inspect the build and deployment with `journalctl --user -u m1-deploy` and `~/m1-evidence/deploy.log`.

The first guest boot ended during the smoke build at action 39,419 of 40,170. Booting the same QCOW2 disk preserved the Kubernetes installation and 21 GiB of Bazel cache. The Kubernetes node returned Ready and all four Core chart assignments reported Ready. The transient deployment unit was absent after reboot, so it was restarted with `systemd-run --user --unit=m1-deploy "$HOME/m1-downloads/deploy-m1.sh"`. The resumed build reused the same Core tree and Bazel output base.

The upstream smoke solution built and reached Ready in simulation mode. Its ObjectWorld contained `building_block`, and both the deployed calculator and Gazebo simulator pods were 1/1 Running. Gazebo's `/world/default/scene/info` on the `intrinsic_sim` partition reported the block and its GLB visual. The world advanced past 31,603 iterations with a 2 ms step. Evidence is in `~/m1-evidence/smoke-*` in the guest.

The first M1 attempt failed during Bazel package loading because the pinned release puts the scene-object rules under `intrinsic_sdk`. The corrected BUILD passed with 1,761 executed actions and 39,918 action-cache hits. The workcell deployed in simulation mode and reached Ready. Gazebo and the KUKA HAL pod were 1/1 Running, ICON was 2/2 Running, and `inctl icon status` reported the arm and simulated I/O enabled.

The deployed default ObjectWorld (`world`) reported `kuka_rsi_hal_module`, `vgc10`, `flange` and `tool_frame`. `GetTransform` returned flange-to-proxy Z of 0.0005 m and flange-to-tool Z of 0.1005 m with identity rotation. Gazebo's managed scene showed seven arm mesh visuals and the proxy envelope nested under the KUKA model. Live `tool0` and proxy poses shared the same orientation and were 0.000500 m apart. The managed simulator advanced from 1,268 to 23,126 iterations with a 2 ms step. The guest and managed solution were left running.

### Recheck the deployed frames

Run this in the guest after the M1 build and deployment. Install the Linux x86-64 binary from the [grpcurl v1.9.4 release](https://github.com/fullstorydev/grpcurl/releases/tag/v1.9.4) as `~/bin/grpcurl`. The commands use the edition-aware `protoc` built by the pinned Core build and its fetched schema dependencies.

```bash
(
set -eu
cd ~/intrinsic-core
descriptor=$(mktemp)
trap 'rm -- "$descriptor"' EXIT
bazel-out/linux_x86_64-opt-exec/bin/external/protobuf+/protoc \
  -I intrinsic_sdk -I intrinsic_apis -I intrinsic_control -I . \
  -I bazel-intrinsic-core/external/googleapis+ \
  -I bazel-intrinsic-core/external/protobuf+/src \
  --include_imports --descriptor_set_out="$descriptor" \
  intrinsic_sdk/intrinsic/world/proto/object_world_service.proto

python3 - "$descriptor" <<'PY'
import json
import math
from pathlib import Path
import subprocess
import sys

flange = {"byName": {"frame": {"objectName": "kuka_rsi_hal_module", "frameName": "flange"}}}
checks = {
    "flange-to-proxy": ({"object": {"objectName": "vgc10"}}, 0.0005),
    "flange-to-tool": ({"frame": {"objectName": "vgc10", "frameName": "tool_frame"}}, 0.1005),
}
for name, (target, expected_z) in checks.items():
    request = {"worldId": "world", "nodeA": flange, "nodeB": {"byName": target}}
    try:
        response = subprocess.run(
            [str(Path.home() / "bin/grpcurl"), "-plaintext", "-max-time", "5",
             "-protoset", sys.argv[1], "-d", json.dumps(request), "localhost:17080",
             "intrinsic_proto.world.ObjectWorldService/GetTransform"],
            check=True, capture_output=True, text=True,
        )
        pose = json.loads(response.stdout)["aTB"]
        position = [pose["position"].get(axis, 0) for axis in "xyz"]
        rotation = [pose["orientation"].get(axis, 0) for axis in "xyzw"]
        x, y, z, w = rotation
        actual = position + [x, y, z, abs(w)]
        expected = [0, 0, expected_z, 0, 0, 0, 1]
        if not all(math.isclose(a, b, rel_tol=0, abs_tol=1e-9) for a, b in zip(actual, expected)):
            sys.exit(f"{name}: got {pose}, expected (0, 0, {expected_z}) m and identity rotation")
    except subprocess.CalledProcessError as exc:
        sys.exit(f"{name}: GetTransform failed in world: {exc.stderr.strip()}")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        sys.exit(f"{name}: could not read GetTransform result: {exc}")
    print(f"{name}: Z={position[2]:.4f} m, identity rotation")
PY
)
```

The check requires both deployed transforms within 1 nm in translation and checks the identity quaternion, accepting equivalent quaternion signs. An RPC failure prints the failing frame pair and the server error. Confirm that the M1 solution is running and that `inctl world print` lists its objects before retrying.

### View the managed Gazebo scene

Inside the Ubuntu guest, configure the OSRF APT repository using the [Gazebo Jetty Ubuntu instructions](https://gazebosim.org/docs/jetty/install_ubuntu/). The tested guest used the following CLI and GUI packages. Enable the Ubuntu Universe component if apt cannot find the QML packages.

```bash
sudo apt-get update
sudo apt-get install \
  gz-tools2 gz-transport15-cli=15.2.1-1~resolute \
  gz-sim10-cli=10.7.0-1~resolute libgz-sim10-gui=10.7.0-1~resolute \
  libgz-sim10-plugins-gui=10.7.0-1~resolute xauth \
  qml6-module-qt-labs-platform qml6-module-qt-labs-settings \
  qml6-module-qt5compat-graphicaleffects qml6-module-qtcore \
  qml6-module-qtqml-models qml6-module-qtqml-workerscript \
  qml6-module-qtquick qml6-module-qtquick-controls qml6-module-qtquick-dialogs \
  qml6-module-qtquick-layouts qml6-module-qtquick-shapes qml6-module-qtquick-window
```

Recheck the managed Gazebo server from the guest:

```bash
export GZ_PARTITION=intrinsic_sim
gz service -s /world/default/scene/info --reqtype gz.msgs.Empty \
  --reptype gz.msgs.Scene --req '' --timeout 5000
gz topic -e -t /world/default/pose/info -n 1
gz topic -e -t /world/default/stats -n 1
```

In the guest, map the meshes after the managed pod has created its shared host directory:

```bash
sudo ln -s /tmp/service_volumes/intrinsic/gzserver-meshes /mnt/gzserver-meshes
```

From an X11 or Xwayland desktop terminal on the host, run this from the VM directory containing `ssh_key`. Use trusted X11 forwarding with this isolated guest. If the guest does not get a `DISPLAY`, check that host `DISPLAY` is set and that guest sshd permits `X11Forwarding`.

```bash
ssh -Y -i ssh_key -p 22042 -o UserKnownHostsFile="$PWD/known_hosts" \
  -o StrictHostKeyChecking=accept-new ubuntu@127.0.0.1 '
  test -n "$DISPLAY" || { echo "SSH did not forward an X11 display" >&2; exit 1; }
  QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 \
    GZ_PARTITION=intrinsic_sim gz sim -g
'
```

The managed GUI rendered the KUKA arm and blue proxy using this guest's Gazebo Jetty 10.7.0 GUI over trusted X11 forwarding. If the default camera opens far from the arm, zoom and orbit around the model at the grid origin. The screenshot and raw evidence stayed on the test host.

## Simulated arm motion

Before each trial, the KUKA HAL pod used the `gazebo_hwm_stub_image`, the managed Gazebo server logged that it was ticking ICON, and `inctl icon status --address localhost:17080 --instance_name icon` reported the arm enabled. With all goals inside the configured application joint limits, ICON's `intrinsic.point_to_point_move` action moved base joint A1 by +0.200 rad and returned to the initial joint vector. The action used caps of 0.08 rad/s, 0.25 rad/s² and 1.0 rad/s³. The other five joint targets held their initial positions.

Two out-and-back trials passed. On the repeat, ICON sensed a 0.200 rad A1 change, then all six joints returned within 0.000287 rad of their starting readings. Gazebo's live pose topic measured a 0.1259 m proxy displacement and a return within 0.000029 m of its initial position. The viewer showed the arm move and return while simulation time advanced. Joint feedback and viewer-only recordings stayed on the test host.

Verification covers one joint at a time in the local simulation. Vacuum commands, simulated grasp or release, collision-aware pick-and-place, physical tool fit and hardware control remain unverified. The setup was exercised in one Ubuntu guest using the pinned release.

The standalone GUI was opened on Omarchy workspace 2 using trusted X11 forwarding over the guest's loopback-bound SSH connection. It rendered the KUKA arm and blue box live, with a directional light added for inspection. The host screenshot is `~/.local/share/workcell-lab-m1/gazebo-view.png`. To reopen after closing it, run `~/.local/share/workcell-lab-m1/open-visualizer` from the Omarchy session. The launcher uses the guest's Jetty 10.7.0 GUI, Mesa llvmpipe, and the isolated `workcell_lab_geometry` Gazebo partition.
