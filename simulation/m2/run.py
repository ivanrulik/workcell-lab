#!/usr/bin/env python3
"""Run one M2 demonstration in the Intrinsic-managed Gazebo world."""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time

WORLD = "/world/default"
PART = "m2_workpiece"
ICON = "intrinsic_proto.icon.v1.IconApi/"
GAZEBO = dict(os.environ, GZ_PARTITION="intrinsic_sim")
JOINT_TOPIC = "/workcell_lab/m2/grasp"
# Frames have root/world axes. Source and destination origins are the part center.
SOURCE = (0.540, 0.0, 0.7745)
SWEEP = 0.6
DESTINATION = (SOURCE[0] * math.cos(SWEEP), -SOURCE[0] * math.sin(SWEEP), SOURCE[2])
PART_HALF_HEIGHT = 0.020
POSE_TOLERANCE = 0.008
JOINT_TOLERANCE = 0.003
TOOL_OFFSET = 0.1005
HOME_JOINTS = [0, -math.pi / 2, math.pi / 2, 0, 0, 0]


def run(*args, env=None):
    return subprocess.check_output(args, env=env, text=True, timeout=12)


def position(pose):
    return tuple(pose.get("position", {}).get(axis, 0.0) for axis in "xyz")


def poses():
    result = run("gz", "topic", "-e", "-n", "1", "-t", WORLD + "/pose/info",
                 "--json-output", env=GAZEBO)
    return {pose["name"]: pose for pose in json.loads(result)["pose"] if "name" in pose}


def tip(pose):
    q = pose["orientation"]
    x, y, z, w = (q.get(axis, 0.0) for axis in "xyzw")
    direction = (2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x*x + y*y))
    center = tuple(p + TOOL_OFFSET * d for p, d in zip(position(pose), direction))
    return center, direction


def service(name, message, request):
    response = run("gz", "service", "-s", WORLD + "/" + name, "--reqtype",
                   "gz.msgs." + message, "--reptype", "gz.msgs.Boolean",
                   "--req", request, "--timeout", "2000", env=GAZEBO)
    if "data: true" not in response:
        raise RuntimeError(f"Gazebo {name} failed: {response.strip()}")


def create_model(sdf, point):
    x, y, z = point
    service("create", "EntityFactory", f'sdf: {json.dumps(sdf)} '
            f'pose {{position {{x: {x} y: {y} z: {z}}} orientation {{w: 1}}}}')


def spawn_part(point):
    scene = poses()
    for name, station, width in (("source", SOURCE, 0.32), ("destination", DESTINATION, 0.14)):
        model = f"m2_{name}_support"
        if model not in scene:
            box = f"<geometry><box><size>0.14 {width} 0.04</size></box></geometry>"
            create_model(f'<sdf version="1.9"><model name="{model}"><static>true</static>'
                         f'<link name="support"><collision name="top">{box}</collision>'
                         f'<visual name="top">{box}</visual></link></model></sdf>',
                         (station[0], station[1], station[2] - 0.04))
    if PART in scene:
        service("remove", "Entity", f'name: "{PART}" type: MODEL')
        deadline = time.monotonic() + 3
        while PART in poses():
            if time.monotonic() >= deadline:
                raise RuntimeError("Existing M2 workpiece did not disappear")
    sdf = Path(__file__).with_name("workpiece.sdf").read_text()
    create_model(sdf, (point[0], point[1], point[2] + 0.001))
    check_near(position(poses()[PART]), point, "source reset")


def joint_state(expected, command):
    listener = subprocess.Popen(
        ["gz", "topic", "-e", "-n", "1", "-t", JOINT_TOPIC + "/state",
         "--json-output"], env=GAZEBO, stdout=subprocess.PIPE, text=True)
    try:
        time.sleep(0.3)
        command()
        output, _ = listener.communicate(timeout=8)
        if not output or json.loads(output).get("data") != expected:
            raise RuntimeError(f"Expected Gazebo joint {expected}, received {output!r}")
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f"Gazebo did not confirm joint {expected}") from exc
    finally:
        if listener.poll() is None:
            listener.terminate()
            listener.communicate()
    print(f"Gazebo fixed joint: {expected}", flush=True)


def attach_joint(parent):
    # Gazebo 10.5 attaches on system load, so add it only after the grasp gate.
    xml = (f"<parent_link>tool0</parent_link><child_model>{PART}</child_model>"
           "<child_link>body</child_link>"
           f"<attach_topic>{JOINT_TOPIC}/attach</attach_topic>"
           f"<detach_topic>{JOINT_TOPIC}/detach</detach_topic>"
           f"<output_topic>{JOINT_TOPIC}/state</output_topic>")
    joint_state("attached", lambda: service(
        "entity/system/add", "EntityPlugin_V",
        f'entity {{id: {parent["id"]}}} plugins {{'
        'name: "gz::sim::systems::DetachableJoint" '
        'filename: "static://gz::sim::systems::DetachableJoint" '
        f'innerxml: {json.dumps(xml)}}}'))


def detach_joint():
    joint_state("detached", lambda: run("gz", "topic", "-t", JOINT_TOPIC + "/detach",
                                         "-m", "gz.msgs.Empty", "-p", "", env=GAZEBO))


def quaternion(pose):
    return tuple(pose["orientation"].get(axis, 0.0) for axis in "xyzw")


def multiply(a, b):
    x, y, z, w = a
    j, k, l, m = b
    return (w*j + x*m + y*l - z*k, w*k - x*l + y*m + z*j,
            w*l + x*k - y*j + z*m, w*m - x*j - y*k - z*l)


def relative_pose(scene):
    tool, part = scene["tool0"], scene[PART]
    x, y, z, w = quaternion(tool)
    inverse = (-x, -y, -z, w)
    delta = tuple(b - a for a, b in zip(position(tool), position(part)))
    return (multiply(multiply(inverse, (*delta, 0)), quaternion(tool))[:3],
            multiply(inverse, quaternion(part)))


def angle_between(a, b):
    dot = abs(sum(x*y for x, y in zip(a, b)))
    return 2 * math.acos(min(1, dot))


def check_near(actual, expected, label):
    if math.dist(actual, expected) > POSE_TOLERANCE:
        raise RuntimeError(f"{label}: expected {expected}, measured {actual}")


def require_simulation():
    def pod(name):
        data = json.loads(run("kubectl", "-n", "app-resources", "get", "pod", name, "-o", "json"))
        if not all(item["ready"] for item in data["status"]["containerStatuses"]):
            raise RuntimeError(f"{name} is not ready")
        return data["spec"]["containers"][0]

    gazebo = pod("rs-gazebo-simulator-0")
    hal = pod("rs-kuka-rsi-hal-module-0")
    pod("rs-icon-0")
    logs = run("kubectl", "-n", "app-resources", "logs", "rs-gazebo-simulator-0")
    if ("asset_simulation_server_main" not in " ".join(gazebo["args"])
            or "gazebo_hwm_stub_image" not in hal["image"]
            or "Initialized GazeboHWM" not in logs or "Starting Icon tick" not in logs):
        raise RuntimeError("Cannot prove ICON is connected to managed Gazebo")
    scene = poses()
    if "tool0" not in scene or "vgc10" not in scene:
        raise RuntimeError("The managed M1 scene is missing the KUKA tool or proxy")
    print("Verified managed Gazebo HAL stub and KUKA proxy.", flush=True)


class Arm:
    def __init__(self, grpcurl, descriptor):
        self.command = [grpcurl, "-plaintext", "-protoset", descriptor,
                        "-H", "x-resource-instance-name: icon"]
        self.session = None
        config = next(p for p in self.rpc("GetConfig")["partConfigs"] if p["name"] == "arm")
        self.limits = config["genericConfig"]["jointLimitsConfig"]["applicationLimits"]
        status = self.rpc("GetStatus")
        if status.get("sessions") or status["partStatus"]["arm"]["operationalStatus"]["state"] != "ENABLED":
            raise RuntimeError("Simulated arm must be enabled and have no active ICON session")
        if len(self.joints(status)) != 6:
            raise RuntimeError("Expected six KUKA joints")

    def rpc(self, name, request=None):
        return json.loads(run(*self.command, "-max-time", "5", "-d", json.dumps(request or {}),
                              "localhost:17080", ICON + name))

    @staticmethod
    def joints(status):
        return [entry.get("positionSensed", 0) for entry in status["partStatus"]["arm"]["jointStates"]]

    def __enter__(self):
        self.session = subprocess.Popen(
            self.command + ["-max-time", "120", "-d", "@", "localhost:17080", ICON + "OpenSession"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        try:
            self.request({"initialSessionData": {"allocateParts": {"part": ["arm"]}}})
        except Exception:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        self.session.stdin.close()
        try:
            self.session.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.session.terminate()
            self.session.wait(timeout=5)
        self.session.stdout.close()

    def request(self, request):
        self.session.stdin.write(json.dumps(request) + "\n")
        self.session.stdin.flush()
        lines = []
        for line in self.session.stdout:
            lines.append(line)
            if line.strip() == "{}" or line.rstrip() == "}":
                response = json.loads("".join(lines))
                status = response.get("status", {})
                if status.get("code", 0):
                    raise RuntimeError(status["message"])
                return
        raise RuntimeError("ICON closed the session before acknowledging the request")

    def add_actions(self, goals):
        limits = dict(self.limits)
        for name, cap in (("maxVelocity", 0.4), ("maxAcceleration", 0.6), ("maxJerk", 2.0)):
            limits[name] = {"values": [min(cap, configured) for configured in limits[name]["values"]]}
        actions = []
        for identifier, goal in enumerate(goals.values(), 1):
            if len(goal) != 6 or not all(lo <= value <= hi for lo, value, hi in zip(
                    limits["minPosition"]["values"], goal, limits["maxPosition"]["values"])):
                raise RuntimeError(f"Joint target outside simulated arm limits: {goal}")
            actions.append({
                "actionInstanceId": str(identifier), "partName": "arm",
                "actionTypeName": "intrinsic.point_to_point_move", "fixedParameters": {
                    "@type": "type.googleapis.com/intrinsic_proto.icon.actions.proto.PointToPointMoveFixedParams",
                    "goalPosition": {"joints": goal}, "goalVelocity": {"joints": [0] * 6},
                    "jointLimits": limits,
                },
            })
        self.request({"addActionsAndReactions": {"actionInstances": actions}})

    def move(self, identifier, goal, during_motion):
        self.request({"startActionsRequest": {"actionInstanceIds": [str(identifier)]}})
        deadline = time.monotonic() + 15
        stable = 0
        while time.monotonic() < deadline:
            during_motion()
            measured = self.joints(self.rpc("GetStatus"))
            if max(abs(a - b) for a, b in zip(measured, goal)) < JOINT_TOLERANCE:
                stable += 1
                if stable == 3:
                    return
            else:
                stable = 0
            time.sleep(0.08)
        raise RuntimeError(f"Motion timed out: expected {goal}, measured {measured}")


def sequence(*children):
    """Tick a sequence of blocking leaves, stopping at the first failure."""
    for child in children:
        if child() is False:
            return False
    return True


def cycle(arm, miss):
    def joints_at(yaw, lift=0):
        return [yaw, -math.pi / 2, math.pi / 2 - lift, 0, math.pi / 2 + lift, 0]

    goals = {
        "source_approach": joints_at(0, 0.20),
        "source": joints_at(0),
        "destination_approach": joints_at(SWEEP, 0.20),
        "destination": joints_at(SWEEP),
        "home": HOME_JOINTS,
    }
    identifiers = {name: index for index, name in enumerate(goals, 1)}
    initial = (SOURCE[0], SOURCE[1] + 0.100, SOURCE[2]) if miss else SOURCE
    print(f"Gazebo world frames: source={SOURCE}, destination={DESTINATION}, "
          f"home_joints={HOME_JOINTS}", flush=True)
    if JOINT_TOPIC + "/state" in run("gz", "topic", "-l", env=GAZEBO).splitlines():
        raise RuntimeError("M2 joint system already loaded; restart the managed scene before another run")
    arm.add_actions(goals)
    spawn_part(initial)
    attachment = None
    carry_drift = []

    def observe():
        if attachment is not None:
            offset, rotation = relative_pose(poses())
            carry_drift.append((math.dist(offset, attachment[0]),
                                angle_between(rotation, attachment[1])))

    def move(name):
        print(name, flush=True)
        arm.move(identifiers[name], goals[name], observe)

    def grasp():
        nonlocal attachment
        scene = poses()
        center, direction = tip(scene["tool0"])
        part = position(scene[PART])
        top = (part[0], part[1], part[2] + PART_HALF_HEIGHT)
        print(f"Vacuum on: distal face {center}, workpiece top {top}", flush=True)
        if math.dist(center, top) > POSE_TOLERANCE or direction[2] > -0.996:
            return False
        attach_joint(scene["kuka_rsi_hal_module"])
        attachment = relative_pose(poses())
        return True

    def lift():
        move("source_approach")
        scene = poses()
        height = position(scene[PART])[2] - initial[2]
        print(f"Source approach tool frame: {tip(scene['tool0'])[0]}; part lift: {height:.4f} m", flush=True)
        if height < 0.075:
            raise RuntimeError("Grasp confirmation failed: workpiece did not lift")

    def release():
        nonlocal attachment
        check_near(position(poses()[PART]), DESTINATION, "placement before release")
        print(f"Carry samples={len(carry_drift)}, max tool-relative drift="
              f"{max(d[0] for d in carry_drift):.6f} m, "
              f"{math.degrees(max(d[1] for d in carry_drift)):.4f} degrees", flush=True)
        detach_joint()
        attachment = None

    def verify():
        scene = poses()
        final = position(scene[PART])
        rotation = quaternion(scene[PART])
        expected_rotation = (0, 0, math.sin(-SWEEP / 2), math.cos(SWEEP / 2))
        if angle_between(rotation, expected_rotation) > math.radians(3):
            raise RuntimeError(f"Final orientation differs from destination yaw: {rotation}")
        check_near(final, DESTINATION, "final position in Gazebo world")
        separation = math.dist(tip(scene["tool0"])[0], final)
        time.sleep(0.5)
        if math.dist(position(poses()[PART]), final) > 0.001 or separation < 0.075:
            raise RuntimeError("Release check failed: workpiece did not settle away from the tool")
        print(f"PASS final part center {final} m, orientation {rotation}; "
              f"release verified after return home (tool separation {separation:.4f} m)", flush=True)

    if not sequence(lambda: move("source_approach"), lambda: move("source"), grasp,
                    lift, lambda: move("destination_approach"), lambda: move("destination"),
                    release, lambda: move("destination_approach"), lambda: move("home"), verify):
        move("source_approach")
        move("home")
        check_near(position(poses()[PART]), initial, "failed grasp must leave part in place")
        raise RuntimeError("Grasp unconfirmed; transfer skipped, arm returned home")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--core", type=Path, default=Path.home() / "intrinsic-core")
    parser.add_argument("--grpcurl", default=str(Path.home() / "bin/grpcurl"))
    parser.add_argument("--miss", action="store_true", help="offset the part and expect no transfer")
    args = parser.parse_args()
    require_simulation()
    with tempfile.TemporaryDirectory() as scratch:
        descriptor = str(Path(scratch) / "icon.protoset")
        core = args.core.resolve()
        run(str(core / "bazel-out/linux_x86_64-opt-exec/bin/external/protobuf+/protoc"),
            "-I", str(core / "intrinsic_apis"), "-I", str(core / "bazel-intrinsic-core/external/googleapis+"),
            "-I", str(core / "bazel-intrinsic-core/external/protobuf+/src"),
            "--include_imports", "--descriptor_set_out=" + descriptor,
            str(core / "intrinsic_apis/intrinsic/icon/proto/v1/service.proto"),
            str(core / "intrinsic_apis/intrinsic/icon/actions/point_to_point_move.proto"))
        with Arm(args.grpcurl, descriptor) as arm:
            cycle(arm, args.miss)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, OSError, KeyError, subprocess.SubprocessError) as exc:
        raise SystemExit(f"M2 failed: {exc}") from exc
