#!/usr/bin/env python3
"""Run repeated pick-and-place cycles in the Intrinsic-managed Gazebo world."""

import argparse
from contextlib import contextmanager
import fcntl
import json
import math
import os
import re
import select
import signal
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
HOME_VELOCITY_TOLERANCE = 0.001
TOOL_OFFSET = 0.1005
HOME_JOINTS = [0, -math.pi / 2, math.pi / 2, 0, 0, 0]


class UnreachableStation(RuntimeError):
    """The requested station is outside the validated motion family."""


class FailedGrasp(RuntimeError):
    """The gripper missed and the arm returned home."""


class RestartRequired(RuntimeError):
    """Observed state does not permit automatic recovery."""


def station_point(yaw, radius=SOURCE[0], height=SOURCE[2]):
    return radius * math.cos(yaw), -radius * math.sin(yaw), height


def station_angles(path):
    if path is None:
        return 0.0, SWEEP
    values = json.loads(path.read_text())
    if not isinstance(values, dict) or set(values) != {"source_a1_rad", "destination_a1_rad"}:
        raise ValueError("Station configuration requires source_a1_rad and destination_a1_rad")
    source, destination = values["source_a1_rad"], values["destination_a1_rad"]
    if not all(type(value) in (int, float) and math.isfinite(value)
               for value in (source, destination)):
        raise ValueError("Station angles must be finite numbers")
    if not (-0.10 <= source <= 0.10 and 0.50 <= destination <= 0.75
            and station_point(source)[1] - station_point(destination)[1] >= 0.245):
        raise UnreachableStation(
            "A1 source must be in [-0.10, 0.10] rad, destination in [0.50, 0.75] rad, "
            "and the stations must be separated by at least 0.245 m along world Y")
    return source, destination


def run(*args, env=None):
    return subprocess.check_output(args, env=env, text=True, timeout=12)


def finite_fields(values, axes):
    # Gazebo protobuf JSON omits zero-valued scalars, but the vector must exist.
    result = tuple(values.get(axis, 0.0) for axis in axes)
    if not all(type(value) in (int, float) and math.isfinite(value) for value in result):
        raise RuntimeError(f"Invalid Gazebo telemetry: {values}")
    return result


def position(pose):
    return finite_fields(pose["position"], "xyz")


def poses():
    result = run("gz", "topic", "-e", "-n", "1", "-t", WORLD + "/pose/info",
                 "--json-output", env=GAZEBO)
    return {pose["name"]: pose for pose in json.loads(result.strip().splitlines()[-1])["pose"] if "name" in pose}


def tip(pose):
    x, y, z, w = quaternion(pose)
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


def checked_part(scene, expected_id, name=PART):
    part = scene.get(name)
    if part is None or part["id"] != expected_id:
        raise RuntimeError("Workpiece identity changed; restart required")
    return part


def spawn_part(point, retained, source=SOURCE, destination=DESTINATION):
    scene = poses()
    if any(name.startswith("m4_") for name in scene):
        raise RestartRequired("M4 pallet scene is loaded; redeploy before running M3")
    existing = scene.get(PART)
    if retained is not None:
        checked_part(scene, retained)
    expected_id = existing["id"] if existing is not None else None
    stations = [(f"m2_{name}_support", (xyz[0], xyz[1], xyz[2] - 0.04), width)
                for name, xyz, width in (("source", source, 0.32),
                                         ("destination", destination, 0.14))]
    for model, center, _ in stations:
        if model in scene and (math.dist(position(scene[model]), center) > 0.002 or
                               angle_between(quaternion(scene[model]), (0, 0, 0, 1)) > 0.01):
            raise RestartRequired("Station layout differs from the loaded supports; restart required")
    for model, center, width in stations:
        if model not in scene:
            box = f"<geometry><box><size>0.14 {width} 0.04</size></box></geometry>"
            create_model(f'<sdf version="1.9"><model name="{model}"><static>true</static>'
                         f'<link name="support"><collision name="top">{box}</collision>'
                         f'<visual name="top">{box}</visual></link></model></sdf>', center)
    if expected_id is not None:
        checked_part(poses(), expected_id)
        x, y, z = point
        # Reset only before approach, while the joint is confirmed detached.
        service("set_pose", "Pose", f'id: {expected_id} position {{x: {x} y: {y} z: {z + 0.001}}} '
                'orientation {w: 1}')
    else:
        sdf = Path(__file__).with_name("workpiece.sdf").read_text()
        create_model(sdf, (point[0], point[1], point[2] + 0.001))
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        scene = poses()
        part = checked_part(scene, expected_id) if expected_id is not None else scene.get(PART)
        if part is not None and math.dist(position(part), point) <= 0.002 and (
                angle_between(quaternion(part), (0, 0, 0, 1)) <= math.radians(1)):
            print(f"Source reset: part {part['id']} at {position(part)}", flush=True)
            return part["id"]
    raise RuntimeError("Detached workpiece did not reset at source")


def topic_endpoints(topic):
    info = run("gz", "topic", "-i", "-t", topic, env=GAZEBO)
    publishers, _, subscribers = info.partition("Subscribers [")
    addresses = r"tcp://[^: \n]+:[0-9]+"
    return set(re.findall(addresses, publishers)), set(re.findall(addresses, subscribers))


def require_provider(endpoints, ip, topic):
    if not endpoints or {address.rsplit(":", 1)[0] for address in endpoints} != {f"tcp://{ip}"}:
        raise RuntimeError(f"Unexpected Gazebo endpoints for {topic}: {sorted(endpoints)}")


def joint_endpoints(ip, command_topic):
    state_topic = (command_topic.rsplit("/", 1)[0] or JOINT_TOPIC) + "/state"
    publishers, subscribers = topic_endpoints(state_topic)
    command_publishers, command_subscribers = topic_endpoints(command_topic)
    if subscribers or command_publishers:
        raise RuntimeError("Unexpected joint state subscriber or command publisher")
    if publishers:
        require_provider(publishers, ip, state_topic)
    if command_subscribers:
        require_provider(command_subscribers, ip, command_topic)
    return publishers, command_subscribers


def joint_state(expected, command, ip, command_topic):
    state_topic = (command_topic.rsplit("/", 1)[0] or JOINT_TOPIC) + "/state"
    listener = None
    try:
        publishers, command_subscribers = joint_endpoints(ip, command_topic)
        require_provider(publishers, ip, state_topic)
        require_provider(command_subscribers, ip, command_topic)
        listener = subprocess.Popen(
            ["gz", "topic", "-e", "-n", "1", "-t", state_topic, "--json-output"],
            env=GAZEBO, stdout=subprocess.PIPE, text=True)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            current_publishers, subscribers = topic_endpoints(state_topic)
            if current_publishers != publishers or len(subscribers) > 1:
                raise RuntimeError("Joint discovery changed while arming the listener")
            if listener.poll() is not None or select.select([listener.stdout], [], [], 0)[0]:
                raise RuntimeError("Joint listener exited or received data before command")
            if subscribers:
                break
        else:
            raise RuntimeError("Gazebo state listener was not discovered")
        command()
        output, _ = listener.communicate(timeout=8)
        if listener.returncode != 0 or not output or json.loads(output).get("data") != expected:
            raise RuntimeError(f"Expected Gazebo joint {expected}, received {output!r}")
        require_provider(topic_endpoints(state_topic)[0], ip, state_topic)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        raise RuntimeError(
            f"Joint {expected} not confirmed ({exc}); restart required before further motion"
        ) from exc
    finally:
        if listener is not None and listener.poll() is None:
            listener.terminate()
            listener.communicate()
    print(f"Gazebo fixed joint: {expected}", flush=True)


def attach_joint(parent, reuse, ip, part_name=PART, joint_topic=JOINT_TOPIC):
    if not reuse:
        # The distinct alias prevents an unpatched server from silently auto-attaching.
        plugin = "gz::sim::systems::WorkcellDetachableJoint"
        xml = (f"<parent_link>tool0</parent_link><child_model>{part_name}</child_model>"
               "<child_link>body</child_link><initial_attach>false</initial_attach>"
               f"<attach_topic>{joint_topic}/attach</attach_topic>"
               f"<detach_topic>{joint_topic}/detach</detach_topic>"
               f"<output_topic>{joint_topic}/state</output_topic>")
        attach_topic = joint_topic + "/attach"
        try:
            if any(joint_endpoints(ip, attach_topic)):
                raise RuntimeError("Joint endpoints already exist before plugin install")
            service("entity/system/add", "EntityPlugin_V",
                    f'entity {{id: {parent["id"]}}} plugins {{'
                    f'name: "{plugin}" filename: "static://{plugin}" '
                    f'innerxml: {json.dumps(xml)}}}')
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                if all(joint_endpoints(ip, attach_topic)):
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("Detached joint endpoints did not appear")
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
            raise RuntimeError(
                f"Joint installation not confirmed ({exc}); restart required before further motion"
            ) from exc
    if joint_topic == JOINT_TOPIC:
        joint_command("attached", "attach", ip)
    else:
        joint_command("attached", "attach", ip, joint_topic)


def joint_command(expected, command, ip, joint_topic=JOINT_TOPIC):
    topic = joint_topic + "/" + command
    joint_state(expected, lambda: run("gz", "topic", "-t", topic,
                                      "-m", "gz.msgs.Empty", "-p", "", env=GAZEBO), ip, topic)


def quaternion(pose):
    result = finite_fields(pose["orientation"], "xyzw")
    norm = math.hypot(*result)
    if not math.isclose(norm, 1.0, abs_tol=1e-3):
        raise RuntimeError(f"Invalid Gazebo orientation: {result}")
    return tuple(value / norm for value in result)


def multiply(a, b):
    x, y, z, w = a
    j, k, l, m = b
    return (w*j + x*m + y*l - z*k, w*k - x*l + y*m + z*j,
            w*l + x*k - y*j + z*m, w*m - x*j - y*k - z*l)


def relative_pose(scene, part_name=PART):
    tool, part = scene["tool0"], scene[part_name]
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


KUBE = ("kubectl", "--kubeconfig", str(Path.home() / ".kube/config"))
PODS = (*KUBE, "-n", "app-resources")


def ready_pod(name):
    data = json.loads(run(*PODS, "get", "pod", name, "-o", "json"))
    expected = data["spec"]["containers"]
    actual = data["status"]["containerStatuses"]
    if data["metadata"].get("deletionTimestamp") or not actual or len(actual) != len(expected) or not all(
            item["ready"] for item in actual):
        raise RuntimeError(f"{name} is not ready")
    return data


def instance(pod):
    return pod["metadata"]["uid"], pod["status"]["containerStatuses"][0]["containerID"]


def require_simulation():
    api = run(*KUBE, "config", "view", "--minify", "-o", "json")
    if json.loads(api)["clusters"][0]["cluster"]["server"] != "https://127.0.0.1:6443":
        raise RuntimeError("Expected the isolated guest's local k3s API")
    gazebo = ready_pod("rs-gazebo-simulator-0")
    hal = ready_pod("rs-kuka-rsi-hal-module-0")
    icon = ready_pod("rs-icon-0")
    node = run(*KUBE, "get", "nodes", "-o", "json")
    if [item["metadata"]["name"] for item in json.loads(node)["items"]] != ["workcell-lab-m1"]:
        raise RuntimeError("Expected a single isolated workcell-lab-m1 node")
    specs = [pod["spec"] for pod in (gazebo, hal, icon)]
    if any(spec["nodeName"] != "workcell-lab-m1" for spec in specs):
        raise RuntimeError("Simulator and ICON must be on the isolated guest node")
    for spec in (specs[0], specs[2]):
        if not any(volume.get("hostPath", {}).get("path") == "/tmp/intrinsic_icon"
                   for volume in spec["volumes"]):
            raise RuntimeError("Simulator and ICON must share the guest HAL socket directory")
    logs = run(*PODS, "logs", "rs-gazebo-simulator-0")
    if ("asset_simulation_server_main" not in " ".join(specs[0]["containers"][0]["args"])
            or "gazebo_hwm_stub_image" not in specs[1]["containers"][0]["image"]
            or "Initialized GazeboHWM" not in logs or "Starting Icon tick" not in logs
            or "kuka_rsi_hal_module, icon:icon" not in logs):
        raise RuntimeError("Cannot prove ICON is connected to managed Gazebo")
    ip = gazebo["status"]["podIP"]
    for channel, name in (("topic", "/pose/info"), ("service", "/entity/system/add"),
                          ("service", "/create"), ("service", "/set_pose")):
        info = run("gz", channel, "-i", "-" + ("t" if channel == "topic" else "s"),
                   WORLD + name, env=GAZEBO)
        hosts = re.findall(r"tcp://([^: ]+):[0-9]+", info.split("Subscribers [")[0])
        if set(hosts) != {ip}:
            raise RuntimeError(f"Cannot bind {name} to verified Gazebo pod IP {ip}: {info.strip()}")
    scene = poses()
    if not {"tool0", "vgc10", "kuka_rsi_hal_module"} <= scene.keys():
        raise RuntimeError("The managed M1 scene is missing the KUKA tool or proxy")
    print(f"Verified Gazebo HAL stub, Gazebo {instance(gazebo)}, ICON {instance(icon)}", flush=True)
    return gazebo, icon


@contextmanager
def icon_endpoint(icon):
    command = (*PODS, "port-forward", "--address", "127.0.0.1", "pod/" + icon["metadata"]["name"], ":9090")
    with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as tunnel:
        try:
            if not select.select([tunnel.stdout], [], [], 10)[0]:
                raise RuntimeError("Timed out binding verified ICON pod")
            message = tunnel.stdout.readline()
            match = re.fullmatch(r"Forwarding from (127\.0\.0\.1:[0-9]+) -> 9090\n", message)
            if not match or instance(ready_pod("rs-icon-0")) != instance(icon):
                raise RuntimeError(f"Could not bind verified ICON pod: {message.strip()}")
            yield match[1]
        finally:
            tunnel.terminate()
            tunnel.wait(timeout=5)


class Arm:
    def __init__(self, grpcurl, descriptor, endpoint):
        self.endpoint = endpoint
        self.command = [grpcurl, "-plaintext", "-protoset", descriptor,
                        "-H", "x-resource-instance-name: icon"]
        self.session = None
        config = next(p for p in self.rpc("GetConfig")["partConfigs"] if p["name"] == "arm")
        self.limits = config["genericConfig"]["jointLimitsConfig"]["applicationLimits"]
        status = self.rpc("GetStatus")
        if status.get("sessions") or status["partStatus"]["arm"]["operationalStatus"]["state"] != "ENABLED":
            raise RuntimeError("Simulated arm must be enabled and have no active ICON session")
        self.joints(status)

    def rpc(self, name, request=None):
        return json.loads(run(*self.command, "-max-time", "5", "-d", json.dumps(request or {}),
                              self.endpoint, ICON + name))

    @staticmethod
    def joints(status):
        entries = status["partStatus"]["arm"]["jointStates"]
        values = [entry["positionSensed"] for entry in entries]
        if len(values) != 6 or not all(type(value) in (float, int) and math.isfinite(value) for value in values):
            raise RuntimeError(f"Expected six finite sensed KUKA joints, got {values}")
        return values

    def __enter__(self):
        self.session = subprocess.Popen(
            self.command + ["-max-time", "120", "-d", "@", self.endpoint, ICON + "OpenSession"],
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
                raise UnreachableStation(f"Joint target outside simulated arm limits: {goal}")
            actions.append({
                "actionInstanceId": str(identifier), "partName": "arm",
                "actionTypeName": "intrinsic.point_to_point_move", "fixedParameters": {
                    "@type": "type.googleapis.com/intrinsic_proto.icon.actions.proto.PointToPointMoveFixedParams",
                    "goalPosition": {"joints": goal}, "goalVelocity": {"joints": [0] * 6},
                    "jointLimits": limits,
                },
            })
        self.request({"addActionsAndReactions": {"actionInstances": actions}})

    def move(self, identifier, goal, during_motion, *, start_deadline=None):
        if start_deadline is not None and time.monotonic() >= start_deadline:
            raise ValueError("Native perception expired before first motion dispatch")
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


def attempt_marker(gazebo):
    uid, container_id = instance(gazebo)
    return Path.home() / ".local/state/workcell-lab/m2" / f"{uid}-{container_id.split('://')[-1]}"


def reusable_part(marker, ip):
    topics = run("gz", "topic", "-l", env=GAZEBO).splitlines()
    loaded = JOINT_TOPIC + "/state" in topics
    if not marker.exists() and not loaded:
        return None
    record = marker.read_text().strip() if marker.exists() else ""
    match = re.fullmatch(r"(detached|pending) ([0-9]+)", record)
    if not match:
        raise RestartRequired("Joint state unknown; restart required before further motion")
    state, part_id = match[1], int(match[2])
    checked_part(poses(), part_id)
    topic = JOINT_TOPIC + "/state"
    if loaded:
        try:
            require_provider(topic_endpoints(topic)[0], ip, topic)
        except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
            raise RestartRequired(f"Cannot verify retained joint provider ({exc}); restart required") from exc
    if state != "detached" or not loaded:
        raise RestartRequired(
            f"Interrupted cycle for verified workpiece {part_id}: joint state unknown; "
            "restart required before further motion")
    return part_id


def record_state(marker, state, part_id):
    write_checkpoint(marker, f"{state} {part_id}\n")


def write_checkpoint(marker, content):
    pending = marker.with_suffix(".tmp")
    with pending.open("w") as output:
        output.write(content)
        output.flush()
        os.fsync(output.fileno())
    pending.replace(marker)
    fd = os.open(marker.parent, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def require_stationary_home(arm):
    previous_stamp = 0
    previous_positions = None
    max_error = max_speed = 0.0
    for index in range(3):
        if index:
            time.sleep(0.08)
        try:
            status = arm.rpc("GetStatus")
            part = status["partStatus"]["arm"]
            stamp = int(part["timestampNs"])
            positions = Arm.joints(status)
            velocities = [entry["velocitySensed"] for entry in part["jointStates"]]
            if (stamp <= previous_stamp or len(velocities) != 6
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in velocities)
                    or part["operationalStatus"]["state"] != "ENABLED"):
                raise ValueError("expected new enabled-arm status with six finite sensed velocities")
        except (KeyError, TypeError, ValueError, RuntimeError, OSError, subprocess.SubprocessError) as exc:
            raise RestartRequired(f"Stationary home not verified ({exc}); no motion or reset; "
                                  "restart required if fresh telemetry cannot be established") from exc
        error = max(abs(a - b) for a, b in zip(positions, HOME_JOINTS, strict=True))
        speed = max(abs(value) for value in velocities)
        if error >= JOINT_TOLERANCE:
            raise RestartRequired("Stationary home not verified: arm is outside home tolerance; "
                                  "restart required before further motion")
        # The simulated HAL can report zero velocity while positions change.
        if previous_positions is not None:
            elapsed = (stamp - previous_stamp) / 1e9
            speed = max(speed, max(abs(a - b) / elapsed
                                   for a, b in zip(positions, previous_positions, strict=True)))
        previous_stamp, previous_positions = stamp, positions
        if speed >= HOME_VELOCITY_TOLERANCE:
            raise RestartRequired(f"Stationary home not verified: arm is moving ({speed:.6f} rad/s); "
                                  "no motion or reset; retry only after it settles at home")
        max_error, max_speed = max(max_error, error), max(max_speed, speed)
    print(f"Stationary home verified: 3 fresh samples, max error={max_error:.6f} rad, "
          f"max speed={max_speed:.6f} rad/s", flush=True)


def cycle(arm, miss, marker, ip, source_yaw=0.0, destination_yaw=SWEEP, *, pallet=None, perceive_source=None, fixture_yaw=None):
    source, destination = station_point(source_yaw), station_point(destination_yaw)
    slot = pallet.slot if pallet is not None else None
    part_name = PART if slot is None else slot.name
    if slot is not None:
        destination, destination_yaw = slot.center, slot.yaw

    def motion_goals(yaw):
        def joints_at(yaw, lift=0):
            return [yaw, -math.pi / 2, math.pi / 2 - lift, 0, math.pi / 2 + lift, 0]

        goals = {
            "source_approach": joints_at(yaw, 0.20),
            "source": joints_at(yaw),
            "destination_approach": joints_at(destination_yaw, 0.20),
            "destination": joints_at(destination_yaw),
            "home": HOME_JOINTS,
        }
        if slot is not None:
            goals.update(destination_approach=slot.approach_joints, destination=slot.contact_joints)
        return goals

    if perceive_source is not None and pallet is not None:
        raise ValueError("Native source selection is only supported for a single part")
    if fixture_yaw is not None and (perceive_source is None or not -0.10 <= fixture_yaw <= 0.10):
        raise ValueError("Fixture yaw requires native perception and the validated source arc")
    fixture = source if fixture_yaw is None else station_point(fixture_yaw)
    initial = (fixture[0], fixture[1] + 0.100, fixture[2]) if miss else fixture
    print(f"Gazebo world frames: source={source}, destination={destination}, "
          f"home_joints={HOME_JOINTS}", flush=True)
    retained = reusable_part(marker, ip) if pallet is None else None
    require_stationary_home(arm)
    if perceive_source is None:
        goals = motion_goals(source_yaw)
        arm.add_actions(goals)
    part_id = (spawn_part(initial, retained, source, destination) if pallet is None
               else pallet.replenish(initial))
    if retained is not None and part_id != retained:
        raise RuntimeError("Workpiece changed during detached reset; restart required")
    start_deadline = None
    if perceive_source is not None:
        estimate, start_deadline = perceive_source()
        if miss and not estimate.outside_source:
            raise ValueError("Negative trial unexpectedly produced an eligible native pick")
        if not miss and estimate.outside_source:
            raise ValueError("Native estimate is outside the source translation envelope")
        actual = position(checked_part(poses(), part_id))
        if miss:
            check_near(actual, initial, "negative fixture position")
            check_near(estimate.point, actual, "negative native localization")
            require_stationary_home(arm)
            print(f"PASS native negative: localized outside source envelope; "
                  f"estimate={estimate.point}, fixture={actual}; arm remained home", flush=True)
            return
        source_yaw = estimate.yaw
        source = station_point(source_yaw)
        # Simulator truth is a veto only. The native estimate supplies A1.
        check_near(actual, source, "native source verification")
        print(f"Native source A1: {source_yaw:.6f} rad", flush=True)
        goals = motion_goals(source_yaw)
        arm.add_actions(goals)
    identifiers = {name: index for index, name in enumerate(goals, 1)}
    attachment = None
    carry_drift = []

    def observe():
        if attachment is not None:
            scene = poses()
            checked_part(scene, part_id, part_name)
            offset, rotation = relative_pose(scene, part_name)
            drift = math.dist(offset, attachment[0]), angle_between(rotation, attachment[1])
            if slot is not None and (drift[0] > POSE_TOLERANCE or drift[1] > math.radians(3)):
                raise RestartRequired("Sampled carry drift exceeded the hold tolerance; redeploy the cell")
            carry_drift.append(drift)

    def move(name):
        nonlocal start_deadline
        print(name, flush=True)
        if name == "source_approach" and start_deadline is not None:
            arm.move(identifiers[name], goals[name], observe, start_deadline=start_deadline)
            start_deadline = None
        else:
            arm.move(identifiers[name], goals[name], observe)
        if name != "home":
            yaw = source_yaw if name.startswith("source") else destination_yaw
            expected = (station_point(yaw, 0.524766, 0.896277) if name.endswith("approach")
                        else station_point(yaw, height=source[2] + PART_HALF_HEIGHT))
            if pallet is not None and name.startswith("destination"):
                expected = slot.approach if name.endswith("approach") else slot.contact
            center, direction = tip(poses()["tool0"])
            check_near(center, expected, f"{name} tool frame in Gazebo world")
            if direction[2] > -0.996:
                raise RuntimeError(f"{name} tool orientation is outside tolerance")

    def grasp():
        nonlocal attachment
        scene = poses()
        center, direction = tip(scene["tool0"])
        part = position(checked_part(scene, part_id, part_name))
        top = (part[0], part[1], part[2] + PART_HALF_HEIGHT)
        print(f"Vacuum on: distal face {center}, workpiece top {top}", flush=True)
        if math.dist(center, top) > POSE_TOLERANCE or direction[2] > -0.996:
            return False
        if pallet is None:
            marker.parent.mkdir(parents=True, exist_ok=True)
            record_state(marker, "pending", part_id)
            attach_joint(scene["kuka_rsi_hal_module"], retained is not None, ip)
        else:
            attach_joint(scene["kuka_rsi_hal_module"], False, ip, part_name, slot.topic)
        scene = poses()
        checked_part(scene, part_id, part_name)
        attachment = relative_pose(scene, part_name)
        return True

    def lift():
        move("source_approach")
        scene = poses()
        height = position(checked_part(scene, part_id, part_name))[2] - initial[2]
        print(f"Source approach tool frame: {tip(scene['tool0'])[0]}; part lift: {height:.4f} m", flush=True)
        if height < 0.075:
            raise RuntimeError("Grasp confirmation failed: workpiece did not lift")

    def release():
        nonlocal attachment
        check_near(position(checked_part(poses(), part_id, part_name)), destination, "placement before release")
        print(f"Carry samples={len(carry_drift)}, max tool-relative drift="
              f"{max(d[0] for d in carry_drift):.6f} m, "
              f"{math.degrees(max(d[1] for d in carry_drift)):.4f} degrees", flush=True)
        if pallet is None:
            joint_command("detached", "detach", ip)
            record_state(marker, "detached", part_id)
        else:
            joint_command("detached", "detach", ip, slot.topic)
        attachment = None

    settled_pose = None

    def verify():
        nonlocal settled_pose
        if pallet is not None:
            require_stationary_home(arm)
        final, rotation, separation = settled_placement(poses, destination,
                                                        destination_yaw - source_yaw, part_id, part_name)
        settled_pose = (final, rotation)
        print(f"PASS final part center {final} m, orientation {rotation}; "
              f"release verified after return home (tool separation {separation:.4f} m)", flush=True)

    if not sequence(lambda: move("source_approach"), lambda: move("source"), grasp,
                    lift, lambda: move("destination_approach"), lambda: move("destination"),
                    release, lambda: move("destination_approach"), lambda: move("home"), verify):
        move("source_approach")
        move("home")
        check_near(position(checked_part(poses(), part_id, part_name)), initial, "failed grasp must leave part in place")
        if pallet is not None:
            require_stationary_home(arm)
        raise FailedGrasp("Grasp unconfirmed; transfer skipped, arm returned home")

    return settled_pose


def settled_placement(sample, destination=DESTINATION, sweep=SWEEP, part_id=None, part_name=PART):
    expected_rotation = (0, 0, math.sin(-sweep / 2), math.cos(sweep / 2))
    baseline = None
    for index in range(5):
        if index:
            time.sleep(0.125)
        scene = sample()
        part = scene[PART] if part_id is None else checked_part(scene, part_id, part_name)
        final = position(part)
        rotation = quaternion(part)
        separation = math.dist(tip(scene["tool0"])[0], final)
        check_near(final, destination, "settled position in Gazebo world")
        if angle_between(rotation, expected_rotation) > math.radians(3):
            raise RuntimeError(f"Settled orientation differs from destination yaw: {rotation}")
        if separation < 0.075:
            raise RuntimeError("Settled box is too close to the tool")
        if baseline is None:
            baseline = final, rotation
        elif math.dist(final, baseline[0]) > 0.001 or angle_between(rotation, baseline[1]) > math.radians(0.5):
            raise RuntimeError("Box translation or rotation did not settle")
    return final, rotation, separation


@contextmanager
def icon_descriptor(core):
    with tempfile.TemporaryDirectory() as scratch:
        descriptor = str(Path(scratch) / "icon.protoset")
        core = core.resolve()
        run(str(core / "bazel-out/linux_x86_64-opt-exec/bin/external/protobuf+/protoc"),
            "-I", str(core / "intrinsic_apis"), "-I", str(core / "bazel-intrinsic-core/external/googleapis+"),
            "-I", str(core / "bazel-intrinsic-core/external/protobuf+/src"),
            "--include_imports", "--descriptor_set_out=" + descriptor,
            str(core / "intrinsic_apis/intrinsic/icon/proto/v1/service.proto"),
            str(core / "intrinsic_apis/intrinsic/icon/actions/point_to_point_move.proto"))
        yield descriptor


def main(native=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--core", type=Path, default=Path.home() / "intrinsic-core")
    parser.add_argument("--grpcurl", default=str(Path.home() / "bin/grpcurl"))
    parser.add_argument("--miss", action="store_true", help="offset the part and expect no transfer")
    parser.add_argument("--cycles", type=int, default=1, help="number of nominal cycles in the same scene")
    parser.add_argument("--stations", type=Path, help="station angle configuration JSON")
    if native is not None:
        native.add_arguments(parser)
    args = parser.parse_args()
    if args.cycles < 1 or (args.miss and args.cycles != 1):
        parser.error("--cycles must be positive and --miss requires one cycle")
    angles = station_angles(args.stations)
    gazebo, icon = require_simulation()
    with icon_descriptor(args.core) as descriptor:
        marker = attempt_marker(gazebo)
        marker.parent.mkdir(parents=True, exist_ok=True)
        with marker.with_suffix(".lock").open("a") as lock, icon_endpoint(icon) as endpoint:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError("Another cycle runner controls this scene") from exc
            if marker.with_suffix(".pallet.json").exists():
                raise RestartRequired("M4 checkpoint exists; redeploy before running M3")
            for number in range(1, args.cycles + 1):
                if instance(ready_pod("rs-gazebo-simulator-0")) != instance(gazebo) or (
                        instance(ready_pod("rs-icon-0")) != instance(icon)):
                    raise RuntimeError("Gazebo or ICON restarted; refusing to continue this run")
                print(f"Cycle {number}/{args.cycles}, Gazebo {instance(gazebo)}", flush=True)
                with Arm(args.grpcurl, descriptor, endpoint) as arm:
                    try:
                        perceive = None
                        if native is not None:
                            def perceive():
                                return native.select_source(args, arm, gazebo, icon, angles[1])
                        cycle(arm, args.miss, marker, gazebo["status"]["podIP"], *angles,
                              perceive_source=perceive,
                              fixture_yaw=args.fixture_yaw if native is not None else None)
                    except (RuntimeError, ValueError, OSError, KeyError, subprocess.SubprocessError) as exc:
                        if marker.exists() and marker.read_text().startswith("pending ") and (
                                "restart required" not in str(exc)):
                            raise RuntimeError(f"{exc}; restart required before retrying this scene") from exc
                        raise
            if instance(ready_pod("rs-gazebo-simulator-0")) != instance(gazebo):
                raise RuntimeError("Gazebo restarted before final verification")



def interrupt(_signal, _frame):
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupt)
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit("Interrupted cycle: stopped; rerun only through simulator state and home checks")
    except UnreachableStation as exc:
        raise SystemExit(f"Unreachable station: {exc}") from exc
    except FailedGrasp as exc:
        raise SystemExit(f"Failed grasp: {exc}") from exc
    except RestartRequired as exc:
        raise SystemExit(f"Recovery blocked: {exc}") from exc
    except (RuntimeError, ValueError, OSError, KeyError, subprocess.SubprocessError) as exc:
        raise SystemExit(f"Pick-and-place failed: {exc}") from exc
