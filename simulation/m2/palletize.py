#!/usr/bin/env python3
"""Fill a small tray in the verified Intrinsic-managed Gazebo cell."""

import argparse
from dataclasses import dataclass
import fcntl
import json
import math
from pathlib import Path
import signal
import subprocess
import time

import run as cell

PREFIX = "m4_part_"
TOPIC = "/workcell_lab/m4/"
SOURCE_SUPPORT = "m4_source_support"
TRAY = "m4_tray"
CHECKPOINT_VERSION = 2
SETTLED_POSITION_TOLERANCE = 0.001
SETTLED_ANGLE_TOLERANCE = math.radians(0.5)


def downward_joints(x, y, z):
    # KR10 R1100-2 base xacro: A2 offset, upper arm, and A3-to-A5 vector.
    # For A4=A6=0 and a downwards tool, A5 closes the pitch sum to pi/2.
    upper = 0.560
    forearm = math.hypot(0.515, 0.025)
    offset = math.atan2(0.025, 0.515)
    radial = math.hypot(x, y) - 0.025
    down = 0.400 - 0.090 - cell.TOOL_OFFSET - z
    cosine = (radial**2 + down**2 - upper**2 - forearm**2) / (2 * upper * forearm)
    if not -1 < cosine < 1:
        raise cell.UnreachableStation("Tray waypoint is outside the planar IK reach")
    elbow = math.acos(cosine)
    a2 = math.atan2(down, radial) - math.atan2(forearm * math.sin(elbow),
                                               upper + forearm * cosine)
    a3 = elbow + offset
    return [math.atan2(-y, x), a2, a3, 0.0, math.pi / 2 - a2 - a3, 0.0]


@dataclass(frozen=True)
class Slot:
    key: str
    center: tuple

    @property
    def yaw(self):
        return math.atan2(-self.center[1], self.center[0])

    @property
    def contact(self):
        x, y, z = self.center
        return x, y, z + cell.PART_HALF_HEIGHT

    @property
    def approach(self):
        x, y, z = self.contact
        return x, y, z + 0.102

    @property
    def contact_joints(self):
        return downward_joints(*self.contact)

    @property
    def approach_joints(self):
        return downward_joints(*self.approach)

    @property
    def name(self):
        return PREFIX + self.key

    @property
    def topic(self):
        return TOPIC + self.key


def slots_from_config(config):
    if not isinstance(config, dict) or set(config) != {"rows", "columns", "origin_xy_m", "pitch_xy_m"}:
        raise ValueError("Tray requires rows, columns, origin_xy_m and pitch_xy_m")
    rows, columns = config["rows"], config["columns"]
    if any(type(size) is not int or not 1 <= size <= 2 for size in (rows, columns)):
        raise ValueError("Tray supports one or two rows and columns")
    origin, pitch = config["origin_xy_m"], config["pitch_xy_m"]
    for pair in (origin, pitch):
        if not isinstance(pair, list) or len(pair) != 2 or not all(
                type(v) in (int, float) for v in pair):
            raise ValueError("Tray origin and pitch require two numbers each")
    if not (0.32 <= origin[0] <= 0.55 and -0.50 <= origin[1] <= -0.28):
        raise ValueError("Tray origin is outside the configured cell bounds")
    if any(not 0.125 <= value <= 0.17 for value in pitch):
        raise ValueError("Tray pitch must be between 0.125 and 0.17 m")
    slots = {}
    for row in range(rows):
        for column in range(columns):
            x, y = origin[0] + column * pitch[0], origin[1] - row * pitch[1]
            if not (0.32 <= x <= 0.55 and -0.50 <= y <= -0.28):
                raise ValueError("Tray slot center is outside the configured cell bounds")
            key = f"r{row + 1}c{column + 1}"
            slots[key] = Slot(key, (x, y, cell.SOURCE[2]))
    return slots


def support_geometry(slots):
    xs, ys, _ = zip(*(slot.center for slot in slots.values()))
    z = cell.SOURCE[2] - 0.04
    return {
        SOURCE_SUPPORT: ((cell.SOURCE[0], cell.SOURCE[1], z), (0.14, 0.32, 0.04)),
        TRAY: (((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, z),
               (max(xs) - min(xs) + 0.13, max(ys) - min(ys) + 0.13, 0.04)),
    }


def wait_for(read, message):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        if result := read():
            return result
    raise cell.RestartRequired(message)


def support_ok(pose, center):
    return (math.dist(cell.position(pose), center) <= 0.002
            and cell.angle_between(cell.quaternion(pose), (0, 0, 0, 1)) <= 0.01)


class TrayState:
    def __init__(self, path, slots, ip, icon_identity):
        self.path, self.slots, self.ip = path, slots, ip
        self.supports = support_geometry(slots)
        self.layout = {key: list(slot.center) for key, slot in slots.items()}
        self.icon = list(icon_identity)
        self.placed = {}
        self.missed = None
        self.support_ids = {}
        if path.exists():
            self.load(json.loads(path.read_text()))
        self.verify()

    def load(self, saved):
        if saved.get("version") != CHECKPOINT_VERSION:
            raise cell.RestartRequired("Tray checkpoint has no supported committed pose baseline; redeploy the cell")
        if (saved["layout"] != self.layout or saved["icon"] != self.icon or saved["pending"] is not None):
            raise cell.RestartRequired("Tray layout, ICON instance or pending cycle requires redeployment")
        self.placed, self.missed, self.support_ids = saved["placed"], saved["missed"], saved["supports"]
        if (set(self.support_ids) != set(self.supports)
                or not set(self.placed) <= self.slots.keys()):
            raise cell.RestartRequired("Invalid tray checkpoint")
        if self.missed is not None:
            key, _ = self.missed
            if key not in self.slots or key in self.placed:
                raise cell.RestartRequired("Invalid missed workpiece checkpoint")
        for placement in self.placed.values():
            position, rotation = placement["position"], placement["rotation"]
            if (len(position) != 3 or len(rotation) != 4
                    or not all(type(value) in (int, float) and -2 <= value <= 2
                               for value in (*position, *rotation))
                    or not math.isclose(math.hypot(*rotation), 1.0, abs_tol=1e-6)):
                raise cell.RestartRequired("Invalid committed workpiece pose")
        ids = [*(placement["id"] for placement in self.placed.values()), *self.support_ids.values()]
        if self.missed is not None:
            ids.append(self.missed[1])
        if any(type(entity) is not int or entity <= 0 for entity in ids) or len(ids) != len(set(ids)):
            raise cell.RestartRequired("Invalid or duplicate checkpoint entity ID")

    def save(self, pending=None):
        cell.write_checkpoint(self.path, json.dumps({
            "version": CHECKPOINT_VERSION, "layout": self.layout, "icon": self.icon, "placed": self.placed,
            "missed": self.missed, "supports": self.support_ids, "pending": pending,
        }) + "\n")

    def verify(self):
        topics = set(cell.run("gz", "topic", "-l", env=cell.GAZEBO).splitlines())
        expected_topics = {self.slots[key].topic + "/" + suffix
                           for key in self.placed for suffix in ("attach", "detach", "state")}
        if ({topic for topic in topics if topic.startswith(TOPIC)} != expected_topics
                or any(topic.startswith(cell.JOINT_TOPIC + "/") for topic in topics)):
            raise cell.RestartRequired("Unexpected joint topics; redeploy the cell")
        for key in self.placed:
            topic = self.slots[key].topic
            for command in ("attach", "detach"):
                command_topic = topic + "/" + command
                publishers, subscribers = cell.joint_endpoints(self.ip, command_topic)
                cell.require_provider(publishers, self.ip, topic + "/state")
                cell.require_provider(subscribers, self.ip, command_topic)
        expected_names = set(self.support_ids) | {self.slots[key].name for key in self.placed}
        if self.missed is not None:
            expected_names.add(self.slots[self.missed[0]].name)
        # Sample the tray repeatedly to detect shifted or unsettled earlier placements.
        baseline = {}
        scene = None
        for index in range(5 if self.placed else 1):
            if index:
                time.sleep(0.125)
            scene = cell.poses()
            actual = {name for name in scene if name.startswith(("m2_", "m4_"))}
            if actual != expected_names:
                raise cell.RestartRequired("Unexpected or missing pallet entities; redeploy the cell")
            for name, entity in self.support_ids.items():
                if scene[name]["id"] != entity or not support_ok(scene[name], self.supports[name][0]):
                    raise cell.RestartRequired("Pallet support changed; redeploy the cell")
            for key, placement in self.placed.items():
                slot = self.slots[key]
                pose = cell.checked_part(scene, placement["id"], slot.name)
                position, rotation = cell.position(pose), cell.quaternion(pose)
                expected = (0, 0, math.sin(-slot.yaw / 2), math.cos(slot.yaw / 2))
                if (math.dist(position, slot.center) > cell.POSE_TOLERANCE
                        or cell.angle_between(rotation, expected) > math.radians(3)):
                    raise cell.RestartRequired(f"Placed workpiece left verified slot {key}")
                if (math.dist(position, placement["position"]) > SETTLED_POSITION_TOLERANCE
                        or cell.angle_between(rotation, placement["rotation"]) > SETTLED_ANGLE_TOLERANCE):
                    raise cell.RestartRequired(f"Placed workpiece drifted from committed pose in slot {key}")
                first_position, first_rotation = baseline.setdefault(key, (position, rotation))
                if (math.dist(position, first_position) > SETTLED_POSITION_TOLERANCE
                        or cell.angle_between(rotation, first_rotation) > SETTLED_ANGLE_TOLERANCE):
                    raise cell.RestartRequired(f"Placed workpiece is moving in slot {key}")
            if self.missed is not None:
                key, entity = self.missed
                pose = cell.checked_part(scene, entity, self.slots[key].name)
                point = (cell.SOURCE[0], cell.SOURCE[1] + 0.100, cell.SOURCE[2])
                if not support_ok(pose, point):
                    raise cell.RestartRequired("Missed workpiece changed at the source")
        return scene

    def select(self, requested):
        if requested is not None and requested in self.placed:
            raise ValueError(f"Slot {requested} is occupied")
        if self.missed is not None:
            key, _ = self.missed
            if requested is not None and requested != key:
                raise ValueError(f"Retry missed slot {key} before selecting another slot")
            return self.slots[key]
        if requested is not None:
            return self.slots[requested]
        return next((slot for key, slot in self.slots.items() if key not in self.placed), None)


class Transfer:
    """Prepares a unique workpiece after the shared cycle verifies stationary home."""

    def __init__(self, tray, slot):
        self.tray, self.slot, self.part_id = tray, slot, None

    def replenish(self, point):
        tray, slot = self.tray, self.slot
        tray.verify()
        tray.save(pending=slot.key)
        if not tray.support_ids:
            for name, (center, size) in tray.supports.items():
                geometry = f"<geometry><box><size>{' '.join(map(str, size))}</size></box></geometry>"
                cell.create_model(f'<sdf version="1.9"><model name="{name}"><static>true</static>'
                                  f'<link name="support"><collision name="top">{geometry}</collision>'
                                  f'<visual name="top">{geometry}</visual></link></model></sdf>', center)
            for name, (center, _) in tray.supports.items():
                def read_support():
                    pose = cell.poses().get(name)
                    return pose if pose and support_ok(pose, center) else None
                tray.support_ids[name] = wait_for(read_support, f"Could not verify support {name}")["id"]
        x, y, z = point
        existing = tray.missed[1] if tray.missed is not None else None
        if existing is None:
            sdf = Path(__file__).with_name("workpiece.sdf").read_text()
            cell.create_model(sdf.replace(f'name="{cell.PART}"', f'name="{slot.name}"', 1), (x, y, z + 0.001))
        else:
            cell.checked_part(cell.poses(), existing, slot.name)
            cell.service("set_pose", "Pose", f'id: {existing} position {{x: {x} y: {y} z: {z + 0.001}}} '
                         'orientation {w: 1}')

        def read_source():
            scene = cell.poses()
            part = scene.get(slot.name) if existing is None else cell.checked_part(scene, existing, slot.name)
            return part if part and support_ok(part, point) else None

        part = wait_for(read_source, "Could not verify replenished source")
        self.part_id = part["id"]
        print(f"Source replenished: {slot.name} entity {self.part_id} at {cell.position(part)}", flush=True)
        return self.part_id


def execute(args, slots):
    gazebo, icon = cell.require_simulation()
    ip = gazebo["status"]["podIP"]
    marker = cell.attempt_marker(gazebo)
    marker.parent.mkdir(parents=True, exist_ok=True)
    with marker.with_suffix(".lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("Another runner controls this simulator") from exc
        if marker.exists():
            raise cell.RestartRequired("M3 checkpoint exists; redeploy before palletizing")
        state = TrayState(marker.with_suffix(".pallet.json"), slots, ip, cell.instance(icon))
        check_instances(gazebo, icon)
        for key, placement in state.placed.items():
            print(f"Occupied {key}: {slots[key].name} entity {placement['id']}", flush=True)
        slot = state.select(args.slot)
        if args.status or slot is None:
            print(f"Verified occupancy: {len(state.placed)}/{len(slots)}", flush=True)
            return
        with cell.icon_descriptor(args.core) as descriptor, cell.icon_endpoint(icon) as endpoint:
            while slot is not None:
                transfer = Transfer(state, slot)
                check_instances(gazebo, icon)
                print(f"Filling {slot.key} at {slot.center}", flush=True)
                try:
                    with cell.Arm(args.grpcurl, descriptor, endpoint) as arm:
                        position, rotation = cell.cycle(arm, args.miss, marker, ip, pallet=transfer)
                except cell.FailedGrasp:
                    state.missed = (slot.key, transfer.part_id)
                    check_instances(gazebo, icon)
                    state.verify()
                    state.save()
                    raise
                state.missed = None
                state.placed[slot.key] = {"id": transfer.part_id, "position": position, "rotation": rotation}
                check_instances(gazebo, icon)
                scene = state.verify()
                state.save()
                print(f"Occupied {slot.key}: {slot.name} entity {transfer.part_id} "
                      f"at {cell.position(scene[slot.name])}", flush=True)
                slot = None if args.slot is not None else state.select(None)
        print(f"Verified occupancy: {len(state.placed)}/{len(slots)}", flush=True)


def check_instances(gazebo, icon):
    for name, previous in (("rs-gazebo-simulator-0", gazebo), ("rs-icon-0", icon)):
        if cell.instance(cell.ready_pod(name)) != cell.instance(previous):
            raise cell.RestartRequired("Managed simulator or ICON changed during palletizing")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--grid", type=Path, default=Path(__file__).with_name("tray.json"))
    parser.add_argument("--core", type=Path, default=Path.home() / "intrinsic-core")
    parser.add_argument("--grpcurl", default=str(Path.home() / "bin/grpcurl"))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--status", action="store_true")
    mode.add_argument("--slot")
    parser.add_argument("--miss", action="store_true")
    args = parser.parse_args()
    slots = slots_from_config(json.loads(args.grid.read_text()))
    if args.slot is not None and args.slot not in slots:
        parser.error(f"Unknown slot {args.slot}; choose {', '.join(slots)}")
    if args.miss and args.slot is None:
        parser.error("--miss requires --slot")
    execute(args, slots)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, cell.interrupt)
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit("Interrupted pallet cycle; pending checkpoint requires redeployment")
    except (RuntimeError, ValueError, OSError, KeyError, TypeError, subprocess.SubprocessError) as exc:
        raise SystemExit(f"Palletizing stopped: {exc}") from exc
