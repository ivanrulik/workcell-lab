import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import palletize as m4
import run as cell


def default_slots():
    return m4.slots_from_config(json.loads(Path(m4.__file__).with_name("tray.json").read_text()))


class PalletTests(unittest.TestCase):
    def test_grid_generates_distinct_cartesian_slots_and_downward_waypoints(self):
        slots = default_slots()
        self.assertEqual(list(slots), ["r1c1", "r1c2", "r2c1", "r2c2"])
        self.assertEqual(len({slot.center for slot in slots.values()}), 4)
        for slot in slots.values():
            for point, joints in ((slot.contact, slot.contact_joints), (slot.approach, slot.approach_joints)):
                a1, a2, a3, a4, a5, a6 = joints
                pitch = a2 + a3
                radius = 0.025 + 0.560 * math.cos(a2) + 0.515 * math.cos(pitch) + 0.025 * math.sin(pitch)
                z = (0.400 - 0.560 * math.sin(a2) - 0.515 * math.sin(pitch)
                     + 0.025 * math.cos(pitch) - 0.090 - cell.TOOL_OFFSET)
                self.assertLess(math.dist((radius * math.cos(a1), -radius * math.sin(a1), z), point), 1e-9)
                self.assertAlmostEqual(pitch + a5, math.pi / 2)
                self.assertEqual((a4, a6), (0.0, 0.0))

    def test_invalid_grid_is_rejected_before_using_simulator(self):
        config = {"rows": 2, "columns": 2, "origin_xy_m": [0.35, -0.31], "pitch_xy_m": [0.13, 0.13]}
        for change in ({"rows": True}, {"pitch_xy_m": [0.05, 0.05]},
                       {"origin_xy_m": [0.5, -0.31]}, {"origin_xy_m": [0.35, math.nan]}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                m4.slots_from_config(config | change)

    @patch.object(m4.TrayState, "verify")
    def test_checkpoint_restart_respects_occupied_and_missed_slots(self, _verify):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "pallet.json"
            slots = default_slots()
            tray = m4.TrayState(path, slots, "10.0.0.1", ("icon", "container"))
            tray.support_ids = {m4.TRAY: 50, m4.SOURCE_SUPPORT: 51}
            tray.placed = {"r1c1": 52}
            tray.missed = ("r1c2", 53)
            tray.save()
            resumed = m4.TrayState(path, slots, "10.0.0.1", ("icon", "container"))
            self.assertEqual(resumed.select(None).key, "r1c2")
            with self.assertRaisesRegex(ValueError, "occupied"):
                resumed.select("r1c1")
            with self.assertRaisesRegex(ValueError, "Retry missed slot"):
                resumed.select("r2c1")
            with self.assertRaises(cell.RestartRequired):
                m4.TrayState(path, slots, "10.0.0.1", ("icon", "restarted-container"))
            resumed.save(pending="r1c2")
            with self.assertRaises(cell.RestartRequired):
                m4.TrayState(path, slots, "10.0.0.1", ("icon", "container"))

    @patch.object(m4.TrayState, "verify")
    def test_interrupted_first_scene_write_leaves_pending_checkpoint(self, _verify):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "pallet.json"
            slots = default_slots()
            tray = m4.TrayState(path, slots, "10.0.0.1", ("icon", "container"))

            def interrupt_create(_sdf, _point):
                self.assertEqual(json.loads(path.read_text())["pending"], "r1c1")
                raise KeyboardInterrupt

            with patch.object(cell, "create_model", side_effect=interrupt_create):
                with self.assertRaises(KeyboardInterrupt):
                    m4.Transfer(tray, slots["r1c1"]).replenish(cell.SOURCE)
            with self.assertRaises(cell.RestartRequired):
                m4.TrayState(path, slots, "10.0.0.1", ("icon", "container"))

    @patch.object(cell.time, "sleep")
    @patch.object(cell, "joint_endpoints", return_value=({"tcp://10.0.0.1:1"}, {"tcp://10.0.0.1:2"}))
    @patch.object(cell, "run")
    @patch.object(cell, "poses")
    def test_occupancy_revalidates_live_workpiece_identity_and_pose(self, poses, run, _joint, _sleep):
        with tempfile.TemporaryDirectory() as tmp:
            slots = default_slots()
            poses.return_value = {}
            run.return_value = ""
            state = m4.TrayState(Path(tmp) / "pallet.json", slots, "10.0.0.1", ("icon", "container"))
            slot = slots["r1c1"]
            state.placed = {slot.key: 55}
            run.return_value = "\n".join(slot.topic + "/" + suffix for suffix in ("attach", "detach", "state"))
            pose = {"id": 55, "position": dict(zip("xyz", slot.center, strict=True)),
                    "orientation": {"z": math.sin(-slot.yaw / 2), "w": math.cos(slot.yaw / 2)}}
            poses.return_value = {slot.name: pose}
            state.verify()
            pose["position"]["x"] += 0.04
            with self.assertRaisesRegex(cell.RestartRequired, "left verified slot"):
                state.verify()
            pose["id"] = 100
            with self.assertRaisesRegex(RuntimeError, "identity changed"):
                state.verify()
