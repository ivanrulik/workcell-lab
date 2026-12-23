"""Offline regressions for M2 safety gates and settled placement."""

import math
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

import run as m2


def pose(xyz, yaw=0):
    return {
        "position": dict(zip("xyz", xyz)),
        "orientation": {"z": math.sin(yaw / 2), "w": math.cos(yaw / 2)},
    }


class VerificationTests(unittest.TestCase):
    @patch.object(m2.time, "sleep")
    def test_last_sample_rejects_rotation_without_translation(self, _sleep):
        box = pose(m2.DESTINATION, -m2.SWEEP)
        good = {m2.PART: box, "tool0": pose((0, 0, 0))}
        bad = dict(good, **{m2.PART: pose(m2.DESTINATION)})
        with self.assertRaisesRegex(RuntimeError, "Settled orientation"):
            m2.settled_placement(Mock(side_effect=[good] * 4 + [bad]))

    @patch.object(m2.time, "sleep")
    def test_angular_drift_even_inside_pose_tolerance(self, _sleep):
        good = {m2.PART: pose(m2.DESTINATION, -m2.SWEEP), "tool0": pose((0, 0, 0))}
        drift = dict(good, **{m2.PART: pose(m2.DESTINATION, -m2.SWEEP + math.radians(1))})
        with self.assertRaisesRegex(RuntimeError, "did not settle"):
            m2.settled_placement(Mock(side_effect=[good, drift]))

    def test_rejects_incomplete_and_nonfinite_joints(self):
        for values in ([0], [0] * 5 + [float("nan")], [0] * 5 + [float("inf")]):
            sample = {"partStatus": {"arm": {"jointStates": [
                {"positionSensed": value} for value in values
            ]}}}
            with self.subTest(values=values), self.assertRaises(RuntimeError):
                m2.Arm.joints(sample)

    def test_rejects_missing_and_nonfinite_pose(self):
        with self.assertRaises(KeyError):
            m2.position({})
        with self.assertRaises(RuntimeError):
            m2.position({"position": {"x": float("inf")}})
        with self.assertRaises(RuntimeError):
            m2.quaternion({"orientation": {}})

    def test_missing_joint_event_requires_restart(self):
        for state in ("attached", "detached"):
            listener = Mock()
            listener.communicate.side_effect = [subprocess.TimeoutExpired("gz", 8), ("", None)]
            listener.poll.return_value = None
            command = Mock()
            with self.subTest(state=state), patch.object(m2.subprocess, "Popen", return_value=listener),                     patch.object(m2, "run", side_effect=["No subscribers", "Subscribers ["]):
                with self.assertRaisesRegex(RuntimeError, "restart required before further motion"):
                    m2.joint_state(state, command)
                command.assert_called_once()
                listener.terminate.assert_called_once()

    def test_ambiguous_attach_prevents_lift_and_retreat(self):
        arm = Mock()
        tool = pose((m2.SOURCE[0], m2.SOURCE[1], m2.SOURCE[2] + 0.1205))
        tool["orientation"] = {"y": 1}
        scene = {"tool0": tool, m2.PART: pose(m2.SOURCE), "kuka_rsi_hal_module": {"id": 4}}
        with tempfile.TemporaryDirectory() as scratch, patch.object(m2, "run", return_value=""), \
                patch.object(m2, "spawn_part"), patch.object(m2, "poses", return_value=scene), \
                patch.object(m2, "attach_joint", side_effect=RuntimeError("restart required")):
            marker = Path(scratch) / "marker"
            with self.assertRaisesRegex(RuntimeError, "restart required"):
                m2.cycle(arm, False, marker)
            self.assertTrue(marker.exists())
            self.assertEqual([call.args[0] for call in arm.move.call_args_list], [1, 2])

    def test_marker_blocks_retry_even_without_topic_discovery(self):
        arm = Mock()
        with tempfile.TemporaryDirectory() as scratch, patch.object(m2, "run", return_value=""):
            marker = Path(scratch) / "marker"
            marker.touch()
            with self.assertRaisesRegex(RuntimeError, "restart"):
                m2.cycle(arm, False, marker)
        arm.add_actions.assert_not_called()
        arm.move.assert_not_called()

    @patch.object(m2, "run", return_value=m2.JOINT_TOPIC + "/state\n")
    def test_reuse_requires_confirmed_detach_and_same_part(self, _run):
        with tempfile.TemporaryDirectory() as scratch:
            marker = Path(scratch) / "marker"
            marker.write_text("unknown\n")
            with self.assertRaisesRegex(RuntimeError, "state unknown"):
                m2.reusable_part(marker)
            marker.write_text("detached 42\n")
            with patch.object(m2, "poses", return_value={m2.PART: {"id": 43}}):
                with self.assertRaisesRegex(RuntimeError, "identity changed"):
                    m2.reusable_part(marker)
            with patch.object(m2, "poses", return_value={m2.PART: {"id": 42}}):
                self.assertEqual(m2.reusable_part(marker), 42)

    @patch.object(m2, "joint_command")
    @patch.object(m2, "service")
    def test_reattach_publishes_without_reinstalling_plugin(self, service, joint_command):
        m2.attach_joint({"id": 4}, reuse=True)
        joint_command.assert_called_once_with("attached", "attach")
        service.assert_not_called()

    @patch.object(m2, "run", return_value='{"pose":[{"name":"old"}]}\n{"pose":[{"name":"latest"}]}\n')
    def test_pose_reader_uses_latest_complete_snapshot(self, _run):
        self.assertEqual(m2.poses(), {"latest": {"name": "latest"}})

    @patch.object(m2, "run", return_value='{"clusters":[{"cluster":{"server":"https://wrong:6443"}}]}')
    def test_wrong_api_is_rejected_before_pod_inspection(self, run):
        with self.assertRaisesRegex(RuntimeError, "local k3s API"):
            m2.require_simulation()
        run.assert_called_once()


if __name__ == "__main__":
    unittest.main()
