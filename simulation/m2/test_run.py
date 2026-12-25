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


def home_status(stamp, velocity=0.0, first_position=0.0):
    return {"partStatus": {"arm": {
        "timestampNs": str(stamp),
        "operationalStatus": {"state": "ENABLED"},
        "jointStates": [{"positionSensed": position, "velocitySensed": velocity if i == 0 else 0.0}
                        for i, position in enumerate([first_position, *m2.HOME_JOINTS[1:]])],
    }}}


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
            with (
                self.subTest(state=state),
                patch.object(m2.subprocess, "Popen", return_value=listener),
                patch.object(m2.select, "select", return_value=([], [], [])),
                patch.object(m2, "topic_endpoints", side_effect=[
                    ({"tcp://10.0.0.1:42"}, set()), (set(), {"tcp://10.0.0.1:42"}),
                    ({"tcp://10.0.0.1:42"}, {"local"}),
                ]),
            ):
                with self.assertRaisesRegex(RuntimeError, "restart required before further motion"):
                    m2.joint_state(state, command, "10.0.0.1", "/command")
                command.assert_called_once()
                listener.terminate.assert_called_once()

    def test_precommand_event_or_dead_listener_prevents_command(self):
        for exited in (True, False):
            listener = Mock()
            listener.poll.return_value = 0 if exited else None
            command = Mock()
            with (
                self.subTest(exited=exited),
                patch.object(m2.subprocess, "Popen", return_value=listener),
                patch.object(m2.select, "select", return_value=([listener.stdout], [], [])),
                patch.object(m2, "topic_endpoints", side_effect=[
                    ({"tcp://10.0.0.1:42"}, set()), (set(), {"tcp://10.0.0.1:42"}),
                    ({"tcp://10.0.0.1:42"}, {"local"}),
                ]),
            ):
                with self.assertRaisesRegex(RuntimeError, "before command"):
                    m2.joint_state("attached", command, "10.0.0.1", "/attach")
                command.assert_not_called()

    def test_mismatched_joint_endpoints_prevent_command(self):
        local = {"tcp://10.0.0.1:42"}
        foreign = {"tcp://10.0.0.2:42"}
        for snapshots in ([(foreign, set()), (set(), local)], [(local, set()), (set(), foreign)]):
            command = Mock()
            with patch.object(m2, "topic_endpoints", side_effect=snapshots):
                with self.assertRaisesRegex(RuntimeError, "Unexpected Gazebo endpoints"):
                    m2.joint_state("attached", command, "10.0.0.1", "/attach")
            command.assert_not_called()

    def test_confirmation_is_rejected_if_provider_changes(self):
        own = {"tcp://10.0.0.1:42"}
        foreign = {"tcp://10.0.0.2:42"}
        listener = Mock(returncode=0)
        listener.poll.side_effect = [None, 0]
        listener.communicate.return_value = ('{"data":"detached"}', None)
        command = Mock()
        with (
            patch.object(m2.subprocess, "Popen", return_value=listener),
            patch.object(m2.select, "select", return_value=([], [], [])),
            patch.object(m2, "topic_endpoints", side_effect=[
                (own, set()), (set(), own), (own, {"local"}), (foreign, set()),
            ]),
        ):
            with self.assertRaisesRegex(RuntimeError, "restart required"):
                m2.joint_state("detached", command, "10.0.0.1", "/detach")
        command.assert_called_once()

    def test_replaced_box_is_rejected_before_pose_write(self):
        initial = {m2.PART: {"id": 42}, "m2_source_support": pose((*m2.SOURCE[:2], m2.SOURCE[2] - 0.04)),
                 "m2_destination_support": pose((*m2.DESTINATION[:2], m2.DESTINATION[2] - 0.04))}
        replacement = dict(initial, **{m2.PART: {"id": 43}})
        with patch.object(m2, "poses", side_effect=[initial, replacement]), patch.object(m2, "service") as write:
            with self.assertRaisesRegex(RuntimeError, "identity changed"):
                m2.spawn_part(m2.SOURCE, 42)
            write.assert_not_called()

    def test_reset_addresses_box_only_by_id(self):
        box = pose(m2.SOURCE)
        box["id"] = 42
        scene = {m2.PART: box, "m2_source_support": pose((*m2.SOURCE[:2], m2.SOURCE[2] - 0.04)),
                 "m2_destination_support": pose((*m2.DESTINATION[:2], m2.DESTINATION[2] - 0.04))}
        with patch.object(m2, "poses", return_value=scene), patch.object(m2, "service") as write:
            self.assertEqual(m2.spawn_part(m2.SOURCE, 42), 42)
        self.assertEqual(write.call_args.args[:2], ("set_pose", "Pose"))
        self.assertTrue(write.call_args.args[2].startswith("id: 42 "))
        self.assertNotIn("name:", write.call_args.args[2])

    def test_ambiguous_attach_prevents_lift_and_retreat(self):
        arm = Mock()
        arm.rpc.side_effect = [home_status(stamp) for stamp in (1, 2, 3)]
        tool = pose((m2.SOURCE[0], m2.SOURCE[1], m2.SOURCE[2] + 0.1205))
        tool["orientation"] = {"y": 1}
        scene = {"tool0": tool, m2.PART: dict(pose(m2.SOURCE), id=42), "kuka_rsi_hal_module": {"id": 4}}
        with tempfile.TemporaryDirectory() as scratch, patch.object(m2, "run", return_value=""), \
                patch.object(m2, "spawn_part", return_value=42), patch.object(m2, "poses", return_value=scene), \
                patch.object(m2, "tip", side_effect=[
                    ((0.524766, 0, 0.896277), (0, 0, -1)),
                    ((0.54, 0, 0.7945), (0, 0, -1)),
                    ((0.54, 0, 0.7945), (0, 0, -1)),
                ]), \
                patch.object(m2, "attach_joint", side_effect=RuntimeError("restart required")):
            marker = Path(scratch) / "marker"
            with self.assertRaisesRegex(RuntimeError, "restart required"):
                m2.cycle(arm, False, marker, "10.0.0.1")
            self.assertTrue(marker.exists())
            self.assertEqual([call.args[0] for call in arm.move.call_args_list], [1, 2])

    def test_marker_blocks_retry_even_without_topic_discovery(self):
        arm = Mock()
        with tempfile.TemporaryDirectory() as scratch, patch.object(m2, "run", return_value=""):
            marker = Path(scratch) / "marker"
            marker.touch()
            with self.assertRaisesRegex(RuntimeError, "restart"):
                m2.cycle(arm, False, marker, "10.0.0.1")
        arm.add_actions.assert_not_called()
        arm.move.assert_not_called()

    @patch.object(m2, "run", return_value=m2.JOINT_TOPIC + "/state\n")
    @patch.object(m2, "topic_endpoints", return_value=({"tcp://10.0.0.1:42"}, set()))
    def test_reuse_requires_confirmed_detach_and_same_part(self, _topic, _run):
        with tempfile.TemporaryDirectory() as scratch:
            marker = Path(scratch) / "marker"
            marker.write_text("unknown\n")
            with self.assertRaisesRegex(RuntimeError, "state unknown"):
                m2.reusable_part(marker, "10.0.0.1")
            marker.write_text("detached 42\n")
            with patch.object(m2, "poses", return_value={m2.PART: {"id": 43}}):
                with self.assertRaisesRegex(RuntimeError, "identity changed"):
                    m2.reusable_part(marker, "10.0.0.1")
            with patch.object(m2, "poses", return_value={m2.PART: {"id": 42}}):
                self.assertEqual(m2.reusable_part(marker, "10.0.0.1"), 42)

    def test_station_config_rejects_outside_envelope(self):
        with tempfile.TemporaryDirectory() as scratch:
            config = Path(scratch) / "stations.json"
            config.write_text('{"source_a1_rad": -0.08, "destination_a1_rad": 0.70}')
            self.assertEqual(m2.station_angles(config), (-0.08, 0.70))
            config.write_text('{"source_a1_rad": 0.10, "destination_a1_rad": 0.50}')
            with self.assertRaises(m2.UnreachableStation):
                m2.station_angles(config)
            config.write_text('{"source_a1_rad": NaN, "destination_a1_rad": 0.70}')
            with self.assertRaisesRegex(ValueError, "finite"):
                m2.station_angles(config)

    def test_station_layout_mismatch_cannot_reset_the_box(self):
        box = dict(pose(m2.SOURCE), id=42)
        wrong_support = pose((0.25, 0.0, 0.5))
        with patch.object(m2, "poses", return_value={m2.PART: box, "m2_source_support": wrong_support}), \
                patch.object(m2, "service") as service:
            with self.assertRaisesRegex(m2.RestartRequired, "Station layout"):
                m2.spawn_part(m2.SOURCE, 42)
        service.assert_not_called()

    def test_pending_joint_reconciles_provider_and_id_but_refuses_motion(self):
        own = {"tcp://10.0.0.1:42"}
        arm = Mock()
        with tempfile.TemporaryDirectory() as scratch:
            marker = Path(scratch) / "marker"
            m2.record_state(marker, "pending", 42)
            with patch.object(m2, "run", return_value=m2.JOINT_TOPIC + "/state\n"), \
                    patch.object(m2, "topic_endpoints", return_value=(own, set())) as endpoints, \
                    patch.object(m2, "poses", return_value={m2.PART: {"id": 42}}), \
                    patch.object(m2, "spawn_part") as reset:
                with self.assertRaisesRegex(m2.RestartRequired, "joint state unknown"):
                    m2.cycle(arm, False, marker, "10.0.0.1")
            endpoints.assert_called_once()
            reset.assert_not_called()
            arm.move.assert_not_called()

    def test_detached_cycle_requires_verified_home_before_reset(self):
        arm = Mock()
        arm.rpc.return_value = home_status(1, first_position=0.5)
        with patch.object(m2, "reusable_part", return_value=42), patch.object(m2, "spawn_part") as reset:
            with self.assertRaisesRegex(m2.RestartRequired, "home not verified"):
                m2.cycle(arm, False, Path("unused"), "10.0.0.1")
        reset.assert_not_called()
        arm.move.assert_not_called()

    @patch.object(m2.time, "sleep")
    def test_moving_home_blocks_registration_and_reset_then_stationary_retry_passes(self, _sleep):
        arm = Mock()
        arm.joints.side_effect = m2.Arm.joints
        arm.rpc.side_effect = [home_status(1, 0.02), *(home_status(i) for i in (2, 3, 4))]
        with patch.object(m2, "reusable_part", return_value=42), \
                patch.object(m2, "spawn_part", return_value=42) as reset, \
                patch.object(m2, "sequence", return_value=True):
            with self.assertRaisesRegex(m2.RestartRequired, "arm is moving"):
                m2.cycle(arm, False, Path("unused"), "10.0.0.1")
            arm.add_actions.assert_not_called()
            reset.assert_not_called()
            m2.cycle(arm, False, Path("unused"), "10.0.0.1")
        arm.add_actions.assert_called_once()
        reset.assert_called_once()
        arm.move.assert_not_called()

    @patch.object(m2.time, "sleep")
    def test_home_rejects_stale_or_incomplete_velocity_telemetry(self, _sleep):
        incomplete = home_status(2)
        del incomplete["partStatus"]["arm"]["jointStates"][5]["velocitySensed"]
        for bad in (home_status(1), home_status(2, float("nan")), incomplete):
            arm = Mock()
            arm.rpc.side_effect = [home_status(1), bad]
            with self.subTest(bad=bad), self.assertRaisesRegex(m2.RestartRequired, "home not verified"):
                m2.require_stationary_home(arm)

    @patch.object(m2.time, "sleep")
    def test_home_rejects_position_motion_when_velocity_is_reported_as_zero(self, _sleep):
        arm = Mock()
        arm.rpc.side_effect = [home_status(1), home_status(80_000_001, first_position=0.0002)]
        with self.assertRaisesRegex(m2.RestartRequired, "arm is moving"):
            m2.require_stationary_home(arm)

    def test_first_grasp_installs_detached_before_explicit_attach(self):
        provider = {"tcp://10.0.0.1:42"}
        with (
            patch.object(m2, "service") as service,
            patch.object(m2, "joint_endpoints", create=True,
                         side_effect=[(set(), set()), (provider, provider)]) as endpoints,
            patch.object(m2, "joint_state",
                         side_effect=lambda _expected, command, _ip: command()),
            patch.object(m2, "joint_command") as joint_command,
        ):
            calls = Mock()
            calls.attach_mock(endpoints, "endpoints")
            calls.attach_mock(service, "service")
            calls.attach_mock(joint_command, "command")
            m2.attach_joint({"id": 4}, reuse=False, ip="10.0.0.1")
        self.assertEqual([entry[0] for entry in calls.mock_calls],
                         ["endpoints", "service", "endpoints", "command"])
        spec = service.call_args.args[2]
        self.assertIn("WorkcellDetachableJoint", spec)
        self.assertIn("<initial_attach>false</initial_attach>", spec)
        joint_command.assert_called_once_with("attached", "attach", "10.0.0.1")

    def test_first_grasp_discovery_failure_never_sends_attach(self):
        with (
            patch.object(m2, "service") as service,
            patch.object(m2, "joint_endpoints",
                         side_effect=[(set(), set()), RuntimeError("foreign provider")]),
            patch.object(m2, "joint_command") as joint_command,
        ):
            with self.assertRaisesRegex(RuntimeError, "restart required"):
                m2.attach_joint({"id": 4}, reuse=False, ip="10.0.0.1")
        service.assert_called_once()
        joint_command.assert_not_called()

    @patch.object(m2, "joint_command")
    @patch.object(m2, "service")
    def test_reattach_publishes_without_reinstalling_plugin(self, service, joint_command):
        m2.attach_joint({"id": 4}, reuse=True, ip="10.0.0.1")
        joint_command.assert_called_once_with("attached", "attach", "10.0.0.1")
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
