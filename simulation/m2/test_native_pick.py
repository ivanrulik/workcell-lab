"""Offline regressions for native pose validation and the motion gate."""

from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import native_pick as native
import run as cell


def pose(point, rotation=(0, 0, 0, 1)):
    return SimpleNamespace(
        position=SimpleNamespace(**dict(zip("xyz", point))),
        orientation=SimpleNamespace(**dict(zip("xyzw", rotation))),
        HasField=lambda _: True,
    )


class NativeTests(unittest.TestCase):
    def test_different_native_positions_change_source_goal(self):
        for yaw in (-0.06, 0.08):
            estimate = SimpleNamespace(root_t_target=pose(cell.station_point(yaw)))
            self.assertAlmostEqual(native.classify_source([estimate], cell.SWEEP).yaw, yaw)

    def test_invalid_estimates_are_refused(self):
        valid = SimpleNamespace(root_t_target=pose(cell.SOURCE))
        for estimates in ([], [valid, valid], *(
            [SimpleNamespace(root_t_target=pose(point, rotation))]
            for point, rotation in (
                ((float("nan"), 0, 0), (0, 0, 0, 1)),
                (cell.SOURCE, (0, 0, 0, 0)),
                (cell.SOURCE, (1, 0, 0, 0)),
            )
        )):
            with self.subTest(estimates=estimates), self.assertRaises((ValueError, cell.UnreachableStation)):
                native.classify_source(estimates, cell.SWEEP)

    def test_wrong_capture_key_and_camera_frame_are_refused(self):
        class ReturnedLocation:
            store = "capture_results"
            key = "current"

        capture = SimpleNamespace(
            capture_result_location=ReturnedLocation(),
            world_t_camera=pose((0, 0, 1)), HasField=lambda _: True,
        )
        location = SimpleNamespace(store="capture_results", key="current")
        calibration = {"position": [0, 0, 1], "orientation": [0, 0, 0, 1]}
        self.assertNotEqual(capture.capture_result_location, location)
        native.verify_capture(capture, location, calibration)
        for wrong_location in (SimpleNamespace(store="capture_results", key="stale"),
                               SimpleNamespace(store="wrong_store", key="current")):
            with self.assertRaises(ValueError):
                native.verify_capture(capture, wrong_location, calibration)
        with self.assertRaises(ValueError):
            native.verify_capture(capture, location, dict(calibration, position=[0, 0, 2]))

    def test_perception_error_prevents_action_registration_and_motion(self):
        arm = Mock()
        perceive = Mock(side_effect=ValueError("expired"))
        with (patch.object(cell, "require_stationary_home"), patch.object(cell, "reusable_part", return_value=None),
              patch.object(cell, "spawn_part", return_value=42), patch.object(cell, "attach_joint") as attach):
            with self.assertRaisesRegex(ValueError, "expired"):
                cell.cycle(arm, False, Path("unused"), "localhost", perceive_source=perceive)
        perceive.assert_called_once_with()
        arm.add_actions.assert_not_called()
        arm.move.assert_not_called()
        attach.assert_not_called()

    def test_expected_negative_checks_home_and_leaves_all_actions_unregistered(self):
        arm = Mock()
        scene = {cell.PART: {"id": 42, "position": dict(zip("xyz", (0.54, 0.1, 0.7745)))}}
        point = (0.54, 0.1, 0.7745)
        estimate = native.classify_source([SimpleNamespace(root_t_target=pose(point))], cell.SWEEP)
        self.assertTrue(estimate.outside_source)
        with (patch.object(cell, "require_stationary_home") as home,
              patch.object(cell, "reusable_part", return_value=None),
              patch.object(cell, "spawn_part", return_value=42),
              patch.object(cell, "poses", return_value=scene)):
            cell.cycle(arm, True, Path("unused"), "localhost", perceive_source=lambda: (estimate, 10.0))
        self.assertEqual(home.call_count, 2)
        arm.add_actions.assert_not_called()
        arm.move.assert_not_called()

    def test_off_envelope_estimate_must_match_negative_fixture(self):
        arm = Mock()
        scene = {cell.PART: {"id": 42, "position": dict(zip("xyz", (0.54, 0.1, 0.7745)))}}
        estimate = native.SourceEstimate(-0.2, (0.54, 0.15, 0.7745), True)
        with (patch.object(cell, "require_stationary_home"),
              patch.object(cell, "reusable_part", return_value=None),
              patch.object(cell, "spawn_part", return_value=42),
              patch.object(cell, "poses", return_value=scene)):
            with self.assertRaisesRegex(RuntimeError, "negative native localization"):
                cell.cycle(arm, True, Path("unused"), "localhost",
                           perceive_source=lambda: (estimate, 10.0))
        arm.add_actions.assert_not_called()
        arm.move.assert_not_called()

    def test_registration_delay_expires_perception_before_start_request(self):
        arm = Mock()
        arm.move.side_effect = lambda *args, **kwargs: cell.Arm.move(arm, *args, **kwargs)
        scene = {cell.PART: {"id": 42, "position": dict(zip("xyz", cell.SOURCE))}}
        estimate = native.SourceEstimate(0.0, cell.SOURCE, False)
        with (patch.object(cell, "require_stationary_home"),
              patch.object(cell, "reusable_part", return_value=None),
              patch.object(cell, "spawn_part", return_value=42),
              patch.object(cell, "poses", return_value=scene),
              patch.object(cell.time, "monotonic", return_value=5.0) as clock):
            def add_actions(_):
                clock.return_value = 11.0

            arm.add_actions.side_effect = add_actions
            with self.assertRaisesRegex(ValueError, "expired before first motion dispatch"):
                cell.cycle(arm, False, Path("unused"), "localhost",
                           perceive_source=lambda: (estimate, 10.0))
        arm.add_actions.assert_called_once()
        arm.request.assert_not_called()

    def test_native_deadline_only_applies_to_first_approach(self):
        arm = Mock()
        scene = {
            cell.PART: {"id": 42, "position": dict(zip("xyz", (0.54, 0.0, 0.87)))},
            "tool0": {},
        }
        estimate = native.SourceEstimate(0.0, cell.SOURCE, False)

        def dispatch_first_approach_then_lift(*steps):
            steps[0]()
            steps[3]()
            return True

        with (patch.object(cell, "require_stationary_home"),
              patch.object(cell, "reusable_part", return_value=None),
              patch.object(cell, "spawn_part", return_value=42),
              patch.object(cell, "poses", return_value=scene),
              patch.object(cell, "tip", return_value=(cell.SOURCE, (0, 0, -1))),
              patch.object(cell, "check_near"),
              patch.object(cell, "sequence", side_effect=dispatch_first_approach_then_lift)):
            cell.cycle(arm, False, Path("unused"), "localhost",
                       perceive_source=lambda: (estimate, 10.0))

        self.assertEqual([request.args[0] for request in arm.move.call_args_list], [1, 1])
        self.assertEqual([request.kwargs for request in arm.move.call_args_list],
                         [{"start_deadline": 10.0}, {}])
