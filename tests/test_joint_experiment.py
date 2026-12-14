import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, call
from xml.etree import ElementTree

from joint_experiment import ELBOW, elbow_bounds, hold_elbow, move_elbow, next_goal, validate_move
from plot_elbow import plot


class MotionLimitsTest(unittest.TestCase):
    def test_hold_writes_current_position_before_enabling(self):
        bus = Mock(calibration={ELBOW: SimpleNamespace(range_min=880, range_max=3103)})
        bus.resolution.return_value = 4096
        bus.read.side_effect = [0, 0, 2000, 2000, 2000, 0, 1, 2000]
        hold_elbow(bus, confirmed=True)
        self.assertEqual(bus.method_calls[5:], [
            call.write("Goal_Position", ELBOW, 2000, normalize=False),
            call.read("Goal_Position", ELBOW, normalize=False),
            call.read("Torque_Enable", ELBOW, normalize=False),
            call.enable_torque(ELBOW),
            call.read("Torque_Enable", ELBOW, normalize=False),
            call.read("Present_Position", ELBOW, normalize=False),
        ])

    def test_hold_dry_run_and_near_limit_never_write(self):
        for confirmed, encoder in ((False, 2000), (True, 3095)):
            bus = Mock(calibration={ELBOW: SimpleNamespace(range_min=880, range_max=3103)})
            bus.resolution.return_value = 4096
            bus.read.side_effect = [0, 0, encoder, encoder]
            if confirmed:
                with self.assertRaisesRegex(RuntimeError, "calibrated limits"):
                    hold_elbow(bus, confirmed=True)
            else:
                hold_elbow(bus, confirmed=False)
            bus.write.assert_not_called()
            bus.enable_torque.assert_not_called()

    def test_bounds_use_encoder_units_and_midpoint(self):
        cal = SimpleNamespace(range_min=1000, range_max=3000)
        low, high = elbow_bounds(cal, 4096)
        self.assertAlmostEqual(low, -1000 * 360 / 4095)
        self.assertAlmostEqual(high, 1000 * 360 / 4095)

    def test_goal_clamps_without_overshoot_in_both_directions(self):
        for goal, end, expected in [(0, 2, .25), (0, -2, -.25), (1.9, 2, 2), (2, 2, 2)]:
            self.assertAlmostEqual(next_goal(goal, end, .25), expected)

    def test_large_nonfinite_or_limit_crossing_targets_rejected(self):
        for start, delta in [(0, 6), (0, float('nan')), (28, 2), (-28, -2), (31, -3)]:
            with self.assertRaises(ValueError):
                validate_move(start, delta, (-30, 30))
        self.assertEqual(validate_move(0, 5, (-30, 30)), 5)

    def test_torque_off_never_writes_any_goals(self):
        bus = Mock()
        bus.read.return_value = 0
        with TemporaryDirectory() as folder:
            output = Path(folder) / "elbow.csv"
            with self.assertRaisesRegex(RuntimeError, "torque is off"):
                move_elbow(bus, output, 2)
            self.assertFalse(output.exists())
        bus.sync_write.assert_not_called()

    def test_plot_generates_svg_from_fixture(self):
        with TemporaryDirectory() as folder:
            source = Path(folder) / "fixture.csv"
            output = Path(folder) / "fixture.svg"
            source.write_text("t_s,target_deg,actual_deg,command_t_s\n"
                              "0,0,0,\n0.1,0.2,0,0.11\n0.2,0.4,0.2,0.21\n"
                              "0.3,0.4,0.4,\n", encoding="utf-8")
            plot(source, output)
            root = ElementTree.parse(output).getroot()
            self.assertIsNotNone(root.find(".//{http://www.w3.org/2000/svg}polyline"))
