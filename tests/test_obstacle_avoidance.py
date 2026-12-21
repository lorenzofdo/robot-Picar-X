from __future__ import annotations

import ast
from datetime import datetime, timedelta, timezone
from pathlib import Path
import unittest

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.obstacle_avoidance import AvoidanceAction, decide_direction


NOW = datetime(2026, 11, 17, 12, 0, tzinfo=timezone.utc)


def reading(value, sequence, **overrides):
    values = dict(sensor_id="ultrasonic_front", value=value, unit="cm", observed_at=NOW,
                  quality=ObservationQuality.VALID, sequence=sequence)
    values.update(overrides)
    return SensorObservation(**values)


class ObstacleAvoidanceTests(unittest.TestCase):
    def decide(self, front=60, left=70, right=40, **overrides):
        def sample(value, sequence):
            return value if isinstance(value, SensorObservation) else reading(value, sequence)

        values = dict(front=sample(front, 1), left=sample(left, 2), right=sample(right, 3),
                      now=NOW, minimum_clearance_cm=25, max_age=timedelta(seconds=1),
                      minimum_turn_advantage_cm=5)
        values.update(overrides)
        return decide_direction(**values)

    def test_clear_front_continues_without_turn(self):
        result = self.decide(front=30)
        self.assertEqual((result.action, result.reason), (AvoidanceAction.ADVANCE, "FRONT_CLEAR"))

    def test_blocked_front_selects_side_with_materially_more_clearance(self):
        self.assertEqual(self.decide(front=20, left=70, right=40).action, AvoidanceAction.TURN_LEFT)
        self.assertEqual(self.decide(front=20, left=40, right=70).action, AvoidanceAction.TURN_RIGHT)

    def test_blocked_front_with_no_clear_side_stops(self):
        result = self.decide(front=20, left=25, right=10)
        self.assertEqual((result.action, result.reason), (AvoidanceAction.STOP, "NO_CLEAR_DIRECTION"))

    def test_ambiguous_scan_stops_instead_of_choosing_arbitrarily(self):
        result = self.decide(front=20, left=70, right=67)
        self.assertEqual((result.action, result.reason), (AvoidanceAction.STOP, "AMBIGUOUS_DIRECTION"))

    def test_invalid_or_stale_any_direction_stops(self):
        invalid = reading(None, 2, quality=ObservationQuality.INVALID, reason="NO_ECHO")
        stale = reading(70, 3, observed_at=NOW - timedelta(seconds=2))
        for overrides in ({"left": invalid}, {"right": stale}):
            with self.subTest(overrides=overrides):
                result = self.decide(front=20, **overrides)
                self.assertEqual((result.action, result.reason), (AvoidanceAction.STOP, "SCAN_INVALID"))

    def test_repeated_or_invalid_sequence_stops(self):
        repeated = reading(70, 1)
        self.assertEqual(self.decide(front=20, left=repeated).reason, "SCAN_SEQUENCE_INVALID")
        zero = reading(70, 0)
        self.assertEqual(self.decide(front=20, right=zero).reason, "SCAN_SEQUENCE_INVALID")

    def test_wrong_sensor_or_unit_stops(self):
        wrong = reading(70, 2, sensor_id="grayscale_left")
        self.assertEqual(self.decide(front=20, left=wrong).action, AvoidanceAction.STOP)
        wrong_unit = reading(70, 3, unit="mm")
        self.assertEqual(self.decide(front=20, right=wrong_unit).action, AvoidanceAction.STOP)

    def test_policy_has_no_hardware_or_network_import(self):
        source = Path(__file__).parents[1] / "src" / "robotica" / "obstacle_avoidance.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        imports = {alias.name.split(".")[0] for node in tree.body if isinstance(node, ast.Import) for alias in node.names}
        imports |= {node.module.split(".")[0] for node in tree.body if isinstance(node, ast.ImportFrom) and node.module}
        self.assertFalse(imports & {"robot_hat", "requests", "socket", "RPi", "gpiozero"})
