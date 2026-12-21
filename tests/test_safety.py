"""Invariantes de seguridad lógica que no dependen de la marca del robot.

Los valores numéricos son de prueba, no medidas del robot.
"""

import math
from datetime import datetime, timedelta, timezone
import unittest

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.safety import movement_allowed, ultrasonic_inputs_from_observation

VALID = {
    "emergency_stop": False,
    "network_connected": True,
    "obstacle_cm": 100,
    "obstacle_age_s": 0.1,
    "minimum_obstacle_cm": 25,
    "max_obstacle_age_s": 0.5,
}


def allowed(**overrides):
    return movement_allowed(**{**VALID, **overrides})


class SafetyTests(unittest.TestCase):
    def test_emergency_stop_blocks_motion_even_with_clear_path(self):
        self.assertFalse(allowed(emergency_stop=True))

    def test_link_loss_blocks_motion_even_with_clear_path(self):
        self.assertFalse(allowed(network_connected=False))

    def test_non_boolean_flags_block_motion(self):
        for value in ("false", "true", 0, 1, None):
            with self.subTest(network_connected=value):
                self.assertFalse(allowed(network_connected=value))
            with self.subTest(emergency_stop=value):
                self.assertFalse(allowed(emergency_stop=value))

    def test_fresh_clear_reading_allows_new_order(self):
        self.assertTrue(allowed())

    def test_distance_equal_to_threshold_blocks_motion(self):
        self.assertFalse(allowed(obstacle_cm=25))

    def test_invalid_distances_block_motion(self):
        for value in (None, 0, -1, math.nan, math.inf, -math.inf, True, "100", 10**1000):
            with self.subTest(obstacle_cm=value):
                self.assertFalse(allowed(obstacle_cm=value))

    def test_stale_or_unknown_reading_blocks_motion(self):
        for value in (None, 0.6, -0.1, math.nan, math.inf, True, 10**1000):
            with self.subTest(obstacle_age_s=value):
                self.assertFalse(allowed(obstacle_age_s=value))

    def test_reading_at_age_limit_is_still_valid(self):
        self.assertTrue(allowed(obstacle_age_s=0.5))

    def test_invalid_thresholds_raise_even_when_stopped(self):
        for name in ("minimum_obstacle_cm", "max_obstacle_age_s"):
            for value in (0, -1, math.nan, math.inf, True, "25", 10**1000):
                with self.subTest(name=name, value=value):
                    with self.assertRaises(ValueError):
                        allowed(emergency_stop=True, **{name: value})


class UltrasonicObservationTests(unittest.TestCase):
    NOW = datetime(2026, 11, 9, 12, 0, tzinfo=timezone.utc)

    def observation(self, **overrides):
        values = {
            "sensor_id": "ultrasonic_front",
            "value": 100.0,
            "unit": "cm",
            "observed_at": self.NOW - timedelta(milliseconds=100),
            "quality": ObservationQuality.VALID,
        }
        return SensorObservation(**{**values, **overrides})

    def test_valid_fresh_centimetre_observation_becomes_safety_inputs(self):
        distance, age = ultrasonic_inputs_from_observation(
            self.observation(), now=self.NOW, max_age=timedelta(seconds=1)
        )
        self.assertEqual(distance, 100.0)
        self.assertEqual(age, 0.1)

    def test_invalid_stale_wrong_unit_or_nonpositive_observation_blocks(self):
        invalid = self.observation(
            value=None, quality=ObservationQuality.INVALID, reason="sin respuesta"
        )
        cases = (
            invalid,
            self.observation(observed_at=self.NOW - timedelta(seconds=2)),
            self.observation(unit="mm"),
            self.observation(value=-1.0),
        )
        for observation in cases:
            with self.subTest(observation=observation):
                self.assertEqual(
                    ultrasonic_inputs_from_observation(
                        observation, now=self.NOW, max_age=timedelta(seconds=1)
                    ),
                    (None, None),
                )

    def test_repeated_or_older_sequence_blocks_when_previous_is_known(self):
        observation = self.observation(sequence=4)
        for previous_sequence in (4, 5):
            with self.subTest(previous_sequence=previous_sequence):
                self.assertEqual(
                    ultrasonic_inputs_from_observation(
                        observation,
                        now=self.NOW,
                        max_age=timedelta(seconds=1),
                        previous_sequence=previous_sequence,
                    ),
                    (None, None),
                )

    def test_newer_sequence_is_accepted_when_previous_is_known(self):
        self.assertEqual(
            ultrasonic_inputs_from_observation(
                self.observation(sequence=5),
                now=self.NOW,
                max_age=timedelta(seconds=1),
                previous_sequence=4,
            ),
            (100.0, 0.1),
        )


if __name__ == "__main__":
    unittest.main()
