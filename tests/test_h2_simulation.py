"""Flujos integrados H2 sobre simulación; no usan ni autorizan hardware."""

from datetime import datetime, timedelta, timezone
import unittest

from robotica.contracts import ControllerPhase, RoundRequest
from robotica.simulation_flow import request_round_if_not_blocked
from robotica.simulated_controller import SimulatedRoundController
from robotica.simulated_sensors import ULTRASONIC_FRONT, ScriptedSensorReader, SensorSample


NOW = datetime(2026, 11, 9, 12, 0, tzinfo=timezone.utc)


class H2SimulationIntegrationTests(unittest.TestCase):
    def reader_for(self, *samples):
        return ScriptedSensorReader(
            {ULTRASONIC_FRONT: samples},
            clock=lambda: NOW,
        )

    def controller(self):
        return SimulatedRoundController(clock=lambda: NOW)

    @staticmethod
    def request():
        return RoundRequest("sim-round-1", "sim-route", timedelta(seconds=10))

    @staticmethod
    def attempt(
        reader,
        controller,
        *,
        previous_sequence=None,
        minimum_obstacle_cm=25,
        emergency_stop=False,
        network_connected=True,
    ):
        return request_round_if_not_blocked(
            reader=reader,
            controller=controller,
            request=H2SimulationIntegrationTests.request(),
            now=NOW,
            max_observation_age=timedelta(seconds=1),
            previous_ultrasonic_sequence=previous_sequence,
            emergency_stop=emergency_stop,
            network_connected=network_connected,
            minimum_obstacle_cm=minimum_obstacle_cm,
            max_obstacle_age_s=1,
        )

    def test_errors_in_the_chain_block_instead_of_raising(self):
        class FailingReader:
            def read(self, sensor_id):
                raise RuntimeError("lector caído")

        cases = {
            "umbral sin medir": dict(minimum_obstacle_cm="POR_MEDIR"),
            "secuencia anterior no válida": dict(previous_sequence=-1),
        }
        for name, overrides in cases.items():
            with self.subTest(case=name):
                controller = self.controller()
                result = self.attempt(
                    self.reader_for(SensorSample(100.0, NOW, sequence=1)), controller, **overrides
                )
                self.assertFalse(result.accepted)
                self.assertEqual(result.reason, "SAFETY_BLOCKED_ERROR")
                self.assertEqual(controller.get_status().phase, ControllerPhase.IDLE)
                self.assertEqual(controller.history, ())

        controller = self.controller()
        result = self.attempt(FailingReader(), controller)
        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "SAFETY_BLOCKED_ERROR")
        self.assertEqual(controller.history, ())

    def test_fresh_valid_ultrasonic_input_can_reach_logical_round_request(self):
        reader = self.reader_for(SensorSample(100.0, NOW, sequence=1))
        controller = self.controller()

        result = self.attempt(reader, controller)

        self.assertTrue(result.accepted)
        self.assertEqual(controller.get_status().phase, ControllerPhase.ACTIVE)

    def test_invalid_or_stale_ultrasonic_input_blocks_before_round_request(self):
        cases = (
            SensorSample(0.0, NOW, sequence=1),
            SensorSample(100.0, NOW - timedelta(seconds=2), sequence=1),
            SensorSample(None, NOW, sequence=1),
        )
        for sample in cases:
            with self.subTest(sample=sample):
                reader = self.reader_for(sample)
                controller = self.controller()

                result = self.attempt(reader, controller)
                self.assertFalse(result.accepted)
                self.assertEqual(result.reason, "SAFETY_BLOCKED")
                self.assertEqual(controller.get_status().phase, ControllerPhase.IDLE)

    def test_repeated_sequence_blocks_the_second_fresh_observation(self):
        reader = self.reader_for(
            SensorSample(100.0, NOW, sequence=7),
            SensorSample(100.0, NOW, sequence=7),
        )
        controller = self.controller()
        first = self.attempt(reader, controller)
        second = self.attempt(reader, controller, previous_sequence=7)

        self.assertTrue(first.accepted)
        self.assertFalse(second.accepted)
        self.assertEqual(second.reason, "SAFETY_BLOCKED")

    def test_obstacle_at_or_below_threshold_blocks_before_controller(self):
        for distance_cm in (25.0, 24.9, 10.0):
            with self.subTest(distance_cm=distance_cm):
                reader = self.reader_for(SensorSample(distance_cm, NOW, sequence=1))
                controller = self.controller()

                result = self.attempt(reader, controller, minimum_obstacle_cm=25)

                self.assertFalse(result.accepted)
                self.assertEqual(result.reason, "SAFETY_BLOCKED")
                self.assertEqual(controller.get_status().phase, ControllerPhase.IDLE)
                self.assertEqual(controller.history, ())

    def test_emergency_stop_or_disconnected_network_blocks_before_controller(self):
        cases = (
            dict(emergency_stop=True),
            dict(network_connected=False),
        )
        for overrides in cases:
            with self.subTest(overrides=overrides):
                reader = self.reader_for(SensorSample(100.0, NOW, sequence=1))
                controller = self.controller()

                result = self.attempt(reader, controller, **overrides)

                self.assertFalse(result.accepted)
                self.assertEqual(result.reason, "SAFETY_BLOCKED")
                self.assertEqual(controller.get_status().phase, ControllerPhase.IDLE)
                self.assertEqual(controller.history, ())

    def test_inhibited_controller_rejects_round_even_when_safety_allows(self):
        reader = self.reader_for(SensorSample(100.0, NOW, sequence=1))
        controller = self.controller()
        controller.set_inhibited(True)

        result = self.attempt(reader, controller)

        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "INHIBITED")
        self.assertEqual(controller.get_status().phase, ControllerPhase.INHIBITED)

    def test_stop_stays_logical_and_prevents_new_logical_round(self):
        reader = self.reader_for(SensorSample(100.0, NOW, sequence=1))
        controller = self.controller()
        controller.stop()

        result = self.attempt(reader, controller)

        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "STOPPED")
        self.assertEqual(controller.get_status().phase, ControllerPhase.STOPPED)


if __name__ == "__main__":
    unittest.main()
