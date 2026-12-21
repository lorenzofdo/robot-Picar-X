"""Pruebas de los contratos H2: no importan SDK ni controlan hardware."""

import ast
from dataclasses import FrozenInstanceError
from datetime import datetime, timedelta, timezone
from pathlib import Path
import unittest

from robotica.contracts import (
    CommandResult,
    CommandOperation,
    ControllerPhase,
    ControllerStatus,
    ObservationQuality,
    RoundRequest,
    SensorObservation,
)


NOW = datetime(2026, 11, 7, 12, 0, tzinfo=timezone.utc)


def valid_observation(**overrides):
    values = {
        "sensor_id": "ultrasonic_front",
        "value": 42.0,
        "unit": "cm",
        "observed_at": NOW,
        "quality": ObservationQuality.VALID,
    }
    return SensorObservation(**{**values, **overrides})


class SensorObservationTests(unittest.TestCase):
    def test_valid_observation_can_be_fresh(self):
        observation = valid_observation(observed_at=NOW - timedelta(seconds=1), sequence=4)
        self.assertTrue(observation.is_fresh(max_age=timedelta(seconds=1), now=NOW))
        self.assertEqual(observation.sequence, 4)

    def test_invalid_or_future_observation_is_not_fresh(self):
        invalid = valid_observation(
            value=None, quality=ObservationQuality.INVALID, reason="sin respuesta"
        )
        future = valid_observation(observed_at=NOW + timedelta(seconds=1))
        self.assertFalse(invalid.is_fresh(max_age=timedelta(seconds=1), now=NOW))
        self.assertFalse(future.is_fresh(max_age=timedelta(seconds=2), now=NOW))

    def test_invalid_values_and_metadata_are_rejected(self):
        cases = (
            {"value": None},
            {"value": float("nan")},
            {"value": float("inf")},
            {"value": True},
            {"unit": ""},
            {"sensor_id": ""},
            {"observed_at": NOW.replace(tzinfo=None)},
            {"sequence": -1},
            {"sequence": 1.5},
            {"sequence": True},
        )
        for overrides in cases:
            with self.subTest(overrides=overrides):
                with self.assertRaises(ValueError):
                    valid_observation(**overrides)

    def test_invalid_and_unknown_observations_have_no_value_and_need_reason(self):
        for quality in (ObservationQuality.INVALID, ObservationQuality.UNKNOWN):
            with self.subTest(quality=quality):
                with self.assertRaises(ValueError):
                    valid_observation(value=1.0, quality=quality, reason="fallo")
                with self.assertRaises(ValueError):
                    valid_observation(value=None, quality=quality, reason=None)

    def test_freshness_requires_a_positive_limit_and_aware_now(self):
        observation = valid_observation()
        for max_age in (timedelta(0), timedelta(seconds=-1), None):
            with self.subTest(max_age=max_age):
                with self.assertRaises(ValueError):
                    observation.is_fresh(max_age=max_age, now=NOW)
        with self.assertRaises(ValueError):
            observation.is_fresh(max_age=timedelta(seconds=1), now=NOW.replace(tzinfo=None))

    def test_observation_is_immutable(self):
        observation = valid_observation()
        with self.assertRaises(FrozenInstanceError):
            observation.value = 0.0


class RoundRequestTests(unittest.TestCase):
    def test_request_keeps_a_positive_logical_ttl(self):
        request = RoundRequest("round-1", "route-a", timedelta(seconds=5))
        self.assertEqual(request.ttl, timedelta(seconds=5))

    def test_request_rejects_missing_data_or_invalid_ttl(self):
        cases = (
            ("", "route-a", timedelta(seconds=1)),
            ("round-1", "", timedelta(seconds=1)),
            ("round-1", "route-a", timedelta(0)),
            ("round-1", "route-a", timedelta(seconds=-1)),
            ("round-1", "route-a", None),
        )
        for args in cases:
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    RoundRequest(*args)


class CommandResultTests(unittest.TestCase):
    def test_result_allows_no_correlation_for_logical_stop(self):
        result = CommandResult(CommandOperation.STOP, None, True, "STOP_REQUESTED", NOW)
        self.assertIsNone(result.correlation_id)

    def test_result_requires_explicit_valid_fields(self):
        result = CommandResult(
            CommandOperation.REQUEST_ROUND, "round-1", False, "inhibición lógica", NOW
        )
        self.assertFalse(result.accepted)
        for args in (
            (CommandOperation.REQUEST_ROUND, "", True, "ok", NOW),
            (CommandOperation.REQUEST_ROUND, None, True, "ok", NOW),
            (CommandOperation.STOP, "round-1", True, "ok", NOW),
            (CommandOperation.STOP, None, False, "STOP_REQUESTED", NOW),
            (CommandOperation.REQUEST_ROUND, "round-1", "true", "ok", NOW),
            (CommandOperation.REQUEST_ROUND, "round-1", True, "", NOW),
            (CommandOperation.REQUEST_ROUND, "round-1", True, "ok", NOW.replace(tzinfo=None)),
        ):
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    CommandResult(*args)


class ControllerStatusTests(unittest.TestCase):
    def test_status_is_explicitly_logical(self):
        status = ControllerStatus(None, True, ControllerPhase.STOPPED, NOW)
        self.assertTrue(status.logical_stop_requested)

    def test_status_exposes_closed_logical_phases(self):
        for phase in ControllerPhase:
            with self.subTest(phase=phase):
                active_id = "round-1" if phase is ControllerPhase.ACTIVE else None
                stopped = phase is ControllerPhase.STOPPED
                status = ControllerStatus(active_id, stopped, phase, NOW)
                self.assertIs(status.phase, phase)

    def test_status_is_immutable(self):
        status = ControllerStatus(None, False, ControllerPhase.IDLE, NOW)
        with self.assertRaises(FrozenInstanceError):
            status.logical_stop_requested = True

    def test_status_rejects_invalid_fields(self):
        for args in (
            ("", False, ControllerPhase.ACTIVE, NOW),
            (None, "false", ControllerPhase.IDLE, NOW),
            (None, False, "IDLE", NOW),
            ("round-1", False, ControllerPhase.IDLE, NOW),
            (None, False, ControllerPhase.STOPPED, NOW),
            (None, False, ControllerPhase.IDLE, NOW.replace(tzinfo=None)),
        ):
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    ControllerStatus(*args)


class NoHardwareImportTests(unittest.TestCase):
    def test_contracts_imports_only_standard_library_modules(self):
        path = Path(__file__).resolve().parents[1] / "src" / "robotica" / "contracts.py"
        tree = ast.parse(path.read_text(encoding="utf-8"))
        imports = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imports.update(alias.name.split(".")[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom):
                imports.add((node.module or "").split(".")[0])
        self.assertEqual(imports, {"__future__", "dataclasses", "datetime", "enum", "math", "typing"})


if __name__ == "__main__":
    unittest.main()
