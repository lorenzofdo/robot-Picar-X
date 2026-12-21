"""Pruebas deterministas del contrato de actuación de banco simulado."""

from datetime import datetime, timedelta, timezone
import ast
from pathlib import Path
import unittest

from robotica.bank_actuation import (
    ActuationDirection,
    BankActuationLimits,
    BankActuationOperation,
    BankActuationPhase,
    BankMotionRequest,
    SimulatedBankActuator,
)


class FixedClock:
    def __init__(self) -> None:
        self.now = datetime(2026, 11, 12, 18, 0, tzinfo=timezone.utc)

    def __call__(self) -> datetime:
        return self.now


class FailingClock(FixedClock):
    def __init__(self) -> None:
        super().__init__()
        self.fail = False

    def __call__(self) -> datetime:
        if self.fail:
            raise RuntimeError("clock unavailable")
        return super().__call__()


class SimulatedBankActuatorTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = FixedClock()
        self.limits = BankActuationLimits(0.1, timedelta(seconds=1))
        self.actuator = SimulatedBankActuator(limits=self.limits, clock=self.clock)

    @staticmethod
    def request(request_id: str = "motion-1", speed: float = 0.1, duration: timedelta = timedelta(seconds=1)) -> BankMotionRequest:
        return BankMotionRequest(request_id, ActuationDirection.FORWARD, speed, duration)

    def test_initial_request_is_inhibited_rejected_and_traced(self) -> None:
        result = self.actuator.request_motion(self.request())

        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "INHIBITED")
        self.assertEqual(self.actuator.get_status().phase, BankActuationPhase.INHIBITED)
        self.assertEqual(self.actuator.history, (result,))

    def test_explicit_enable_only_allows_simulation_and_bounded_request(self) -> None:
        enabled = self.actuator.enable_for_simulation(reason="BENCH_ONLY")
        result = self.actuator.request_motion(self.request())

        self.assertTrue(enabled.accepted)
        self.assertTrue(result.accepted)
        self.assertEqual(result.reason, "SIMULATED")
        status = self.actuator.get_status()
        self.assertEqual(status.phase, BankActuationPhase.ACTIVE_SIMULATION)
        self.assertEqual(status.active_request.request_id, "motion-1")

    def test_limit_excess_is_traced_without_creating_an_active_action(self) -> None:
        self.actuator.enable_for_simulation(reason="BENCH_ONLY")
        too_fast = self.actuator.request_motion(self.request(speed=0.11))
        too_long = self.actuator.request_motion(self.request("motion-2", duration=timedelta(seconds=2)))

        self.assertEqual((too_fast.reason, too_long.reason), ("SPEED_LIMIT_EXCEEDED", "DURATION_LIMIT_EXCEEDED"))
        self.assertEqual(self.actuator.get_status().phase, BankActuationPhase.READY_FOR_SIMULATION)
        self.assertIsNone(self.actuator.get_status().active_request)

    def test_stop_is_idempotent_traced_and_prevents_rearming(self) -> None:
        self.actuator.enable_for_simulation(reason="BENCH_ONLY")
        self.actuator.request_motion(self.request())
        first = self.actuator.stop(reason="OPERATOR_STOP")
        second = self.actuator.stop(reason="OPERATOR_STOP")
        enable_again = self.actuator.enable_for_simulation(reason="NO_REARM")
        after_stop = self.actuator.request_motion(self.request("motion-2"))

        self.assertTrue(first.accepted)
        self.assertFalse(first.already_stopped)
        self.assertTrue(second.already_stopped)
        self.assertEqual(self.actuator.get_status().phase, BankActuationPhase.STOPPED)
        self.assertIsNone(self.actuator.get_status().active_request)
        self.assertEqual(enable_again.reason, "STOPPED")
        self.assertEqual(after_stop.reason, "STOPPED")

    def test_stop_leaves_state_stopped_when_reason_or_recording_fails(self) -> None:
        self.actuator.enable_for_simulation(reason="BENCH_ONLY")
        self.actuator.request_motion(self.request())

        with self.assertRaises(ValueError):
            self.actuator.stop(reason=" ")
        self.assertEqual(self.actuator.get_status().phase, BankActuationPhase.STOPPED)

        actuator = SimulatedBankActuator(limits=self.limits, clock=self.clock)
        actuator.enable_for_simulation(reason="BENCH_ONLY")
        actuator.request_motion(self.request())
        actuator._record = lambda *args, **kwargs: (_ for _ in ()).throw(RuntimeError("log unavailable"))  # type: ignore[method-assign]
        with self.assertRaisesRegex(RuntimeError, "log unavailable"):
            actuator.stop()
        self.assertEqual(actuator.get_status().phase, BankActuationPhase.STOPPED)

    def test_stop_leaves_state_stopped_when_clock_fails(self) -> None:
        clock = FailingClock()
        actuator = SimulatedBankActuator(limits=self.limits, clock=clock)
        actuator.enable_for_simulation(reason="BENCH_ONLY")
        actuator.request_motion(self.request())
        clock.fail = True

        with self.assertRaisesRegex(RuntimeError, "clock unavailable"):
            actuator.stop()
        clock.fail = False
        self.assertEqual(actuator.get_status().phase, BankActuationPhase.STOPPED)

    def test_active_simulation_expires_at_its_declared_duration(self) -> None:
        self.actuator.enable_for_simulation(reason="BENCH_ONLY")
        self.actuator.request_motion(self.request(duration=timedelta(seconds=1)))
        self.clock.now += timedelta(seconds=1)

        status = self.actuator.get_status()

        self.assertEqual(status.phase, BankActuationPhase.READY_FOR_SIMULATION)
        self.assertIsNone(status.active_request)
        self.assertEqual(self.actuator.history[-1].operation, BankActuationOperation.EXPIRE)
        self.assertEqual(self.actuator.history[-1].reason, "DURATION_EXPIRED")

    def test_clock_rollback_expires_active_simulation_fail_closed(self) -> None:
        self.actuator.enable_for_simulation(reason="BENCH_ONLY")
        self.actuator.request_motion(self.request(duration=timedelta(seconds=1)))
        self.clock.now -= timedelta(seconds=1)

        status = self.actuator.get_status()

        self.assertEqual(status.phase, BankActuationPhase.READY_FOR_SIMULATION)
        self.assertIsNone(status.active_request)
        self.assertEqual(self.actuator.history[-1].operation, BankActuationOperation.EXPIRE)
        self.assertEqual(self.actuator.history[-1].reason, "CLOCK_ROLLBACK")

    def test_only_forward_direction_is_exposed(self) -> None:
        self.assertEqual(tuple(ActuationDirection), (ActuationDirection.FORWARD,))
        with self.assertRaises(ValueError):
            BankMotionRequest("x", "REVERSE", 0.1, timedelta(seconds=1))  # type: ignore[arg-type]

    def test_history_is_immutable_and_timestamps_are_aware(self) -> None:
        result = self.actuator.request_motion(self.request())
        history = self.actuator.history

        self.assertIsInstance(history, tuple)
        self.assertEqual(history[0], result)
        self.assertIsNotNone(history[0].recorded_at.tzinfo)
        self.assertIsNotNone(self.actuator.get_status().observed_at.tzinfo)
        with self.assertRaises(AttributeError):
            history.append(result)  # type: ignore[attr-defined]

    def test_invalid_request_and_limit_values_fail_before_an_action(self) -> None:
        with self.assertRaises(ValueError):
            BankActuationLimits(float("nan"), timedelta(seconds=1))
        with self.assertRaises(ValueError):
            BankActuationLimits(0.1, timedelta())
        with self.assertRaises(ValueError):
            BankMotionRequest("x", ActuationDirection.FORWARD, 0, timedelta(seconds=1))
        with self.assertRaises(ValueError):
            BankMotionRequest("x", ActuationDirection.FORWARD, 0.1, timedelta())
        self.assertEqual(self.actuator.get_status().phase, BankActuationPhase.INHIBITED)


class BankActuationIsolationTests(unittest.TestCase):
    @staticmethod
    def _imported_top_level_modules(tree: ast.AST) -> set[str]:
        modules: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                modules.update(alias.name.split(".")[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                modules.add(node.module.split(".")[0])
        return modules

    def test_module_has_no_hardware_or_process_imports(self) -> None:
        source_path = Path(__file__).parents[1] / "src" / "robotica" / "bank_actuation.py"
        tree = ast.parse(source_path.read_text(encoding="utf-8"))
        forbidden = {"GPIO", "gpiozero", "picarx", "robot_hat", "subprocess", "os", "socket"}
        imported = self._imported_top_level_modules(tree)
        self.assertFalse(imported & forbidden)

    def test_hardware_from_import_is_detected(self) -> None:
        imported = self._imported_top_level_modules(ast.parse("from robot_hat import ADC"))
        self.assertIn("robot_hat", imported)

    def test_stop_operation_is_recorded(self) -> None:
        actuator = SimulatedBankActuator(
            limits=BankActuationLimits(0.1, timedelta(seconds=1)),
            clock=lambda: datetime(2026, 11, 12, tzinfo=timezone.utc),
        )
        result = actuator.stop()
        self.assertEqual(result.operation, BankActuationOperation.STOP)


if __name__ == "__main__":
    unittest.main()
