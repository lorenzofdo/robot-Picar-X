"""Pruebas del controlador l\u00f3gico simulado de H2, sin acceso a hardware."""

from datetime import datetime, timedelta, timezone
import unittest

from robotica.contracts import CommandOperation, ControllerPhase, RoundRequest
from robotica.simulated_controller import SimulatedRoundController


class MutableClock:
    def __init__(self, now: datetime) -> None:
        self.now = now

    def __call__(self) -> datetime:
        return self.now

    def advance(self, duration: timedelta) -> None:
        self.now += duration


class SimulatedRoundControllerTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = MutableClock(datetime(2026, 11, 9, 9, 0, tzinfo=timezone.utc))
        self.controller = SimulatedRoundController(clock=self.clock)

    @staticmethod
    def request(request_id: str = "round-1", seconds: int = 10) -> RoundRequest:
        return RoundRequest(request_id, "route-a", timedelta(seconds=seconds))

    def test_initial_status_is_logically_idle(self):
        status = self.controller.get_status()

        self.assertEqual(status.phase, ControllerPhase.IDLE)
        self.assertIsNone(status.active_request_id)
        self.assertFalse(status.logical_stop_requested)
        self.assertEqual(status.observed_at, self.clock.now)

    def test_accepted_request_becomes_active_and_is_recorded(self):
        result = self.controller.request_round(self.request())

        self.assertTrue(result.accepted)
        self.assertEqual(result.operation, CommandOperation.REQUEST_ROUND)
        self.assertEqual(result.correlation_id, "round-1")
        self.assertEqual(self.controller.get_status().phase, ControllerPhase.ACTIVE)
        self.assertEqual(self.controller.history, (result,))

    def test_logical_inhibition_rejects_new_request(self):
        self.controller.set_inhibited(True)

        result = self.controller.request_round(self.request())

        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "INHIBITED")
        self.assertEqual(self.controller.get_status().phase, ControllerPhase.INHIBITED)
        self.assertIsNone(self.controller.get_status().active_request_id)

    def test_ttl_expiry_is_observable_on_status_read(self):
        self.controller.request_round(self.request(seconds=3))
        self.clock.advance(timedelta(seconds=3))

        status = self.controller.get_status()

        self.assertEqual(status.phase, ControllerPhase.EXPIRED)
        self.assertIsNone(status.active_request_id)

    def test_clock_rollback_expires_active_round_fail_closed(self):
        self.controller.request_round(self.request(seconds=3))
        self.clock.advance(timedelta(seconds=-1))

        status = self.controller.get_status()

        self.assertEqual(status.phase, ControllerPhase.EXPIRED)
        self.assertIsNone(status.active_request_id)

    def test_expired_request_id_is_never_accepted_again(self):
        self.controller.request_round(self.request(seconds=3))
        self.clock.advance(timedelta(seconds=3))

        reused = self.controller.request_round(self.request(seconds=3))

        self.assertFalse(reused.accepted)
        self.assertEqual(reused.reason, "REQUEST_ID_USED")
        self.assertEqual(self.controller.get_status().phase, ControllerPhase.EXPIRED)

        fresh = self.controller.request_round(self.request("round-2"))
        self.assertTrue(fresh.accepted)
        self.assertEqual(self.controller.get_status().active_request_id, "round-2")

    def test_cancelled_request_id_is_never_accepted_again(self):
        self.controller.request_round(self.request())
        self.controller.cancel_round(request_id="round-1", reason="USER_CANCELLED")

        reused = self.controller.request_round(self.request())

        self.assertFalse(reused.accepted)
        self.assertEqual(reused.reason, "REQUEST_ID_USED")
        self.assertEqual(self.controller.get_status().phase, ControllerPhase.IDLE)

    def test_rejected_request_id_can_be_sent_again_once_allowed(self):
        self.controller.set_inhibited(True)
        self.controller.request_round(self.request())
        self.controller.set_inhibited(False)

        result = self.controller.request_round(self.request())

        self.assertTrue(result.accepted)

    def test_cancel_of_active_round_returns_to_idle(self):
        self.controller.request_round(self.request())

        result = self.controller.cancel_round(request_id="round-1", reason="USER_CANCELLED")

        self.assertTrue(result.accepted)
        self.assertEqual(result.operation, CommandOperation.CANCEL_ROUND)
        self.assertEqual(self.controller.get_status().phase, ControllerPhase.IDLE)

    def test_cancel_other_round_is_rejected_and_preserves_active_round(self):
        self.controller.request_round(self.request())

        result = self.controller.cancel_round(request_id="other", reason="USER_CANCELLED")

        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "NO_ACTIVE_MATCH")
        self.assertEqual(self.controller.get_status().active_request_id, "round-1")

    def test_stop_is_accepted_repeatable_and_global(self):
        self.controller.request_round(self.request())

        first = self.controller.stop()
        second = self.controller.stop(reason="SECOND_STOP")

        self.assertTrue(first.accepted)
        self.assertTrue(second.accepted)
        self.assertEqual(first.operation, CommandOperation.STOP)
        self.assertIsNone(first.correlation_id)
        self.assertEqual(first.reason, "STOP_REQUESTED")
        self.assertEqual(second.reason, "SECOND_STOP")
        self.assertEqual(self.controller.get_status().phase, ControllerPhase.STOPPED)
        self.assertTrue(self.controller.get_status().logical_stop_requested)
        self.assertEqual(self.controller.history[-2:], (first, second))

    def test_stop_encloses_logical_state_before_rejecting_invalid_reason(self):
        self.controller.request_round(self.request())

        with self.assertRaises(ValueError):
            self.controller.stop(reason="   ")

        status = self.controller.get_status()
        self.assertEqual(status.phase, ControllerPhase.STOPPED)
        self.assertTrue(status.logical_stop_requested)
        self.assertIsNone(status.active_request_id)

    def test_stop_encloses_logical_state_before_clock_failure(self):
        self.controller.request_round(self.request())

        def broken_clock() -> datetime:
            raise RuntimeError("clock unavailable")

        self.controller._clock = broken_clock
        with self.assertRaisesRegex(RuntimeError, "clock unavailable"):
            self.controller.stop()

        self.assertEqual(self.controller._phase, ControllerPhase.STOPPED)
        self.assertIsNone(self.controller._active_request)
        self.assertIsNone(self.controller._started_at)

    def test_request_after_stop_is_rejected_without_leaving_stopped_phase(self):
        self.controller.stop()

        result = self.controller.request_round(self.request())

        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "STOPPED")
        self.assertEqual(self.controller.get_status().phase, ControllerPhase.STOPPED)

    def test_history_is_a_immutable_snapshot(self):
        self.controller.request_round(self.request())
        history = self.controller.history

        self.assertIsInstance(history, tuple)
        with self.assertRaises(AttributeError):
            history.append("not possible")


if __name__ == "__main__":
    unittest.main()
