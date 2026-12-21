"""Contratos puros de la mision de H3; no requieren Pi ni red."""

from datetime import datetime, timedelta, timezone
import unittest

from robotica.mission_state import (
    MissionIntent,
    MissionIntentOperation,
    MissionPhase,
    SupervisedMissionState,
)


class MutableClock:
    def __init__(self, now: datetime) -> None:
        self.now = now

    def __call__(self) -> datetime:
        return self.now

    def advance(self, duration: timedelta) -> None:
        self.now += duration


class SupervisedMissionStateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = MutableClock(datetime(2026, 11, 17, 18, 0, tzinfo=timezone.utc))
        self.mission = SupervisedMissionState(clock=self.clock)

    def intent(
        self,
        operation: MissionIntentOperation,
        intent_id: str,
        *,
        ttl_seconds: int = 10,
    ) -> MissionIntent:
        return MissionIntent(
            intent_id=intent_id,
            operation=operation,
            issued_at=self.clock.now,
            ttl=timedelta(seconds=ttl_seconds),
        )

    def test_fresh_start_enters_logical_active_state(self):
        result = self.mission.submit(self.intent(MissionIntentOperation.START, "start-1"))

        self.assertTrue(result.accepted)
        self.assertEqual(result.reason, "START_ACCEPTED")
        self.assertEqual(self.mission.status().phase, MissionPhase.ACTIVE)
        self.assertEqual(self.mission.status().active_start_id, "start-1")

    def test_expired_start_is_rejected_fail_closed(self):
        request = self.intent(MissionIntentOperation.START, "late", ttl_seconds=1)
        self.clock.advance(timedelta(seconds=1))

        result = self.mission.submit(request)

        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "INTENT_EXPIRED")
        self.assertEqual(self.mission.status().phase, MissionPhase.IDLE)

    def test_repeated_start_identifier_is_rejected(self):
        request = self.intent(MissionIntentOperation.START, "start-1")
        self.assertTrue(self.mission.submit(request).accepted)

        repeated = self.mission.submit(request)

        self.assertFalse(repeated.accepted)
        self.assertEqual(repeated.reason, "INTENT_ID_USED")
        self.assertEqual(self.mission.status().phase, MissionPhase.ACTIVE)

    def test_start_is_rejected_if_mission_is_not_idle(self):
        self.assertTrue(self.mission.submit(self.intent(MissionIntentOperation.START, "start-1")).accepted)

        second = self.mission.submit(self.intent(MissionIntentOperation.START, "start-2"))

        self.assertFalse(second.accepted)
        self.assertEqual(second.reason, "INVALID_STATE")
        self.assertEqual(self.mission.status().active_start_id, "start-1")

    def test_stop_has_priority_and_is_idempotent(self):
        self.mission.submit(self.intent(MissionIntentOperation.START, "start-1"))
        stop = self.intent(MissionIntentOperation.STOP, "stop-1")

        first = self.mission.submit(stop)
        repeated = self.mission.submit(stop)

        self.assertTrue(first.accepted)
        self.assertEqual(first.reason, "STOP_REQUESTED")
        self.assertTrue(repeated.accepted)
        self.assertEqual(repeated.reason, "STOP_ALREADY_REQUESTED")
        self.assertEqual(self.mission.status().phase, MissionPhase.SAFE_STOPPED)
        self.assertIsNone(self.mission.status().active_start_id)

    def test_link_loss_moves_to_safe_state_and_restore_does_not_resume(self):
        self.mission.submit(self.intent(MissionIntentOperation.START, "start-1"))

        lost = self.mission.set_link_connected(False)
        restored = self.mission.set_link_connected(True)
        retry = self.mission.submit(self.intent(MissionIntentOperation.START, "start-2"))

        self.assertTrue(lost.accepted)
        self.assertEqual(lost.reason, "LINK_LOST")
        self.assertTrue(restored.accepted)
        self.assertEqual(restored.reason, "LINK_RESTORED_NO_AUTO_RESUME")
        self.assertEqual(self.mission.status().phase, MissionPhase.SAFE_STOPPED)
        self.assertFalse(retry.accepted)
        self.assertEqual(retry.reason, "INVALID_STATE")

    def test_start_is_rejected_when_local_link_is_unavailable(self):
        self.mission.set_link_connected(False)

        result = self.mission.submit(self.intent(MissionIntentOperation.START, "start-1"))

        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "LINK_UNAVAILABLE")
        self.assertEqual(self.mission.status().phase, MissionPhase.SAFE_STOPPED)

    def test_intents_and_clock_require_timezone_aware_values(self):
        with self.assertRaises(ValueError):
            MissionIntent(
                intent_id="bad-time",
                operation=MissionIntentOperation.START,
                issued_at=datetime(2026, 11, 17, 18, 0),
                ttl=timedelta(seconds=1),
            )

        with self.assertRaises(ValueError):
            SupervisedMissionState(clock=lambda: datetime(2026, 11, 17, 18, 0))


if __name__ == "__main__":
    unittest.main()
