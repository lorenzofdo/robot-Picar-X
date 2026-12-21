from datetime import datetime
import unittest

from robotica.round_scheduler import RoundSchedule, should_start


class RoundSchedulerTests(unittest.TestCase):
    def test_requires_all_safety_conditions_at_scheduled_time(self):
        schedule = RoundSchedule(10, 0, (0,))
        now = datetime(2026, 12, 7, 10, 0)
        self.assertTrue(should_start(schedule, now, preflight_ok=True, battery_ok=True, operator_present=True).should_start)
        self.assertEqual(should_start(schedule, now, preflight_ok=True, battery_ok=True, operator_present=False).reason, "OPERATOR_REQUIRED")

    def test_refuses_outside_the_window(self):
        result = should_start(RoundSchedule(10, 0, (0,)), datetime(2026, 12, 7, 10, 1), preflight_ok=True, battery_ok=True, operator_present=True)
        self.assertFalse(result.should_start)
