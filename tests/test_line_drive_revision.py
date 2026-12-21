"""Revisión H4 (cierre) del modo línea: espera por obstáculo y mancha clara de moqueta."""

import unittest

from test_line_follow_revision import CENTERED, FLOOR, real_calibration

from robotica.autonomy import AutonomyConfig, DriveMode, MotionState
from robotica.line_drive import LineDrivePolicy
from robotica.line_follow import LineFollowConfig, LineFollowPolicy

TICK = 0.1
CLEAR = 150.0
BLOCK = 10.0


def drive(max_lost_s=0.5):
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=25.0, avoid_cm=45.0, clear_cm=60.0,
                              clear_confirm_s=0.3)
    return LineDrivePolicy(autonomy, LineFollowPolicy(real_calibration(), LineFollowConfig(max_lost_s=max_lost_s)))


class Clock:
    def __init__(self, policy):
        self.policy, self.now = policy, 0.0

    def run(self, distance, gray, ticks):
        out = []
        for _ in range(ticks):
            out.append(self.policy.step(distance, self.now, gray))
            self.now = round(self.now + TICK, 6)
        return out


class ObstacleWaitDoesNotEatLostTimeTests(unittest.TestCase):
    def test_resuming_after_a_long_wait_does_not_trip_line_not_seen_timeout(self):
        clock = Clock(drive(max_lost_s=0.5))
        moving = clock.run(CLEAR, CENTERED, 10)
        self.assertGreater(moving[-1].speed, 0)
        lost = clock.run(CLEAR, FLOOR, 3)  # 0,2-0,3 s sin línea
        self.assertTrue(all(c.speed > 0 for c in lost))
        held = clock.run(BLOCK, FLOOR, 50)  # 5 s parado ante el bloque
        self.assertTrue(all(c.speed == 0 and c.state is MotionState.HOLD for c in held))
        clock.run(CLEAR, FLOOR, 4)  # confirmación de vía libre (0,3 s)
        resumed = clock.run(CLEAR, FLOOR, 1)[0]
        self.assertNotEqual(resumed.state, MotionState.BLOCKED, resumed)
        self.assertGreater(resumed.speed, 0)
        # El tiempo sin línea de antes de la espera sigue contando: bloquea poco después.
        later = clock.run(CLEAR, FLOOR, 4)
        self.assertEqual(later[-1].state, MotionState.BLOCKED)
        self.assertEqual(later[-1].reason, "LINE_NOT_SEEN_TIMEOUT")

    def test_line_seen_after_resuming_keeps_following(self):
        clock = Clock(drive())
        clock.run(CLEAR, CENTERED, 10)
        clock.run(CLEAR, FLOOR, 3)
        clock.run(BLOCK, FLOOR, 50)
        clock.run(CLEAR, CENTERED, 4)
        after = clock.run(CLEAR, CENTERED, 10)
        self.assertTrue(all(c.state is MotionState.CRUISE and c.speed > 0 for c in after))


class BrightCarpetPatchTests(unittest.TestCase):
    def test_lost_line_with_a_bright_patch_blocks_after_max_lost_s(self):
        clock = Clock(drive(max_lost_s=0.5))
        clock.run(CLEAR, CENTERED, 10)
        patch = clock.run(CLEAR, (980.0, 1086.0, 933.0), 10)
        self.assertNotIn("LINE_TRACKED", [c.reason for c in patch])
        blocked = [c for c in patch if c.state is MotionState.BLOCKED]
        self.assertTrue(blocked)
        first = patch.index(blocked[0])
        self.assertLessEqual(first * TICK, 0.5 + TICK + 1e-9)
        self.assertTrue(all(c.speed == 0 for c in patch[first:]))


if __name__ == "__main__":
    unittest.main()
