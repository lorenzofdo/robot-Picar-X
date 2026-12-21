"""Revisión H4 (cierre): la marca no se sigue como línea y la bahía se confirma con 2 de 3.

Valores REALES medidos en la moqueta el 3 dic 2026 (A0/A1/A2):
suelo ~793/1086/933, cinta estrecha bajo el sensor ~6/11/403, robot centrado sobre la
cinta ~470/210/520 y marca (papel higiénico en 3-4 capas) ~1127/1400/1439.
"""

import unittest

from robotica.grayscale_calibration import (
    SURFACE_FLOOR,
    SURFACE_LINE,
    SURFACE_MARK,
    ChannelCalibration,
    GrayscaleCalibration,
    SurfaceStats,
)
from robotica.line_follow import (
    LineFollowConfig,
    LineFollowPolicy,
    LineState,
    StationMode,
)

FLOOR = (793.0, 1086.0, 933.0)
LINE = (6.0, 11.0, 403.0)
MARK = (1127.0, 1400.0, 1439.0)
CENTERED = (470.0, 210.0, 520.0)
TICK = 0.1


def stats(mean, std):
    return SurfaceStats(mean, std, max(0.0, mean - 3 * std), mean + 3 * std, 20)


def real_calibration(floor_std=25.0):
    return GrayscaleCalibration(*(
        ChannelCalibration(name, stats(f, floor_std), stats(l, 5.0), stats(m, 25.0))
        for name, f, l, m in zip(("A0", "A1", "A2"), FLOOR, LINE, MARK)))


def policy(**config):
    config.setdefault("station_confirm_s", 0.3)
    return LineFollowPolicy(real_calibration(), LineFollowConfig(**config))


def run(pol, readings, start=0.0, ticks=10):
    out, now = [], start
    for _ in range(ticks):
        out.append(pol.step(*readings, now))
        now = round(now + TICK, 6)
    return out, now


class MarkIsNotLineTests(unittest.TestCase):
    """Escenario del revisor: línea perdida y A0 sobre una mancha clara de moqueta (980)."""

    def test_bright_carpet_patch_on_one_side_is_not_followed_and_blocks(self):
        pol = policy(max_lost_s=0.5)
        cmds, now = run(pol, CENTERED, ticks=5)
        self.assertTrue(all(c.reason == "LINE_TRACKED" for c in cmds))
        cmds, _ = run(pol, (980.0, 1086.0, 933.0), start=now, ticks=10)
        self.assertNotIn("LINE_TRACKED", [c.reason for c in cmds])
        self.assertTrue(all(c.state is LineState.LINE_LOST for c in cmds))
        self.assertEqual((cmds[-1].reason, cmds[-1].speed_factor), ("LINE_LOST_TIMEOUT", 0.0))
        self.assertEqual(pol.state, LineState.LINE_LOST)  # enclavado

    def test_patch_does_not_pull_the_steering_while_the_line_is_seen(self):
        pol = policy()
        centred = pol.step(*CENTERED, 0.0)
        patched = pol.step(980.0, CENTERED[1], CENTERED[2], 0.1)
        self.assertEqual(patched.state, LineState.FOLLOWING)
        # La mancha a la izquierda no tira de la dirección hacia la izquierda.
        self.assertGreaterEqual(patched.error, centred.error)

    def test_mark_classification_needs_k_sigma_over_the_floor(self):
        noisy_floor = real_calibration(floor_std=120.0)  # moqueta muy irregular
        left = noisy_floor.left
        # 980 está más cerca de la marca (1127) que del suelo (793) pero a < 2 sigma del suelo.
        self.assertEqual(left.classify(980.0, True), SURFACE_FLOOR)
        self.assertEqual(left.classify(1127.0, True), SURFACE_MARK)
        self.assertEqual(real_calibration().left.classify(980.0, True), SURFACE_MARK)
        self.assertEqual(real_calibration().left.classify(6.0, True), SURFACE_LINE)


class TwoOfThreeStationTests(unittest.TestCase):
    def _reaches_station(self, readings):
        pol = policy()
        _, now = run(pol, CENTERED, ticks=3)
        cmds, _ = run(pol, readings, start=now, ticks=6)
        return cmds

    def test_three_marks_confirm_the_station(self):
        cmds = self._reaches_station(MARK)
        self.assertEqual(cmds[-1].state, LineState.STATION)

    def test_paper_over_the_tape_darkens_the_centre_to_600(self):
        cmds = self._reaches_station((MARK[0], 600.0, MARK[2]))
        self.assertEqual(cmds[-1].state, LineState.STATION)
        self.assertEqual(cmds[-1].reason, "STATION_REACHED_MARK")

    def test_third_sensor_near_the_tape_edge_still_confirms(self):
        for readings in ((MARK[0], MARK[1], 600.0), (300.0, MARK[1], MARK[2])):
            with self.subTest(readings=readings):
                self.assertEqual(self._reaches_station(readings)[-1].state, LineState.STATION)

    def test_two_marks_and_one_sensor_on_floor_is_not_a_station_and_blocks(self):
        for readings in ((MARK[0], MARK[1], FLOOR[2]), (FLOOR[0], MARK[1], MARK[2]), (MARK[0], FLOOR[1], MARK[2])):
            with self.subTest(readings=readings):
                cmds = self._reaches_station(readings) + run(policy(), readings, ticks=10)[0]
                self.assertNotIn(LineState.STATION, [c.state for c in cmds])
                self.assertEqual(cmds[-1].reason, "LINE_LOST_TIMEOUT")

    def test_confirming_drives_straight_and_slow(self):
        cmds = self._reaches_station((MARK[0], 600.0, MARK[2]))
        confirming = [c for c in cmds if c.reason == "STATION_CONFIRMING"]
        self.assertTrue(confirming)
        for c in confirming:
            self.assertEqual(c.steer_deg, 0.0)
            self.assertLessEqual(c.speed_factor, LineFollowConfig().min_speed_factor)

    def test_single_mark_is_never_a_station(self):
        for readings in ((MARK[0], 210.0, 520.0), (470.0, MARK[1], 520.0), (980.0, 1086.0, 933.0)):
            with self.subTest(readings=readings):
                self.assertNotEqual(self._reaches_station(readings)[-1].state, LineState.STATION)

    def test_confirmation_requires_station_confirm_s(self):
        pol = policy(station_confirm_s=0.3)
        _, now = run(pol, CENTERED, ticks=2)
        first = pol.step(*MARK, now)
        self.assertEqual(first.reason, "STATION_CONFIRMING")
        self.assertEqual(pol.step(*MARK, now + 0.2).state, LineState.FOLLOWING)
        self.assertEqual(pol.step(*MARK, now + 0.3).state, LineState.STATION)

    def test_single_invalid_reading_keeps_the_confirmation(self):
        pol = policy(station_confirm_s=0.3)
        _, now = run(pol, CENTERED, ticks=2)
        pol.step(*MARK, now)
        invalid = pol.step(MARK[0], None, MARK[2], now + 0.1)
        self.assertEqual((invalid.state, invalid.speed_factor), (LineState.SENSOR_INVALID, 0.0))
        pol.step(*MARK, now + 0.2)
        self.assertEqual(pol.step(*MARK, now + 0.3).state, LineState.STATION)

    def test_long_invalid_gap_restarts_the_confirmation(self):
        pol = policy(station_confirm_s=0.3)
        _, now = run(pol, CENTERED, ticks=2)
        pol.step(*MARK, now)
        for k in range(1, 5):
            pol.step(None, None, None, now + 0.1 * k)
        self.assertEqual(pol.step(*MARK, now + 0.5).reason, "STATION_CONFIRMING")
        self.assertEqual(pol.step(*MARK, now + 0.6).state, LineState.FOLLOWING)
        self.assertEqual(pol.step(*MARK, now + 0.8).state, LineState.STATION)

    def test_blind_time_with_broken_candidates_stays_bounded(self):
        """Alternar «casi marca» y nada no alarga el avance a ciegas sin límite."""
        pol = policy(station_confirm_s=0.3, max_lost_s=0.5)
        _, now = run(pol, CENTERED, ticks=2)
        lost_at = now
        result = None
        for k in range(60):
            readings = (MARK[0], 600.0, MARK[2]) if k % 3 != 2 else FLOOR
            result = pol.step(*readings, now)
            if result.speed_factor == 0.0:
                break
            now = round(now + TICK, 6)
        self.assertEqual((result.state, result.reason), (LineState.LINE_LOST, "LINE_LOST_TIMEOUT"))
        self.assertLessEqual(now - lost_at, 0.5 + 0.3 + TICK + 1e-9)

    def test_cross_and_off_modes_unchanged(self):
        pol = policy(station_mode=StationMode.OFF)
        cmds, _ = run(pol, MARK, ticks=8)
        self.assertNotEqual(cmds[-1].state, LineState.STATION)


if __name__ == "__main__":
    unittest.main()
