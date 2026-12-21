"""OdometryTracker: modelo de bicicleta, calibración lineal y snapshot inmutable; sin hardware."""

from __future__ import annotations

import dataclasses
import math
import tempfile
import unittest
from pathlib import Path

from robotica.odometry_tracker import (DEFAULT_REFERENCE_CM_S, LinearCalibration, OdometrySnapshot,
                                       OdometryTracker, SOURCE_ESTIMATED, WHEELBASE_CM, read_calibration_file)


class Clock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


def tracker(cm_s_at_1: float = 10.0, **kw):
    clock = Clock()
    return OdometryTracker(cm_per_s_at_speed=lambda s: s * cm_s_at_1, monotonic=clock, **kw), clock


def drive(trk, clock, speed, steer, armed, seconds, tick=0.1):
    """Manda el mismo comando cada ``tick`` s durante ``seconds`` s (y cierra el último ciclo)."""
    trk.update(speed, steer, armed)
    for _ in range(round(seconds / tick)):
        clock.t = round(clock.t + tick, 6)
        trk.update(speed, steer, armed)
    return trk.snapshot()


class ReverseTests(unittest.TestCase):
    def test_reverse_flag_integrates_backwards_and_counts_distance(self):
        trk, clock = tracker(10.0)
        trk.update(0.5, 0.0, True, reverse=True)
        clock.t += 1.0
        snap = trk.update(0.0, 0.0, False)
        self.assertAlmostEqual(snap.x, -5.0, places=3)
        self.assertAlmostEqual(snap.distancia_cm, 5.0, places=3)

    def test_reverse_with_right_steer_turns_the_opposite_way_than_forward(self):
        fwd, c1 = tracker(10.0)
        back, c2 = tracker(10.0)
        theta_fwd = drive(fwd, c1, 0.5, 20.0, True, 2.0).theta_deg
        snap = back.update(0.5, 20.0, True, reverse=True)
        for _ in range(20):
            c2.t = round(c2.t + 0.1, 6)
            back.update(0.5, 20.0, True, reverse=True)
        self.assertLess(theta_fwd, 0.0)
        self.assertAlmostEqual(back.snapshot().theta_deg, -theta_fwd, places=3)
        self.assertIsNotNone(snap)

    def test_default_ignores_negative_speed_as_before(self):
        trk, clock = tracker(10.0)
        trk.update(-0.5, 0.0, True)
        clock.t += 1.0
        self.assertEqual(trk.update(0.0, 0.0, False).x, 0.0)


class StraightAndTurnTests(unittest.TestCase):
    def test_straight_advances_along_x_with_scaled_speed(self):
        trk, clock = tracker(10.0)
        snap = drive(trk, clock, 0.5, 0.0, True, 4.0)  # 5 cm/s x 4 s
        self.assertAlmostEqual(snap.distancia_cm, 20.0, places=3)
        self.assertAlmostEqual(snap.x, 20.0, places=3)
        self.assertAlmostEqual(snap.y, 0.0, places=6)
        self.assertAlmostEqual(snap.theta_deg, 0.0, places=6)

    def test_right_steer_turns_clockwise_and_left_counterclockwise(self):
        right, clock_r = tracker(10.0)
        left, clock_l = tracker(10.0)
        snap_r = drive(right, clock_r, 1.0, 20.0, True, 2.0)
        snap_l = drive(left, clock_l, 1.0, -20.0, True, 2.0)
        expected = -math.degrees(10.0 * math.tan(math.radians(20.0)) / WHEELBASE_CM * 2.0)
        self.assertAlmostEqual(snap_r.theta_deg, expected, places=3)
        self.assertAlmostEqual(snap_l.theta_deg, -expected, places=3)
        self.assertLess(snap_r.y, 0.0)
        self.assertGreater(snap_l.y, 0.0)
        self.assertAlmostEqual(snap_r.distancia_cm, 20.0, places=3)

    def test_wheelbase_is_configurable(self):
        short, clock_s = tracker(10.0, wheelbase_cm=5.0)
        long_, clock_l = tracker(10.0, wheelbase_cm=20.0)
        self.assertGreater(abs(drive(short, clock_s, 1.0, 15.0, True, 1.0).theta_deg),
                           abs(drive(long_, clock_l, 1.0, 15.0, True, 1.0).theta_deg))


class StoppedTests(unittest.TestCase):
    def test_disarmed_motors_do_not_advance_even_with_speed(self):
        trk, clock = tracker()
        snap = drive(trk, clock, 0.5, 10.0, False, 3.0)
        self.assertEqual((snap.distancia_cm, snap.x, snap.y, snap.theta_deg), (0.0, 0.0, 0.0, 0.0))

    def test_zero_speed_does_not_advance_and_stop_closes_last_cycle(self):
        trk, clock = tracker(10.0)
        drive(trk, clock, 1.0, 0.0, True, 1.0)
        clock.t += 0.5
        trk.update(0.0, 0.0, False)  # el parado integra el ciclo anterior y deja de avanzar
        before = trk.snapshot()
        self.assertAlmostEqual(before.distancia_cm, 15.0, places=3)
        clock.t += 10.0
        self.assertEqual(trk.update(0.0, 0.0, False), before)

    def test_invalid_speed_or_steer_is_ignored_not_raised(self):
        trk, clock = tracker()
        for speed in (float("nan"), float("inf"), -1.0, "x"):
            trk.update(speed, 0.0, True)
            clock.t += 0.1
        trk.update(0.5, float("nan"), True)
        clock.t += 0.1
        self.assertAlmostEqual(trk.update(0.5, 0.0, True).theta_deg, 0.0)

    def test_long_gap_is_capped_instead_of_integrated_in_one_jump(self):
        trk, clock = tracker(10.0)
        trk.update(1.0, 0.0, True)
        clock.t += 120.0
        self.assertAlmostEqual(trk.update(1.0, 0.0, True).distancia_cm, 10.0, places=3)  # MAX_DT_S = 1 s

    def test_reset_returns_to_origin(self):
        trk, clock = tracker()
        drive(trk, clock, 1.0, 10.0, True, 2.0)
        trk.reset()
        snap = trk.snapshot()
        self.assertEqual((snap.x, snap.y, snap.theta_deg, snap.distancia_cm), (0.0, 0.0, 0.0, 0.0))


class CalibrationTests(unittest.TestCase):
    def test_linear_scaling_from_a_reference_measurement(self):
        calibration = LinearCalibration(reference_cm_s=6.0, at_speed=0.3)
        self.assertAlmostEqual(calibration(0.3), 6.0)
        self.assertAlmostEqual(calibration(0.6), 12.0)
        self.assertAlmostEqual(calibration(0.15), 3.0)
        self.assertEqual(calibration(-1.0), 0.0)

    def test_default_is_the_documented_conservative_estimate(self):
        clock = Clock()
        trk = OdometryTracker(monotonic=clock)
        snap = drive(trk, clock, 0.3, 0.0, True, 2.0)
        self.assertAlmostEqual(snap.distancia_cm, 2.0 * DEFAULT_REFERENCE_CM_S, places=3)

    def test_invalid_calibration_is_rejected(self):
        for kwargs in ({"reference_cm_s": 0.0}, {"reference_cm_s": float("nan")}, {"reference_cm_s": 500.0},
                       {"reference_cm_s": 5.0, "at_speed": 0.0}, {"reference_cm_s": 5.0, "at_speed": 1.5}):
            with self.assertRaises(ValueError, msg=str(kwargs)):
                LinearCalibration(**kwargs)
        with self.assertRaises(ValueError):
            OdometryTracker(wheelbase_cm=0.0)

    def test_read_calibration_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "velocidad_robot.txt"
            path.write_text("7,2500\n", encoding="utf-8")
            self.assertAlmostEqual(read_calibration_file(path), 7.25)
            for bad in ("", "abc\n", "-3\n", "nan\n", "9999\n"):
                path.write_text(bad, encoding="utf-8")
                with self.assertRaises(ValueError, msg=repr(bad)):
                    read_calibration_file(path)
            with self.assertRaises(ValueError):
                read_calibration_file(Path(tmp) / "no_existe.txt")


class SnapshotTests(unittest.TestCase):
    def test_snapshot_is_immutable_estimated_and_serializable(self):
        trk, clock = tracker(10.0)
        snap = drive(trk, clock, 1.0, 0.0, True, 1.0)
        self.assertIsInstance(snap, OdometrySnapshot)
        self.assertEqual(snap.fuente, SOURCE_ESTIMATED)
        with self.assertRaises(dataclasses.FrozenInstanceError):
            snap.x = 5.0  # type: ignore[misc]
        data = snap.to_dict()
        self.assertEqual(set(data), {"x", "y", "theta_deg", "distancia_cm", "fuente"})
        self.assertEqual(data["fuente"], "estimada")
        self.assertEqual(snap.pos_cm, (10.0, 0.0))
        drive(trk, clock, 1.0, 0.0, True, 1.0)
        self.assertAlmostEqual(snap.distancia_cm, 10.0, places=3)  # la copia vieja no cambia


if __name__ == "__main__":
    unittest.main()
