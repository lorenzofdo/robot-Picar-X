"""Pruebas del patrón de barrido de la cámara."""
import itertools
import unittest

from robotica.floor_scan import Pose, ScanConfig, ScanPattern


class ScanConfigTests(unittest.TestCase):
    def test_defaults(self):
        cfg = ScanConfig()
        self.assertEqual((cfg.tilt_deg, cfg.pan_positions, cfg.dwell_s, cfg.fixed_pan_above_speed),
                         (-30.0, (-30.0, 0.0, 30.0, 0.0), 0.6, 0.5))

    def test_is_frozen(self):
        with self.assertRaises(Exception):
            ScanConfig().tilt_deg = 0  # type: ignore[misc]

    def test_invalid_values_rejected(self):
        bad = [dict(tilt_deg=float("nan")), dict(tilt_deg=120), dict(tilt_deg=True),
               dict(pan_positions=()), dict(pan_positions=[0.0]), dict(pan_positions=(0.0, 200.0)),
               dict(pan_positions=(float("inf"),)), dict(dwell_s=0), dict(dwell_s=-1),
               dict(dwell_s=99), dict(dwell_s=float("nan")), dict(fixed_pan_above_speed=-0.1),
               dict(fixed_pan_above_speed=float("nan"))]
        for kwargs in bad:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                ScanConfig(**kwargs)

    def test_boundaries_accepted(self):
        ScanConfig(tilt_deg=-90, pan_positions=(90.0,), dwell_s=10, fixed_pan_above_speed=0)


class ScanPatternTests(unittest.TestCase):
    def test_cycles_pan_positions_at_low_speed(self):
        poses = list(itertools.islice(ScanPattern().poses(0.2), 6))
        self.assertEqual([p.pan_deg for p in poses], [-30, 0, 30, 0, -30, 0])
        self.assertTrue(all(p.tilt_deg == -30 and p.dwell_s == 0.6 for p in poses))

    def test_poses_unpack_as_tuple(self):
        pan, tilt, dwell = next(ScanPattern().poses(0.0))
        self.assertEqual((pan, tilt, dwell), (-30, -30, 0.6))
        self.assertIsInstance(Pose(0, 0, 1), tuple)

    def test_fast_speed_fixes_pan_zero(self):
        poses = list(itertools.islice(ScanPattern().poses(0.8), 5))
        self.assertTrue(all(p.pan_deg == 0.0 for p in poses))

    def test_threshold_is_strict(self):
        pattern = ScanPattern()
        self.assertFalse(pattern.is_fixed(0.5))
        self.assertTrue(pattern.is_fixed(0.5001))

    def test_negative_speed_uses_magnitude(self):
        self.assertTrue(ScanPattern().is_fixed(-0.9))

    def test_unknown_speed_is_fixed(self):
        pattern = ScanPattern()
        for speed in (None, float("nan")):
            self.assertTrue(pattern.is_fixed(speed))
            self.assertEqual(pattern.pose_at(1, speed).pan_deg, 0.0)

    def test_pose_at_is_stateless_and_wraps(self):
        pattern = ScanPattern(ScanConfig(pan_positions=(10.0, -10.0)))
        self.assertEqual([pattern.pose_at(i, 0).pan_deg for i in (0, 1, 2, 3, 101)], [10, -10, 10, -10, -10])

    def test_speed_change_mid_scan(self):
        pattern = ScanPattern()
        self.assertEqual(pattern.pose_at(0, 0.1).pan_deg, -30)
        self.assertEqual(pattern.pose_at(1, 2.0).pan_deg, 0)
        self.assertEqual(pattern.pose_at(2, 0.1).pan_deg, 30)


if __name__ == "__main__":
    unittest.main()
