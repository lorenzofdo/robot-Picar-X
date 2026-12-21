"""Pruebas de deteccion de precipicio (grises) y suelo oscuro (imagen)."""
import unittest

from robotica.camera_grabber import Frame
from robotica.floor_hazard import (CliffDetector, HazardCalibrationError, HazardLevel, HazardVerdict,
                                   dark_floor_ratio, floor_visual_verdict, frame_brightness, hole_threshold)
from robotica.grayscale_calibration import ChannelCalibration, GrayscaleCalibration, SurfaceStats


def stats(center, spread=5.0):
    return SurfaceStats.from_samples([center - spread, center, center + spread, center - 1, center + 1])


def channel(name, floor=1000.0, line=2000.0, mark=3000.0):
    return ChannelCalibration(name, stats(floor), stats(line), stats(mark) if mark else None)


def calibration(floor=1000.0, line=2000.0, mark=3000.0):
    return GrayscaleCalibration(*(channel(n, floor, line, mark) for n in ("A0", "A1", "A2")))


def solid(value, width=32, height=24):
    return Frame(width, height, bytes([value]) * (width * height * 3))


def half(top, bottom, width=32, height=32):
    rows = bytes([top]) * (width * 3 * (height // 2)) + bytes([bottom]) * (width * 3 * (height // 2))
    return Frame(width, height, rows)


class CliffDetectorBuildTests(unittest.TestCase):
    def test_threshold_is_half_floor_min_with_absolute_floor(self):
        self.assertEqual(hole_threshold(1000), 500)
        self.assertEqual(hole_threshold(100), 80)

    def test_builds_with_separable_calibration(self):
        det = CliffDetector.from_calibration(calibration())
        self.assertTrue(all(abs(t - 497.5) < 3 for t in det.thresholds))

    def test_line_below_hole_threshold_cannot_build(self):
        with self.assertRaisesRegex(HazardCalibrationError, "línea"):
            CliffDetector.from_calibration(calibration(line=300.0))

    def test_mark_below_hole_threshold_cannot_build(self):
        with self.assertRaisesRegex(HazardCalibrationError, "marca"):
            CliffDetector.from_calibration(calibration(mark=300.0))

    def test_floor_too_dark_cannot_build(self):
        with self.assertRaisesRegex(HazardCalibrationError, "suelo"):
            CliffDetector.from_calibration(calibration(floor=70.0, line=1500.0, mark=None))

    def test_invalid_required_rejected(self):
        with self.assertRaises(HazardCalibrationError):
            CliffDetector.from_calibration(calibration(), required=0)

    def test_without_mark_builds(self):
        CliffDetector.from_calibration(calibration(mark=None))


class CliffDetectorUpdateTests(unittest.TestCase):
    def setUp(self):
        self.det = CliffDetector.from_calibration(calibration())

    def run_seq(self, sequence):
        det, out = self.det, []
        for readings in sequence:
            det, verdict = det.update(readings)
            out.append(verdict.level)
        return det, out

    def test_floor_readings_are_none(self):
        _, out = self.run_seq([(1000, 1000, 1000)] * 3)
        self.assertEqual(out, [HazardLevel.NONE] * 3)

    def test_two_consecutive_low_triplets_stop(self):
        _, out = self.run_seq([(10, 20, 5), (10, 20, 5)])
        self.assertEqual(out, [HazardLevel.WARN, HazardLevel.STOP])

    def test_single_low_reading_never_stops(self):
        _, out = self.run_seq([(10, 10, 10), (1000, 1000, 1000)])
        self.assertEqual(out, [HazardLevel.WARN, HazardLevel.NONE])

    def test_streak_resets_after_clean_reading(self):
        _, out = self.run_seq([(10, 10, 10), (1000, 1000, 1000), (10, 10, 10)])
        self.assertEqual(out[-1], HazardLevel.WARN)

    def test_black_line_one_or_two_channels_never_stops(self):
        seq = [(10, 1000, 1000), (1000, 10, 1000), (10, 10, 1000), (1000, 10, 10)] * 3
        _, out = self.run_seq(seq)
        self.assertEqual(set(out), {HazardLevel.NONE})

    def test_mark_high_values_never_stops(self):
        _, out = self.run_seq([(3000, 3000, 3000)] * 4)
        self.assertEqual(set(out), {HazardLevel.NONE})

    def test_stop_persists_while_low(self):
        _, out = self.run_seq([(5, 5, 5)] * 4)
        self.assertEqual(out[1:], [HazardLevel.STOP] * 3)

    def test_boundary_equal_to_threshold_is_not_low(self):
        limit = self.det.thresholds[0]
        _, out = self.run_seq([(limit, limit, limit)] * 2)
        self.assertEqual(set(out), {HazardLevel.NONE})

    def test_invalid_readings_warn_and_reset(self):
        det, _ = self.det.update((10, 10, 10))
        det, v = det.update((None, 10, 10))
        self.assertEqual(v.level, HazardLevel.WARN)
        self.assertEqual(det.low_streak, 0)
        _, v = det.update((10, 10, 10))
        self.assertEqual(v.level, HazardLevel.WARN)

    def test_malformed_readings_warn(self):
        for bad in ((1, 2), (1, 2, 3, 4), (float("nan"), 1, 1), ("a", 1, 1), (True, 1, 1)):
            with self.subTest(bad=bad):
                self.assertEqual(self.det.update(bad)[1].level, HazardLevel.WARN)

    def test_detector_is_immutable(self):
        new, _ = self.det.update((1, 1, 1))
        self.assertEqual((self.det.low_streak, new.low_streak), (0, 1))
        with self.assertRaises(Exception):
            self.det.low_streak = 5  # type: ignore[misc]

    def test_stop_reason_mentions_cliff(self):
        det, _ = self.det.update((1, 1, 1))
        _, verdict = det.update((1, 1, 1))
        self.assertIn("CLIFF_DETECTED", verdict.reason)

    def test_custom_required_three(self):
        det = CliffDetector.from_calibration(calibration(), required=3)
        levels = []
        for _ in range(3):
            det, v = det.update((1, 1, 1))
            levels.append(v.level)
        self.assertEqual(levels, [HazardLevel.WARN, HazardLevel.WARN, HazardLevel.STOP])

    def test_verdict_frozen(self):
        with self.assertRaises(Exception):
            HazardVerdict(HazardLevel.NONE).level = HazardLevel.STOP  # type: ignore[misc]


class VisualTests(unittest.TestCase):
    def test_brightness_and_ratio_solid(self):
        self.assertAlmostEqual(frame_brightness(solid(100)), 100, delta=0.1)
        self.assertEqual(dark_floor_ratio(solid(10)), 1.0)
        self.assertEqual(dark_floor_ratio(solid(200)), 0.0)

    def test_half_dark_ratio(self):
        self.assertAlmostEqual(dark_floor_ratio(half(10, 200)), 0.5, delta=0.1)

    def test_bright_floor_is_none(self):
        self.assertEqual(floor_visual_verdict(solid(120)).level, HazardLevel.NONE)

    def test_black_image_warns_dark_never_stop(self):
        verdict = floor_visual_verdict(solid(0))
        self.assertEqual((verdict.level, verdict.reason), (HazardLevel.WARN, "IMAGEN_OSCURA"))

    def test_mostly_dark_floor_warns(self):
        verdict = floor_visual_verdict(half(10, 200), warn_ratio=0.4, dark_threshold=0)
        self.assertEqual(verdict.level, HazardLevel.WARN)

    def test_shadow_below_ratio_is_none(self):
        self.assertEqual(floor_visual_verdict(half(10, 200), dark_threshold=0).level, HazardLevel.NONE)

    def test_never_stop_for_any_brightness(self):
        for value in range(0, 256, 15):
            self.assertNotEqual(floor_visual_verdict(solid(value)).level, HazardLevel.STOP)

    def test_color_weights(self):
        pure_green = Frame(4, 4, bytes([0, 255, 0]) * 16)
        pure_blue = Frame(4, 4, bytes([0, 0, 255]) * 16)
        self.assertGreater(frame_brightness(pure_green), frame_brightness(pure_blue))

    def test_tiny_frame_works(self):
        self.assertEqual(dark_floor_ratio(Frame(1, 1, bytes(3))), 1.0)


class CliffMarginTests(unittest.TestCase):
    def line_cal(self, line_center, spread):
        chans = [ChannelCalibration(n, stats(1000.0), stats(line_center, spread), stats(3000.0))
                 for n in ("A0", "A1", "A2")]
        return GrayscaleCalibration(*chans)

    def test_line_minimum_not_mean_is_compared_with_the_threshold(self):
        # media 700 (> 497) pero la lectura mínima de la línea (500) no deja margen
        with self.assertRaisesRegex(HazardCalibrationError, "línea"):
            CliffDetector.from_calibration(self.line_cal(700.0, 200.0))

    def test_margin_below_20_percent_cannot_build(self):
        with self.assertRaisesRegex(HazardCalibrationError, "margen"):
            CliffDetector.from_calibration(self.line_cal(600.0, 40.0))  # mínimo ~558 vs umbral ~497: 12 %

    def test_margin_of_25_percent_builds(self):
        CliffDetector.from_calibration(self.line_cal(700.0, 40.0))  # mínimo ~658 vs 497: 32 %

    def test_margins_are_reported_per_channel(self):
        from robotica.floor_hazard import cliff_margins

        cal = self.line_cal(700.0, 40.0)
        detector = CliffDetector.from_calibration(cal)
        margins = cliff_margins(cal, detector)
        self.assertEqual(len(margins), 3)
        self.assertTrue(all(0.2 <= m < 2.0 for m in margins), margins)

    def test_invalid_reading_never_counts_towards_a_stop(self):
        det = CliffDetector.from_calibration(calibration())
        hole = (10.0, 10.0, 10.0)
        det, first = det.update(hole)
        det, bad = det.update((None, 10.0, 10.0))
        det, again = det.update(hole)
        self.assertEqual((first.level, bad.level, again.level),
                         (HazardLevel.WARN, HazardLevel.WARN, HazardLevel.WARN))
        self.assertEqual(det.low_streak, 1)

    def test_single_reading_required_stops_at_once(self):
        det = CliffDetector.from_calibration(calibration(), required=1)
        self.assertEqual(det.update((10.0, 10.0, 10.0))[1].level, HazardLevel.STOP)


if __name__ == "__main__":
    unittest.main()
