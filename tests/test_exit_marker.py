import unittest

from robotica.exit_marker import detect_exit_marker


def image_with_square(width=80, height=60, left=30, top=20, size=12):
    image = [[255] * width for _ in range(height)]
    for y in range(top, top + size):
        for x in range(left, left + size): image[y][x] = 0
    return image


class ExitMarkerTests(unittest.TestCase):
    def test_detects_centered_square_with_distance(self):
        result = detect_exit_marker(image_with_square(left=34), focal_px=120)
        self.assertTrue(result.visible); self.assertLess(abs(result.relative_angle_deg), 3)
        self.assertAlmostEqual(result.distance_cm, 120.0, places=1)

    def test_reports_marker_left_with_negative_angle(self):
        result = detect_exit_marker(image_with_square(left=8), focal_px=120)
        self.assertTrue(result.visible); self.assertLess(result.relative_angle_deg, 0)

    def test_refuses_narrow_dark_line(self):
        self.assertFalse(detect_exit_marker([[0] for _ in range(20)]).visible)
