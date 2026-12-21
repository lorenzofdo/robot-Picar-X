"""Pruebas sintéticas de la geometría píxel-suelo."""

import unittest

from robotica.floor_projection import CameraCalibration, Mark, fit_from_marks


class FloorProjectionTests(unittest.TestCase):
    def setUp(self) -> None:
        self.camera = CameraCalibration(320, 240, 18.0, 70.0, 55.0, tilt_offset_deg=0.0)

    def test_ida_y_vuelta_mantiene_error_menor_a_un_cm(self) -> None:
        for point in ((50.0, 0.0), (70.0, 20.0), (90.0, -15.0)):
            pixel = self.camera.floor_to_pixel(*point, pan_deg=0, tilt_deg=-30)
            self.assertIsNotNone(pixel)
            floor = self.camera.pixel_to_floor(*pixel, pan_deg=0, tilt_deg=-30)
            self.assertAlmostEqual(floor[0], point[0], delta=1.0)
            self.assertAlmostEqual(floor[1], point[1], delta=1.0)

    def test_rechaza_pixel_por_encima_del_horizonte(self) -> None:
        self.assertIsNone(self.camera.pixel_to_floor(160, 0, pan_deg=0, tilt_deg=-5))

    def test_ajusta_marcas_con_ruido(self) -> None:
        true_camera = CameraCalibration(320, 240, 20.0, 70.0, 55.0, tilt_offset_deg=2.0)
        marks = []
        for index, point in enumerate(((50, 0), (65, 8), (80, -10), (100, 15), (120, -12))):
            u, v = true_camera.floor_to_pixel(*point, pan_deg=0, tilt_deg=-30)
            marks.append(Mark(u + (index % 2), v - (index % 3), *point))
        fitted = fit_from_marks(marks, width=320, height=240, hfov_deg=70, vfov_deg=55,
                                initial_height_cm=16, initial_tilt_offset_deg=0, tilt_deg=-30)
        self.assertLess(fitted.mean_error_cm, 3.0)
        self.assertAlmostEqual(fitted.calibration.height_cm, 20.0, delta=3.0)


if __name__ == "__main__":
    unittest.main()
