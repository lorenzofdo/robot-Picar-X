"""Correcciones sintéticas de deriva mediante marcas conocidas."""

import unittest

from robotica.landmark_correction import Landmark, LandmarkCorrector, PoseEstimate


class LandmarkCorrectionTests(unittest.TestCase):
    def test_cruce_gris_reduce_error_de_eje_mas_del_cincuenta_por_ciento(self) -> None:
        corrector = LandmarkCorrector((Landmark("cinta-x", "x", 100.0),), max_jump_cm=30)
        pose = PoseEstimate(120, 5, 0, 10)
        correction = corrector.observe_gray_crossing(pose, 0.9)
        self.assertIsNotNone(correction)
        self.assertLess(abs(correction.corrected.x_cm - 100), abs(pose.x_cm - 100) / 2)

    def test_rechaza_salto_incoherente_y_corrige_marca_camara(self) -> None:
        corrector = LandmarkCorrector((Landmark("cruce", "y", 30.0),), max_jump_cm=15)
        self.assertIsNone(corrector.observe_gray_crossing(PoseEstimate(0, 90, 0, 5), 1.0))
        correction = corrector.observe_camera_mark(PoseEstimate(0, 42, 0, 5), "cruce", 0.8)
        self.assertIsNotNone(correction)
        self.assertLess(correction.corrected.y_cm, 42)

    def test_incertidumbre_no_baja_del_suelo(self) -> None:
        corrector = LandmarkCorrector((Landmark("cinta-x", "x", 100.0),), max_jump_cm=30)
        correction = corrector.observe_gray_crossing(PoseEstimate(110, 0, 0, 10), 1.0)
        self.assertGreaterEqual(correction.corrected.uncertainty_cm, 2.0)


if __name__ == "__main__":
    unittest.main()
