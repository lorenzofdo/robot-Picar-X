"""Pruebas de localización y fusión de avistamientos sintéticos."""

import unittest

from robotica.floor_projection import CameraCalibration
from robotica.residue_locator import MapPose, merge_sightings, locate_residue


class ResidueLocatorTests(unittest.TestCase):
    def setUp(self) -> None:
        self.camera = CameraCalibration(320, 240, 20, 70, 55)

    def test_localiza_en_mapa_con_y_hacia_derecha(self) -> None:
        pixel = self.camera.floor_to_pixel(60, 15, pan_deg=0, tilt_deg=-30)
        sighting = locate_residue(pixel[0], pixel[1], 0, -30, MapPose(100, 50, 0), self.camera, 4)
        self.assertAlmostEqual(sighting.x_cm, 160, delta=1)
        self.assertAlmostEqual(sighting.y_cm, 65, delta=1)
        self.assertGreater(sighting.uncertainty_cm, 4)

    def test_rumbo_90_horario_mira_a_y_y_su_derecha_es_x_negativo(self) -> None:
        # Robot en (100, 50) mirando a +y (a la derecha del mapa); objeto 60 cm delante y 15 a su derecha.
        pixel = self.camera.floor_to_pixel(60, 15, pan_deg=0, tilt_deg=-30)
        sighting = locate_residue(pixel[0], pixel[1], 0, -30, MapPose(100, 50, 90), self.camera, 4)
        self.assertAlmostEqual(sighting.x_cm, 85, delta=1)   # 100 - 15
        self.assertAlmostEqual(sighting.y_cm, 110, delta=1)  # 50 + 60

    def test_rumbo_180_invierte_adelante_y_derecha(self) -> None:
        pixel = self.camera.floor_to_pixel(60, 15, pan_deg=0, tilt_deg=-30)
        sighting = locate_residue(pixel[0], pixel[1], 0, -30, MapPose(100, 50, 180), self.camera, 4)
        self.assertAlmostEqual(sighting.x_cm, 40, delta=1)
        self.assertAlmostEqual(sighting.y_cm, 35, delta=1)

    def test_fusiona_cercanas_y_separa_lejanas(self) -> None:
        camera = self.camera
        first = locate_residue(*camera.floor_to_pixel(50, 0, pan_deg=0, tilt_deg=-30), 0, -30, MapPose(0, 0, 0), camera, 2)
        second = locate_residue(*camera.floor_to_pixel(52, 2, pan_deg=0, tilt_deg=-30), 0, -30, MapPose(0, 0, 0), camera, 2)
        merged, same = merge_sightings((first, second), threshold_cm=10)
        self.assertTrue(same)
        self.assertAlmostEqual(merged.x_cm, 51, delta=2)


if __name__ == "__main__":
    unittest.main()
