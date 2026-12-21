"""Pruebas del mundo simulado de búsqueda y de sus dobles."""

from __future__ import annotations

import unittest

from robotica.search_sim import Rect, SearchWorld, SearchWorldConfig, SimResidue
from robotica.search_sim_ai import SimFrameClassifier, sim_photo_classifier
from robotica.vision_obstacle import VisionFreeSpace


class Clock:
    t = 0.0

    def __call__(self) -> float:
        return self.t


def world(**kw) -> tuple[SearchWorld, Clock]:  # noqa: ANN003
    clock = Clock()
    return SearchWorld(SearchWorldConfig(**kw), clock=clock), clock


class SearchWorldTests(unittest.TestCase):
    def test_textura_reproducible_cambia_al_avanzar(self) -> None:
        w, clock = world(invalid_prob=0.0, floor_texture="moteado")
        first = w.grab_frame()
        w.drive_forward(0.5)
        clock.t += 1.0
        second = w.grab_frame()
        self.assertNotEqual(first.rgb, second.rgb)

    def test_textura_moteada_difiere_de_liso_con_la_misma_pose(self) -> None:
        liso, _ = world(invalid_prob=0.0)
        moteado, _ = world(invalid_prob=0.0, floor_texture="moteado")
        self.assertEqual(SearchWorldConfig().floor_texture, "liso")
        self.assertNotEqual(liso.grab_frame().rgb, moteado.grab_frame().rgb)

    def test_contacto_hace_derivar_odometria_sin_avance_real(self) -> None:
        w, clock = world(tall=(Rect(30, -20, 40, 20),), invalid_prob=0.0)
        w.drive_forward(1.0)
        for _ in range(20):
            clock.t += 0.1
            w.update()
        self.assertGreater(w.odometry_cm, w.travelled_cm)

    def test_ultrasonido_ve_la_pared_y_el_obstaculo_alto(self) -> None:
        w, _ = world(tall=(Rect(100, -10, 110, 10),))
        self.assertAlmostEqual(w.read_distance(), 100.0, delta=1.0)
        w, _ = world()
        self.assertIsNone(w.read_distance())  # la pared está a 370 cm: fuera de alcance (300)

    def test_obstaculo_bajo_solo_lo_ve_la_camara(self) -> None:
        w, _ = world(low=(Rect(40, -10, 55, 10),))
        self.assertIsNone(w.read_distance())
        frame = w.grab_frame()
        space = VisionFreeSpace()
        empty, _ = world()
        space.calibrate(empty.grab_frame())
        self.assertTrue(space.assess(frame).blocked)

    def test_fallos_del_ultrasonido_por_probabilidad_y_por_tramo(self) -> None:
        w, _ = world(tall=(Rect(100, -10, 110, 10),), invalid_prob=1.0)
        self.assertIsNone(w.read_distance())
        w, _ = world(tall=(Rect(100, -10, 110, 10),), blackouts=(Rect(-5, -5, 5, 5),))
        self.assertIsNone(w.read_distance())

    def test_choque_detiene_el_robot_y_se_cuenta(self) -> None:
        w, clock = world(tall=(Rect(30, -20, 40, 20),), accelerate=1.0)
        w.drive_forward(1.0)
        for _ in range(100):
            clock.t += 0.1
            w.update()
        self.assertGreater(w.collisions, 0)
        self.assertLess(w.pose()[0], 40.0)

    def test_direccion_positiva_gira_a_la_derecha(self) -> None:
        w, clock = world()
        w.set_steering(25.0)
        w.drive_forward(0.5)
        for _ in range(20):
            clock.t += 0.1
        self.assertLess(w.pose()[2], 0.0)  # rumbo matemático negativo = a la derecha

    def test_marcha_atras_y_orden_invalida(self) -> None:
        w, clock = world(start=(100.0, 0.0, 0.0))
        w.drive_backward(0.3)
        clock.t += 1.0
        self.assertLess(w.pose()[0], 100.0)
        with self.assertRaises(ValueError):
            w.drive_forward(1.5)


class SimDoublesTests(unittest.TestCase):
    def test_residuo_claro_y_dudoso_en_el_clasificador_local(self) -> None:
        for dubious, expected in ((False, 0.93), (True, 0.58)):
            w, _ = world(residues=(SimResidue(60.0, 0.0, "metal", dubious),))
            result = sim_photo_classifier(w)(None)  # type: ignore[arg-type]
            self.assertEqual(result.category, "metal")
            self.assertAlmostEqual(result.confidence, expected)

    def test_clasificador_de_fotogramas_detecta_el_residuo_delante(self) -> None:
        w, _ = world(residues=(SimResidue(60.0, 0.0, "plastico"),))
        self.assertEqual(SimFrameClassifier(w)(w.grab_frame()).category, "plastico")
        empty, _ = world()
        self.assertEqual(SimFrameClassifier(empty)(empty.grab_frame()).category, "sin_residuo")


if __name__ == "__main__":
    unittest.main()
