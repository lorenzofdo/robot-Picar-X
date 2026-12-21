"""Pruebas del histograma polar (VFH+ simplificado)."""

import math
import unittest

from robotica.polar_histogram import _relative_points, arc_reach, free_side

POSE = (0.0, 0.0, 0.0)


def wall(x0, y0, x1, y1, n=30):
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


class ArcReachTests(unittest.TestCase):
    def reach(self, pts, side):  # noqa: ANN001, ANN201
        return arc_reach(_relative_points(pts, POSE, 80.0), side)

    def test_sin_obstaculos_recorre_todo(self) -> None:
        self.assertEqual(self.reach([], 1), 45.0)

    def test_pared_pegada_delante_deja_recorrido_corto(self) -> None:
        self.assertLess(self.reach(wall(30, -40, 30, 40), 1), 12.0)

    def test_pared_a_un_lado_acorta_solo_ese_arco(self) -> None:
        pts = wall(-20, 22, 80, 22)  # pared a la derecha (y > 0)
        self.assertLess(self.reach(pts, 1), self.reach(pts, -1))

    def test_pared_cercana_lateral_pegada_a_la_trayectoria_da_cero(self) -> None:
        self.assertEqual(self.reach(wall(0, 10, 40, 10), 1), 0.0)


class FreeSideArcTests(unittest.TestCase):
    def test_elige_el_lado_cuyo_arco_cabe_mas_lejos(self) -> None:
        # pared delante-izquierda y muro lateral izquierdo: el arco derecho cabe mucho más
        pts = wall(30, -45, 30, -14) + wall(5, -22, 30, -22)
        self.assertEqual(free_side(pts, POSE, arcs=True), 1)

    def test_sin_salida_hacia_delante_es_cero(self) -> None:
        self.assertEqual(free_side(wall(28, -45, 28, 45), POSE, arcs=True), 0)


class PolarHistogramTests(unittest.TestCase):
    def test_vacio_es_none(self) -> None:
        self.assertIsNone(free_side([], POSE))
        self.assertIsNone(free_side([(500.0, 0.0)], POSE))  # fuera de radio
        self.assertIsNone(free_side(None, POSE))

    def test_rincon_en_u_es_cero(self) -> None:
        pts = wall(0, -30, 60, -30) + wall(0, 30, 60, 30) + wall(60, -30, 60, 30)
        self.assertEqual(free_side(pts, POSE), 0)

    def test_pared_a_la_derecha_gira_a_la_izquierda(self) -> None:
        self.assertEqual(free_side(wall(-50, 25, 100, 25), POSE), -1)

    def test_pared_a_la_izquierda_gira_a_la_derecha(self) -> None:
        self.assertEqual(free_side(wall(-50, -25, 100, -25), POSE), 1)

    def test_pared_delante_con_hueco_a_la_izquierda(self) -> None:
        pts = wall(40, -5, 40, 60)  # y positivo = derecha
        self.assertEqual(free_side(pts, POSE), -1)

    def test_respeta_el_rumbo(self) -> None:
        pts = wall(25, -50, 25, 100)  # pared en x=25; robot mira a +y (90 deg): pared a su izquierda
        self.assertEqual(free_side(pts, (0.0, 0.0, 90.0)), 1)

    def test_entradas_raras(self) -> None:
        self.assertIsNone(free_side([(math.nan, 1.0), (1.0, math.inf)], POSE))
        self.assertIsNone(free_side([(10.0, 0.0)], (math.nan, 0.0, 0.0)))
        self.assertIsNone(free_side([(10.0, 0.0)], None))
        self.assertIsNone(free_side([("a", 1)], POSE))

    def test_acepta_generador(self) -> None:
        self.assertEqual(free_side((p for p in wall(-50, 25, 100, 25)), POSE), -1)


if __name__ == "__main__":
    unittest.main()
