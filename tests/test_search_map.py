"""Pruebas del adaptador de mapa de búsqueda."""

import math
import time
import unittest
from unittest import mock

from robotica.search_map import SearchMap


def cell_state(sm, x, y):
    for cx, cy, state in sm.to_json()["cells"]:
        if abs(cx - x) <= sm.cell_cm / 2 and abs(cy - y) <= sm.cell_cm / 2:
            return state
    return 0


class CliffPinTests(unittest.TestCase):
    """El precipicio queda como ocupado y los rayos libres posteriores no lo borran (fronteras y A* lo evitan)."""

    def test_precipicio_ocupado_delante_de_la_pose_y_aguanta_rayos_libres(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        sm.mark_cliff((0.0, 0.0, 0.0), 20.0)
        self.assertTrue(any(abs(x - 20.0) <= 10 and abs(y) <= 15 for x, y in sm.occupied_points()))
        for _ in range(30):  # un eco largo y bueno atraviesa la celda: sin anclaje la liberaría
            sm.update((-30.0, 0.0, 0.0), 150.0, "OK")
        self.assertTrue(any(abs(x - 20.0) <= 10 and abs(y) <= 15 for x, y in sm.occupied_points()))
        self.assertNotIn((25, 5), sm.free_points())
        self.assertIn((25, 5), sm.occupied_points())

    def test_entradas_raras_no_lanzan_ni_marcan(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        for pose, ahead in (("x", 20.0), ((0.0, 0.0), 20.0), ((0.0, 0.0, 0.0), float("nan")), ((0.0, 0.0, 0.0), -3.0)):
            sm.mark_cliff(pose, ahead)
        self.assertEqual(sm.occupied_points(), [])

    def test_tope_de_celdas_ancladas(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        for i in range(500):
            sm.mark_cliff((float(i % 40) * 10 - 200, float(i // 40) * 10 - 50, 0.0), 20.0)
        self.assertLessEqual(len(sm._pinned), 64)  # noqa: SLF001

class CellListsTests(unittest.TestCase):
    """C2: acceso eficiente a las celdas (sin construir el JSON completo) con el mismo resultado que ``to_json``."""

    def filled(self) -> SearchMap:
        sm = SearchMap(1000, 1000, 10)
        sm.update((0.0, 0.0, 90.0), 50.0, "OK")
        sm.update((0.0, 0.0, 0.0), 120.0, "OK")
        sm.mark_low_obstacle((0.0, 0.0, 200.0), 40.0)
        return sm

    def test_ocupadas_y_libres_coinciden_con_to_json(self) -> None:
        sm = self.filled()
        cells = sm.to_json(10 ** 9)["cells"]
        self.assertEqual(sorted(sm.occupied_points()), sorted((x, y) for x, y, s in cells if s == 1))
        self.assertEqual(sorted(sm.free_points()), sorted((x, y) for x, y, s in cells if s == -1))

    def test_no_construye_el_json(self) -> None:
        sm = self.filled()
        with mock.patch.object(sm, "to_json", side_effect=AssertionError("no debe usarse")):
            self.assertTrue(sm.occupied_points())
            self.assertTrue(sm.free_points())

    def test_mapa_vacio(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        self.assertEqual((sm.occupied_points(), sm.free_points()), ([], []))


class SearchMapTests(unittest.TestCase):
    def test_obstaculo_hacia_y_positivo(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        sm.update((0.0, 0.0, 90.0), 50.0, "OK")
        self.assertEqual(cell_state(sm, 0, 50), 1)
        self.assertEqual(cell_state(sm, 50, 0), 0)
        self.assertEqual(cell_state(sm, 0, 20), -1)

    def test_obstaculo_hacia_delante_y_atras_del_origen(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        sm.update((0.0, 0.0, 180.0), 50.0, "OK")  # mira a -x: coordenadas negativas
        self.assertEqual(cell_state(sm, -50, 0), 1)

    def test_obstaculo_bajo(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        sm.mark_low_obstacle((0.0, 0.0, 0.0), 40.0)
        self.assertEqual(cell_state(sm, 40, 0), 1)

    def test_explorado_crece(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        self.assertEqual(sm.explored_fraction(), 0.0)
        sm.update((0.0, 0.0, 0.0), 200.0, "OK")
        self.assertGreater(sm.explored_fraction(), 0.0)

    def test_frontera_relativa_al_rumbo(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        sm.update((0.0, 0.0, 90.0), 150.0, "OK")  # pasillo hacia +y (derecha)
        rel = sm.frontier_heading((0.0, 0.0, 0.0), 0.0)  # robot mirando a +x
        self.assertIsNotNone(rel)
        self.assertTrue(-180 < rel <= 180)
        self.assertGreater(rel, 0)  # frontera a la derecha -> positivo
        rel2 = sm.frontier_heading((0.0, 0.0, 90.0), 0.1)
        self.assertLess(abs(rel2), 30)

    def test_sin_fronteras_none(self) -> None:
        self.assertIsNone(SearchMap(1000, 1000, 10).frontier_heading((0.0, 0.0, 0.0), 0.0))

    def test_lista_negra_por_falta_de_progreso(self) -> None:
        sm = SearchMap(1000, 1000, 10, progress_timeout_s=10.0)
        sm.update((0.0, 0.0, 0.0), 150.0, "OK")
        pose = (0.0, 0.0, 0.0)
        first = sm.frontier_heading(pose, 0.0)
        self.assertIsNotNone(first)
        self.assertEqual(sm.frontier_heading(pose, 5.0), first)
        # sin progreso tras el timeout: la frontera pasa a la lista negra
        sm.frontier_heading(pose, 11.0)
        self.assertGreaterEqual(sm.to_json()["blacklist"], 1)

    def test_entradas_raras_no_lanzan(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        for pose in (None, (math.nan, 0, 0), (0, 0), "x"):
            sm.update(pose, 50.0, "OK")
            sm.mark_low_obstacle(pose, 50.0)
            self.assertIsNone(sm.frontier_heading(pose, 0.0))
        for dist in (None, math.nan, math.inf, -3.0, "x"):
            sm.update((0.0, 0.0, 0.0), dist, "OK")
            sm.mark_low_obstacle((0.0, 0.0, 0.0), dist)
        sm.update((0.0, 0.0, 0.0), 50.0, None)
        self.assertEqual(sm.to_json()["cells"], [])

    def test_fuera_del_area_se_ignora(self) -> None:
        sm = SearchMap(200, 200, 10)
        sm.update((5000.0, 0.0, 0.0), 50.0, "OK")
        self.assertEqual(sm.to_json()["cells"], [])

    def test_json_acotado(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        for h in range(0, 360, 5):
            sm.update((0.0, 0.0, float(h)), 400.0, "OK")
        self.assertLessEqual(len(sm.to_json(max_cells=300)["cells"]), 300)

    def test_rendimiento_update(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        start = time.perf_counter()
        for i in range(200):
            sm.update((i % 50 * 5.0, 0.0, i * 7.0 % 360), 150.0, "OK")
        per_call_ms = (time.perf_counter() - start) * 1000 / 200
        print(f"\nupdate: {per_call_ms:.3f} ms/llamada")
        self.assertLess(per_call_ms, 2.0)

    def test_rendimiento_frontier_con_cache(self) -> None:
        sm = SearchMap(1000, 1000, 10)
        sm.update((0.0, 0.0, 0.0), 300.0, "OK")
        start = time.perf_counter()
        for i in range(100):
            sm.frontier_heading((0.0, 0.0, 0.0), i * 0.02)
        print(f"frontier: {(time.perf_counter() - start) * 10:.3f} ms/llamada")


class SeleccionAcotadaTests(unittest.TestCase):
    def test_muchas_fronteras_inalcanzables_tiempo_acotado(self) -> None:
        sm = SearchMap(1000, 1000, 10, progress_timeout_s=0.0)  # cualquier frontera caduca de inmediato
        for k in range(36):
            sm.update((0.0, 0.0, k * 10.0), 150.0, "OK")
        pose = (0.0, 0.0, 0.0)
        sm.frontier_heading(pose, 0.0)
        started = time.perf_counter()
        sm.frontier_heading(pose, 100.0)
        self.assertLess(time.perf_counter() - started, 1.0)
        self.assertLessEqual(sm.to_json()["blacklist"], 10)  # tope por llamada, no ~200 recalculos


if __name__ == "__main__":
    unittest.main()
