"""Escenarios sintéticos para la rejilla de ocupación."""

import unittest

from robotica.occupancy_grid import OccupancyGrid, Pose, Zone


class OccupancyGridTests(unittest.TestCase):
    def test_pared_deja_libre_el_pasillo_y_ocupa_el_impacto(self) -> None:
        grid = OccupancyGrid(100, 100)
        grid.update(Pose(10, 50, 0), 30, "OK")
        self.assertTrue(grid.is_free(25, 50))
        self.assertTrue(grid.is_occupied(40, 50))

    def test_lectura_invalida_no_inventa_espacio_libre(self) -> None:
        grid = OccupancyGrid(100, 100)
        grid.update(Pose(10, 50, 0), None, "SIN_DATO")
        self.assertFalse(grid.is_free(25, 50))
        self.assertFalse(grid.is_occupied(25, 50))

    def test_pasillo_y_serializacion_conservan_cobertura(self) -> None:
        grid = OccupancyGrid(100, 100)
        for x in (10, 20, 30):
            grid.update(Pose(x, 50, 0), 20, "OK")
        zone = Zone("pasillo", 0, 0, 50, 100)
        restored = OccupancyGrid.from_json(grid.to_json())
        self.assertGreater(restored.explored_fraction(zone), 0.01)
        self.assertTrue(restored.is_occupied(50, 50))

    def test_obstaculo_bajo_de_camara_ocupa_celda(self) -> None:
        grid = OccupancyGrid(100, 100)
        grid.mark_low_obstacle(Pose(10, 10, 0), 15)
        self.assertTrue(grid.is_occupied(25, 10))


if __name__ == "__main__":
    unittest.main()
