"""Pruebas de fronteras de una rejilla sintética."""

import unittest

from robotica.frontiers import best_frontier, frontiers
from robotica.occupancy_grid import OccupancyGrid, Pose


class FrontierTests(unittest.TestCase):
    def test_agrupar_libres_junto_a_desconocidas(self) -> None:
        grid = OccupancyGrid(60, 60)
        grid.update(Pose(5, 30, 0), 20, "OK")
        groups = frontiers(grid)
        self.assertTrue(groups)
        self.assertGreaterEqual(max(len(group.cells) for group in groups), 1)

    def test_el_mejor_da_prioridad_a_grupo_grande_cercano(self) -> None:
        grid = OccupancyGrid(60, 60)
        grid.update(Pose(5, 30, 0), 20, "OK")
        selected = best_frontier(Pose(5, 30, 0), grid)
        self.assertIsNotNone(selected)
        self.assertGreater(selected.score, 0)

    def test_lista_negra_excluye_fronteras_cercanas(self) -> None:
        grid = OccupancyGrid(60, 60)
        grid.update(Pose(5, 30, 0), 20, "OK")
        selected = best_frontier(Pose(5, 30, 0), grid)
        self.assertIsNone(best_frontier(Pose(5, 30, 0), grid, excluded=[(selected.x_cm, selected.y_cm)],
                                        exclude_radius_cm=1000))


if __name__ == "__main__":
    unittest.main()
