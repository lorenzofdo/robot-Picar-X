"""Pruebas del recorrido de cobertura en zigzag."""

import unittest

from robotica.coverage_planner import CoveragePlanner, Waypoint
from robotica.occupancy_grid import OccupancyGrid, Pose, Zone


class CoveragePlannerTests(unittest.TestCase):
    def test_zigzag_cubre_el_90_por_ciento_por_bandas(self) -> None:
        zone = Zone("A", 0, 0, 100, 100)
        path = CoveragePlanner(camera_width_cm=25, margin_cm=5).plan(zone)
        bands = {round(point.y_cm) for point in path}
        self.assertGreaterEqual(len(bands) * 25 * 100 / 10_000, 0.9)

    def test_omite_waypoint_ocupado_y_avanza_al_siguiente(self) -> None:
        grid = OccupancyGrid(100, 100)
        grid.mark_low_obstacle(Pose(0, 10, 0), 10)
        path = (Waypoint(10, 10), Waypoint(40, 10))
        planner = CoveragePlanner()
        replanned = planner.replan(path, grid)
        self.assertEqual(replanned, (Waypoint(40, 10),))
        self.assertEqual(planner.next_waypoint(Pose(0, 0, 0), replanned, set()), Waypoint(40, 10))


if __name__ == "__main__":
    unittest.main()
