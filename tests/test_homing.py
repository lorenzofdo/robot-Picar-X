"""Pruebas sintéticas de vuelta al origen sin hardware."""

import unittest

from robotica.homing import HomingPolicy, plan_home
from robotica.occupancy_grid import OccupancyGrid, Pose


class HomingTests(unittest.TestCase):
    def test_astar_vuelve_al_origen_esquivando_obstaculo(self) -> None:
        grid = OccupancyGrid(100, 100)
        grid.mark_low_obstacle(Pose(40, 50, 0), 5)
        result = plan_home(Pose(80, 50, 0), grid)
        self.assertTrue(result.should_return)
        self.assertGreater(len(result.waypoints), 1)
        self.assertEqual(result.reason, "RUTA_ENCONTRADA")

    def test_muro_completo_devuelve_no_ruta(self) -> None:
        grid = OccupancyGrid(50, 50)
        for y in range(0, 50, 5):
            grid.mark_low_obstacle(Pose(25, y, 0), 1)
        result = plan_home(Pose(45, 25, 0), grid, robot_radius_cm=0)
        self.assertFalse(result.should_return)
        self.assertEqual(result.reason, "NO_RUTA")

    def test_politica_dispara_por_bateria_tiempo_u_operador(self) -> None:
        policy = HomingPolicy(max_mission_s=30)
        self.assertEqual(policy.decide("BAJA", 1, False).reason, "BATERIA_BAJA")
        self.assertEqual(policy.decide("OK", 31, False).reason, "TIEMPO_AGOTADO")
        self.assertEqual(policy.decide("OK", 1, True).reason, "OPERADOR_SOLICITA_VUELTA")
        self.assertFalse(policy.decide("OK", 1, False).should_return)


if __name__ == "__main__":
    unittest.main()
