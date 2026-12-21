"""Pruebas de seguimiento puro con un integrador bicicleta mínimo."""

import math
import unittest

from robotica.coverage_planner import Waypoint
from robotica.occupancy_grid import Pose
from robotica.waypoint_follower import WaypointFollower


def advance(pose: Pose, speed: float, steer: float, dt: float = 0.1) -> Pose:
    distance = speed * 12.0 * dt
    heading = math.radians(pose.heading_deg)
    turn = math.degrees(distance * math.tan(math.radians(steer)) / 9.5)
    return Pose(pose.x_cm + distance * math.cos(heading), pose.y_cm + distance * math.sin(heading), pose.heading_deg + turn)


class WaypointFollowerTests(unittest.TestCase):
    def follow(self, path: tuple[Waypoint, ...]) -> Pose:
        robot, follower = Pose(0, 0, 0), WaypointFollower()
        for waypoint in path:
            for _ in range(500):
                speed, steer, arrived = follower.step(robot, waypoint)
                if arrived:
                    break
                robot = advance(robot, speed, steer)
            self.assertLess(math.hypot(robot.x_cm - waypoint.x_cm, robot.y_cm - waypoint.y_cm), 10)
        return robot

    def test_llega_a_cuadrado_y_zigzag(self) -> None:
        self.follow((Waypoint(30, 0), Waypoint(30, 30), Waypoint(0, 30), Waypoint(0, 0)))
        self.follow((Waypoint(25, 10), Waypoint(50, -10), Waypoint(75, 10)))

    def test_reduce_velocidad_en_curva_y_propone_tres_tiempos_detras(self) -> None:
        follower = WaypointFollower()
        straight = follower.step(Pose(0, 0, 0), Waypoint(30, 0))
        curve = follower.step(Pose(0, 0, 0), Waypoint(10, 20))
        self.assertLess(curve[0], straight[0])
        maneuver = follower.recovery_maneuver(Pose(0, 0, 0), Waypoint(-10, 0))
        self.assertEqual(len(maneuver), 3)
        self.assertTrue(any(step.speed_fraction < 0 for step in maneuver))


if __name__ == "__main__":
    unittest.main()
