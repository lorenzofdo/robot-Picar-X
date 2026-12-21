

import sys
from pathlib import Path
import math
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotica.odometry import Odometry, Pose


# --------------------------------------------------
# Inicialización
# --------------------------------------------------

class OdometryTests(unittest.TestCase):
    def test_initial_pose(self) -> None:
        odom = Odometry()

        pose = odom.get_pose()

        self.assertEqual(pose.x, 0.0)
        self.assertEqual(pose.y, 0.0)
        self.assertEqual(pose.theta, 0.0)


    def test_custom_initial_pose(self) -> None:
        odom = Odometry(x=10, y=20, theta=1.5)

        pose = odom.get_pose()

        self.assertEqual(pose.x, 10)
        self.assertEqual(pose.y, 20)
        self.assertEqual(pose.theta, 1.5)


    # --------------------------------------------------
    # Movimiento recto
    # --------------------------------------------------

    def test_straight_forward(self) -> None:
        odom = Odometry()

        odom.update(
            linear_velocity_cm_s=10,
            angular_velocity_rad_s=0,
            dt=2,
        )

        pose = odom.get_pose()

        self.assertAlmostEqual(pose.x, 20)
        self.assertAlmostEqual(pose.y, 0)
        self.assertAlmostEqual(pose.theta, 0)


    def test_straight_forward_with_heading(self) -> None:
        odom = Odometry(theta=math.pi / 2)

        odom.update(
            linear_velocity_cm_s=10,
            angular_velocity_rad_s=0,
            dt=1,
        )

        pose = odom.get_pose()

        self.assertAlmostEqual(pose.x, 0, delta=1e-6)
        self.assertAlmostEqual(pose.y, 10)
        self.assertAlmostEqual(pose.theta, math.pi / 2)


    def test_negative_velocity_moves_backward(self) -> None:
        odom = Odometry()

        odom.update(
            linear_velocity_cm_s=-5,
            angular_velocity_rad_s=0,
            dt=2,
        )

        pose = odom.get_pose()

        self.assertAlmostEqual(pose.x, -10)
        self.assertAlmostEqual(pose.y, 0)


    # --------------------------------------------------
    # Giro
    # --------------------------------------------------

    def test_rotation_without_translation(self) -> None:
        odom = Odometry()

        odom.update(
            linear_velocity_cm_s=0,
            angular_velocity_rad_s=1,
            dt=1,
        )

        pose = odom.get_pose()

        self.assertAlmostEqual(pose.x, 0)
        self.assertAlmostEqual(pose.y, 0)
        self.assertAlmostEqual(pose.theta, 1)


    def test_movement_with_rotation(self) -> None:
        odom = Odometry()

        odom.update(
            linear_velocity_cm_s=10,
            angular_velocity_rad_s=1,
            dt=1,
        )

        pose = odom.get_pose()

        # Se utiliza la aproximación de integración
        # con el rumbo intermedio.
        self.assertAlmostEqual(pose.x, 10 * math.cos(0.5))
        self.assertAlmostEqual(pose.y, 10 * math.sin(0.5))
        self.assertAlmostEqual(pose.theta, 1)


    def test_heading_is_normalized(self) -> None:
        odom = Odometry(theta=3.0)

        odom.update(
            linear_velocity_cm_s=0,
            angular_velocity_rad_s=1,
            dt=1,
        )

        pose = odom.get_pose()

        self.assertTrue(-math.pi <= pose.theta <= math.pi)
        self.assertAlmostEqual(pose.theta, 4.0 - 2 * math.pi)


    def test_negative_rotation(self) -> None:
        odom = Odometry()

        odom.update(
            linear_velocity_cm_s=0,
            angular_velocity_rad_s=-1,
            dt=2,
        )

        pose = odom.get_pose()

        self.assertAlmostEqual(pose.theta, -2)


    # --------------------------------------------------
    # Tiempo
    # --------------------------------------------------

    def test_zero_dt_does_not_change_pose(self) -> None:
        odom = Odometry(x=5, y=10, theta=1)

        odom.update(10, 1, 0)

        pose = odom.get_pose()

        self.assertEqual(pose.x, 5)
        self.assertEqual(pose.y, 10)
        self.assertEqual(pose.theta, 1)


    def test_negative_dt_does_not_change_pose(self) -> None:
        odom = Odometry(x=5, y=10, theta=1)

        odom.update(10, 1, -1)

        pose = odom.get_pose()

        self.assertEqual(pose.x, 5)
        self.assertEqual(pose.y, 10)
        self.assertEqual(pose.theta, 1)


    # --------------------------------------------------
    # Odometría diferencial
    # --------------------------------------------------

    def test_differential_straight_line(self) -> None:
        odom = Odometry()

        odom.update_differential(
            left_velocity=10,
            right_velocity=10,
            wheel_base_cm=20,
            dt=2,
        )

        pose = odom.get_pose()

        self.assertAlmostEqual(pose.x, 20)
        self.assertAlmostEqual(pose.y, 0)
        self.assertAlmostEqual(pose.theta, 0)


    def test_differential_rotation(self) -> None:
        odom = Odometry()

        odom.update_differential(
            left_velocity=-5,
            right_velocity=5,
            wheel_base_cm=10,
            dt=1,
        )

        pose = odom.get_pose()

        self.assertAlmostEqual(pose.x, 0)
        self.assertAlmostEqual(pose.y, 0)
        self.assertAlmostEqual(pose.theta, 1)


    def test_differential_forward_and_turn(self) -> None:
        odom = Odometry()

        odom.update_differential(
            left_velocity=5,
            right_velocity=15,
            wheel_base_cm=10,
            dt=1,
        )

        pose = odom.get_pose()

        self.assertAlmostEqual(pose.x, 10 * math.cos(0.5))
        self.assertAlmostEqual(pose.y, 10 * math.sin(0.5))
        self.assertAlmostEqual(pose.theta, 1)


    def test_invalid_wheel_base(self) -> None:
        odom = Odometry()

        with self.assertRaises(ValueError):
            odom.update_differential(
                left_velocity=5,
                right_velocity=5,
                wheel_base_cm=0,
                dt=1,
            )


    # --------------------------------------------------
    # Corrección en bahías
    # --------------------------------------------------

    def test_correct_station_position(self) -> None:
        odom = Odometry()

        odom.update(10, 0, 2)

        odom.correct_at_station(100, 50)

        pose = odom.get_pose()

        self.assertEqual(pose.x, 100)
        self.assertEqual(pose.y, 50)


    def test_station_correction_preserves_heading_when_omitted(self) -> None:
        odom = Odometry(theta=1.5)

        odom.correct_at_station(100, 50)

        pose = odom.get_pose()

        self.assertEqual(pose.x, 100)
        self.assertEqual(pose.y, 50)
        self.assertAlmostEqual(pose.theta, 1.5)


    def test_station_correction_updates_heading(self) -> None:
        odom = Odometry()

        odom.correct_at_station(100, 50, math.pi / 2)

        pose = odom.get_pose()

        self.assertEqual(pose.x, 100)
        self.assertEqual(pose.y, 50)
        self.assertAlmostEqual(pose.theta, math.pi / 2)


    # --------------------------------------------------
    # Reset
    # --------------------------------------------------

    def test_reset(self) -> None:
        odom = Odometry()

        odom.update(10, 1, 2)

        odom.reset()

        pose = odom.get_pose()

        self.assertEqual(pose.x, 0)
        self.assertEqual(pose.y, 0)
        self.assertEqual(pose.theta, 0)


    def test_reset_custom_pose(self) -> None:
        odom = Odometry()

        odom.reset(10, 20, math.pi)

        pose = odom.get_pose()

        self.assertEqual(pose.x, 10)
        self.assertEqual(pose.y, 20)
        self.assertAlmostEqual(pose.theta, math.pi)


    # --------------------------------------------------
    # Independencia de la pose devuelta
    # --------------------------------------------------

    def test_get_pose_returns_copy(self) -> None:
        odom = Odometry(x=10, y=20, theta=1)

        pose = odom.get_pose()

        pose.x = 999
        pose.y = 999
        pose.theta = 999

        original = odom.get_pose()

        self.assertEqual(original.x, 10)
        self.assertEqual(original.y, 20)
        self.assertEqual(original.theta, 1)



if __name__ == "__main__":
    unittest.main()