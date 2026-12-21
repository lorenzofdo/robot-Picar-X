# src/robotica/odometry.py

import math
from dataclasses import dataclass


@dataclass
class Pose:
    x: float = 0.0       # cm
    y: float = 0.0       # cm
    theta: float = 0.0   # rad


class Odometry:
    """
    Odometría cinemática sencilla para un robot diferencial.

    Actualización basada en velocidad lineal y angular.
    Sin encoders: las velocidades deben ser estimadas/calibradas.
    """

    def __init__(self, x=0.0, y=0.0, theta=0.0):
        self.pose = Pose(x, y, theta)

    def update(self, linear_velocity_cm_s, angular_velocity_rad_s, dt):
        if dt <= 0:
            return self.pose

        theta_mid = self.pose.theta + angular_velocity_rad_s * dt / 2

        self.pose.x += linear_velocity_cm_s * dt * math.cos(theta_mid)
        self.pose.y += linear_velocity_cm_s * dt * math.sin(theta_mid)
        self.pose.theta += angular_velocity_rad_s * dt

        # Normalizar rumbo entre -pi y pi
        self.pose.theta = (self.pose.theta + math.pi) % (2 * math.pi) - math.pi

        return self.pose

    def update_differential(self, left_velocity, right_velocity, wheel_base_cm, dt):
        """
        left_velocity/right_velocity: cm/s
        wheel_base_cm: distancia entre ruedas (cm)
        dt: segundos
        """
        if wheel_base_cm <= 0:
            raise ValueError("wheel_base_cm debe ser positivo")

        linear_velocity = (left_velocity + right_velocity) / 2
        angular_velocity = (right_velocity - left_velocity) / wheel_base_cm

        return self.update(linear_velocity, angular_velocity, dt)

    def correct_at_station(self, x, y, theta=None):
        """
        Corrige la pose al alcanzar una bahía de posición conocida.
        Si theta=None, conserva el rumbo estimado.
        """
        self.pose.x = float(x)
        self.pose.y = float(y)

        if theta is not None:
            self.pose.theta = float(theta)
            self.pose.theta = (
                (self.pose.theta + math.pi) % (2 * math.pi) - math.pi
            )

        return self.pose

    def reset(self, x=0.0, y=0.0, theta=0.0):
        self.pose = Pose(float(x), float(y), float(theta))
        return self.pose

    def get_pose(self):
        return Pose(self.pose.x, self.pose.y, self.pose.theta)


if __name__ == "__main__":
    odom = Odometry()

    # Ejemplo: robot avanzando a 7 cm/s durante 2 segundos
    for _ in range(20):
        odom.update(7.0, 0.0, 0.1)

    print(odom.get_pose())