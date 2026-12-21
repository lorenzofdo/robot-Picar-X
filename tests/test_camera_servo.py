import unittest

from robotica.camera_servo import (
    CameraServoError,
    NullCameraServo,
    RobotHatCameraServo,
)
from robotica.steering_backend import RobotHatV4SteeringBackend


class FakeServo:
    def __init__(self, channel, log, fail_on_angle=False):
        self.channel = channel
        self.log = log
        self.fail_on_angle = fail_on_angle

    def angle(self, value):
        if self.fail_on_angle:
            raise OSError("bus I2C caido")
        self.log.append((self.channel, value))


class FakeSdk:
    def __init__(self, fail_on_angle=False, fail_on_servo=False):
        self.log = []
        self.fail_on_angle = fail_on_angle
        self.fail_on_servo = fail_on_servo

    def Servo(self, channel):  # noqa: N802 - API del SDK
        if self.fail_on_servo:
            raise RuntimeError("sin HAT")
        return FakeServo(channel, self.log, self.fail_on_angle)


def make(sdk=None, sleeps=None, **kwargs):
    sdk = sdk or FakeSdk()
    sleeps = sleeps if sleeps is not None else []
    servo = RobotHatCameraServo(
        kwargs.pop("pan_channel", "P0"), kwargs.pop("tilt_channel", "P2"),
        sdk_loader=lambda: sdk, sleep=sleeps.append, **kwargs)
    return servo, sdk


def angles(sdk, channel):
    return [a for c, a in sdk.log if c == channel]


class CameraServoLimitsTests(unittest.TestCase):
    def test_sdk_no_se_carga_al_construir(self):
        loads = []
        RobotHatCameraServo("P0", "P2", sdk_loader=lambda: loads.append(1))
        self.assertEqual(loads, [])

    def test_pan_se_limita_a_sus_limites(self):
        servo, sdk = make()
        servo.set_pan(90)
        servo.set_pan(-90)
        self.assertEqual(angles(sdk, "P0")[-1], -35.0)
        self.assertEqual(max(angles(sdk, "P0")), 35.0)

    def test_tilt_tiene_limites_asimetricos(self):
        servo, sdk = make()
        servo.set_tilt(90)
        up = max(angles(sdk, "P2"))
        servo.set_tilt(-90)
        self.assertEqual(up, 20.0)
        self.assertEqual(min(angles(sdk, "P2")), -35.0)

    def test_offset_se_suma_y_se_vuelve_a_limitar(self):
        servo, sdk = make(pan_offset=5)
        servo.set_pan(0)
        servo.set_pan(35)
        self.assertEqual(angles(sdk, "P0")[0], 5.0)
        self.assertEqual(angles(sdk, "P0")[-1], 35.0)  # 40 recortado a 35

    def test_invert_cambia_el_signo_fisico(self):
        servo, sdk = make(invert_tilt=True)
        servo.set_tilt(6)
        self.assertEqual(angles(sdk, "P2")[-1], -6.0)

    def test_invert_y_offset_combinados(self):
        servo, sdk = make(invert_pan=True, pan_offset=2)
        servo.set_pan(10)
        self.assertEqual(angles(sdk, "P0")[-1], -8.0)

    def test_entradas_no_finitas_o_no_numericas(self):
        servo, _ = make()
        for bad in (float("nan"), float("inf"), "10", None, True):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                servo.set_pan(bad)

    def test_configuracion_invalida(self):
        bad = (
            {"pan_offset": 20}, {"tilt_offset": float("nan")},
            {"pan_limits": (10, 20)}, {"tilt_limits": (5, -5)},
            {"max_deg_per_s": 0}, {"step_deg": 0}, {"step_deg": float("inf")},
        )
        for kwargs in bad:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                RobotHatCameraServo("P0", "P2", **kwargs)


class CameraServoRampTests(unittest.TestCase):
    def test_rampa_sin_saltos_mayores_que_step(self):
        servo, sdk = make(step_deg=3)
        servo.set_pan(30)
        servo.set_pan(-20)
        seq = [0.0, *angles(sdk, "P0")]
        diffs = [abs(b - a) for a, b in zip(seq, seq[1:])]
        self.assertTrue(all(d <= 3.0 + 1e-9 for d in diffs), diffs)
        self.assertEqual(seq[-1], -20.0)
        self.assertGreater(len(seq), 15)

    def test_rampa_respeta_velocidad_maxima(self):
        sleeps = []
        servo, _ = make(sleeps=sleeps, max_deg_per_s=60, step_deg=3)
        servo.set_pan(30)
        total = sum(sleeps)
        self.assertGreaterEqual(total, (30 - 3) / 60 - 1e-9)
        self.assertLessEqual(total, 30 / 60 + 1e-9)

    def test_orden_repetida_no_duerme(self):
        sleeps = []
        servo, sdk = make(sleeps=sleeps)
        servo.set_pan(0)
        self.assertEqual(sleeps, [])
        self.assertEqual(angles(sdk, "P0"), [0.0])

    def test_rampa_con_offset_e_inversion_sigue_acotada(self):
        servo, sdk = make(invert_pan=True, pan_offset=4, step_deg=2)
        servo.set_pan(10)
        phys = angles(sdk, "P0")
        diffs = [abs(b - a) for a, b in zip([4.0, *phys], phys)]
        self.assertTrue(all(d <= 2.0 + 1e-9 for d in diffs), diffs)

    def test_ejes_independientes(self):
        servo, sdk = make()
        servo.set_pan(10)
        servo.set_tilt(-9)
        self.assertEqual(angles(sdk, "P0")[-1], 10.0)
        self.assertEqual(angles(sdk, "P2")[-1], -9.0)
        self.assertEqual(servo.last_pan_deg, 10.0)
        self.assertEqual(servo.last_tilt_deg, -9.0)


class CameraServoGuardTests(unittest.TestCase):
    def test_pan_igual_tilt(self):
        with self.assertRaises(ValueError):
            RobotHatCameraServo("P0", "P0")

    def test_canal_de_direccion_por_defecto_p1(self):
        for pan, tilt in (("P1", "P2"), ("P0", "P1")):
            with self.subTest(pan=pan, tilt=tilt), self.assertRaises(ValueError):
                RobotHatCameraServo(pan, tilt)

    def test_canal_de_direccion_personalizado(self):
        with self.assertRaises(ValueError):
            RobotHatCameraServo("P0", "P2", steering_channel="P2")
        RobotHatCameraServo("P0", "P1", steering_channel="P3")  # permitido

    def test_canales_mal_formados(self):
        for pan, tilt in (("D2", "P2"), ("P0", "P12"), ("p0", "P2"), (0, "P2"), ("P0", None)):
            with self.subTest(pan=pan, tilt=tilt), self.assertRaises(ValueError):
                RobotHatCameraServo(pan, tilt)
        with self.assertRaises(ValueError):
            RobotHatCameraServo("P0", "P2", steering_channel="X1")


class CameraServoParkAndErrorsTests(unittest.TestCase):
    def test_park_deja_tilt_abajo_y_pan_a_cero(self):
        servo, sdk = make()
        servo.set_pan(20)
        servo.set_tilt(10)
        servo.park()
        self.assertEqual(angles(sdk, "P0")[-1], 0.0)
        self.assertLess(angles(sdk, "P2")[-1], 0.0)
        self.assertEqual(servo.last_pan_deg, 0.0)
        self.assertEqual(servo.last_tilt_deg, -30.0)

    def test_park_respeta_limite_inferior_de_tilt(self):
        servo, _ = make(tilt_limits=(-10, 20))
        servo.park()
        self.assertEqual(servo.last_tilt_deg, -10.0)

    def test_error_al_crear_servo_es_camera_servo_error(self):
        servo, _ = make(sdk=FakeSdk(fail_on_servo=True))
        with self.assertRaises(CameraServoError):
            servo.set_pan(5)

    def test_error_al_escribir_es_camera_servo_error(self):
        servo, _ = make(sdk=FakeSdk(fail_on_angle=True))
        with self.assertRaises(CameraServoError) as ctx:
            servo.set_tilt(5)
        self.assertIsInstance(ctx.exception.__cause__, OSError)

    def test_sdk_ausente_es_camera_servo_error(self):
        def loader():
            raise ImportError("no robot_hat")
        servo = RobotHatCameraServo("P0", "P2", sdk_loader=loader, sleep=lambda s: None)
        with self.assertRaises(CameraServoError):
            servo.park()

    def test_posicion_no_avanza_si_falla_la_escritura(self):
        servo, _ = make(sdk=FakeSdk(fail_on_angle=True))
        with self.assertRaises(CameraServoError):
            servo.set_pan(20)
        self.assertIsNone(servo.last_pan_deg)


class NullCameraServoTests(unittest.TestCase):
    def test_no_hace_nada_y_no_falla(self):
        servo = NullCameraServo()
        servo.set_pan(10)
        servo.set_tilt(-10)
        self.assertEqual((servo.last_pan_deg, servo.last_tilt_deg), (10.0, -10.0))
        servo.park()
        self.assertEqual((servo.last_pan_deg, servo.last_tilt_deg), (0.0, -30.0))

    def test_acepta_cualquier_valor_finito(self):
        NullCameraServo().set_pan(1000)


class SteeringDefaultChannelTests(unittest.TestCase):
    def test_default_de_direccion_es_p1(self):
        self.assertEqual(RobotHatV4SteeringBackend().channel, "P1")


class CameraServoInitialPositionTests(unittest.TestCase):
    def test_first_tilt_command_to_park_position_is_a_single_step_with_a_warning(self):
        servo, sdk = make()
        with self.assertLogs("robotica.camera_servo", "WARNING") as logs:
            servo.set_tilt(-30.0)
        self.assertEqual(angles(sdk, "P2"), [-30.0])  # no rampa desde un 0 supuesto
        self.assertTrue(any("posición inicial" in line for line in logs.output))

    def test_the_warning_is_given_once_per_axis(self):
        servo, _ = make()
        with self.assertLogs("robotica.camera_servo", "WARNING") as logs:
            servo.set_pan(10)
            servo.set_pan(0)
            servo.set_pan(10)
        self.assertEqual(len(logs.output), 1)

    def test_first_pan_command_ramps_from_the_assumed_park_position_zero(self):
        servo, sdk = make()
        servo.set_pan(9)
        self.assertEqual(angles(sdk, "P0"), [3.0, 6.0, 9.0])


class CameraServoPhysicalLimitsTests(unittest.TestCase):
    def test_inverted_asymmetric_limits_map_to_the_matching_physical_range(self):
        servo, sdk = make(invert_tilt=True, tilt_limits=(-35, 20))
        servo.set_tilt(20)
        servo.set_tilt(-35)
        values = angles(sdk, "P2")
        self.assertEqual((min(values), max(values)), (-20.0, 35.0))

    def test_offset_cannot_push_the_physical_angle_past_the_mapped_limits(self):
        servo, sdk = make(pan_offset=8.0, pan_limits=(-20, 20))
        servo.set_pan(20)
        servo.set_pan(-20)
        values = angles(sdk, "P0")
        self.assertEqual(max(values), 20.0)  # 20 + 8 recortado al límite físico mapeado (20), no a 28
        self.assertEqual(min(values), -12.0)

    def test_asymmetric_limits_are_not_clipped_to_a_symmetric_range(self):
        servo, sdk = make(pan_offset=12.0, pan_limits=(-35, 10))
        servo.set_pan(10)
        self.assertEqual(max(angles(sdk, "P0")), 10.0)  # antes se recortaba a +-35 y salía 22

    def test_measured_limits_and_inversion_can_be_passed_per_axis(self):
        servo, sdk = make(invert_pan=True, pan_limits=(-10, 10))
        servo.set_pan(30)
        self.assertEqual(angles(sdk, "P0")[-1], -10.0)


if __name__ == "__main__":
    unittest.main()
