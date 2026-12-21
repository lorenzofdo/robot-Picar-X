"""Cámara al suelo en modo línea: --camara-suelo fija pan/tilt al empezar, sin vigilancia por cámara."""

from __future__ import annotations

import os
import tempfile
import unittest
from unittest.mock import patch

from robotica import mission_cli
from robotica.mission_camera_aim import aim_camera, aim_front
from robotica.mission_floor_cli import check_floor

from test_mission_cli import CONFIRMED
from test_mission_floor_cli import verification_file

AIM = ["--camara-suelo", "--pan-pin", "P0", "--tilt-pin", "P2", "--camara-verificada"]


def parse(argv):
    return mission_cli._parser().parse_args(argv)


def validate(argv):
    with patch.dict(os.environ, {mission_cli.TOKEN_ENV: "clave-de-prueba-suficientemente-larga"}):
        return mission_cli._validate(parse(argv))


class FakeServo:
    def __init__(self):
        self.calls = []

    def set_pan(self, deg):
        self.calls.append(("pan", deg))

    def set_tilt(self, deg):
        self.calls.append(("tilt", deg))

    def park(self):
        self.calls.append(("park", 0))


class AimValidationTests(unittest.TestCase):
    def test_defaults_match_the_gamepad_and_nothing_moves_without_the_flag(self):
        args = parse(CONFIRMED)
        self.assertFalse(args.camara_suelo)
        self.assertEqual((args.tilt_suelo, args.pan_suelo), (-30.0, 0.0))
        self.assertIsNone(aim_camera(args, lambda text: None, servo_factory=lambda a: self.fail("no debe crearse")))

    def test_pins_without_any_camera_feature_are_still_rejected(self):
        self.assertEqual(validate([*CONFIRMED, "--pan-pin", "P0", "--tilt-pin", "P2", "--camara-verificada"]),
                         "CAMERA_PINS_REQUIRE_FLOOR_WATCH")

    def test_aim_without_watch_is_accepted_with_pins_and_bench_verification(self):
        with tempfile.TemporaryDirectory() as tmp:
            ok = validate([*CONFIRMED, *AIM, "--verificacion-camara", verification_file(tmp)])
            self.assertIsNone(ok)
            self.assertEqual(validate([*CONFIRMED, *AIM, "--verificacion-camara", f"{tmp}/falta.json"]),
                             "CAMERA_VERIFICATION_MISSING")

    def test_aim_needs_both_pins_and_verified_flag_and_not_steering(self):
        base = [*CONFIRMED, "--camara-suelo"]
        self.assertEqual(validate(base), "CAMERA_FLOOR_REQUIRES_PAN_AND_TILT_PINS")
        self.assertEqual(validate([*base, "--pan-pin", "P0", "--tilt-pin", "P2"]),
                         "CAMERA_PINS_REQUIRE_CAMERA_VERIFIED")
        self.assertEqual(validate([*base, "--pan-pin", "P1", "--tilt-pin", "P2", "--camara-verificada"]),
                         "CAMERA_PIN_IS_STEERING")

    def test_aim_is_allowed_in_simulation_without_verification_file(self):
        self.assertIsNone(check_floor(parse([*CONFIRMED, "--simulado", *AIM])))

    def test_angles_are_range_checked(self):
        for argv in (["--tilt-suelo", "-60"], ["--pan-suelo", "50"]):
            with self.subTest(argv=argv), self.assertRaises(SystemExit), patch("sys.stderr"):
                parse([*CONFIRMED, *argv])


class AimBehaviourTests(unittest.TestCase):
    def test_sets_pan_and_tilt_and_reports_orientation(self):
        servo, logged = FakeServo(), []
        args = parse([*CONFIRMED, *AIM, "--tilt-suelo", "-25", "--pan-suelo", "5"])
        result = aim_camera(args, logged.append, servo_factory=lambda a: servo)
        self.assertEqual(servo.calls, [("pan", 5.0), ("tilt", -25.0)])
        self.assertEqual(result, {"pan_deg": 5.0, "tilt_deg": -25.0, "pan_pin": "P0", "tilt_pin": "P2"})
        self.assertTrue(any("cámara" in line for line in logged))

    def test_servo_failure_raises_aim_error(self):
        from robotica.camera_servo import CameraServoError
        from robotica.mission_camera_aim import CameraAimError

        class Broken(FakeServo):
            def set_tilt(self, deg):
                raise CameraServoError("sin HAT")

        args = parse([*CONFIRMED, *AIM])
        with self.assertRaises(CameraAimError):
            aim_camera(args, lambda text: None, servo_factory=lambda a: Broken())

    def test_simulated_uses_a_null_servo(self):
        args = parse([*CONFIRMED, "--simulado", *AIM])
        result = aim_camera(args, lambda text: None)
        self.assertEqual((result["pan_deg"], result["tilt_deg"]), (0.0, -30.0))

    def test_aim_happens_before_the_runner_arms(self):
        """_run_mission apunta la cámara antes de construir el panel y de runner.run()."""
        import inspect

        source = inspect.getsource(mission_cli._run_mission)
        self.assertLess(source.index("aim_camera("), source.index("runner.run()"))
        self.assertLess(source.index("aim_camera("), source.index("MissionRunner("))


if __name__ == "__main__":
    unittest.main()


class CamaraFrenteTests(unittest.TestCase):
    """--camara-frente: centra la cámara al empezar y nunca impide la misión."""

    def test_sin_la_opcion_no_se_toca_la_camara(self):
        self.assertIsNone(aim_front(parse(CONFIRMED), lambda t: None, servo_factory=lambda a: self.fail("no")))

    def test_centra_los_dos_servos_al_frente_y_se_acepta_sin_pines(self):
        args = parse([*CONFIRMED, "--camara-frente"])
        self.assertIsNone(validate([*CONFIRMED, "--camara-frente"]))
        servo, logs = FakeServo(), []
        aimed = aim_front(args, logs.append, servo_factory=lambda a: servo)
        self.assertEqual(servo.calls, [("pan", 0.0), ("tilt", -30.0)])  # P2 hacia arriba en este robot
        self.assertEqual((aimed["pan_pin"], aimed["tilt_pin"]), ("P0", "P2"))
        self.assertIn("al frente", logs[0])

    def test_angulos_medidos_por_servo(self):
        args = parse([*CONFIRMED, "--camara-frente", "--camara-frente-p0", "-5", "--camara-frente-p2", "25"])
        servo = FakeServo()
        aim_front(args, lambda t: None, servo_factory=lambda a: servo)
        self.assertEqual(servo.calls, [("pan", -5.0), ("tilt", 25.0)])
        with self.assertRaises(SystemExit):
            parse([*CONFIRMED, "--camara-frente", "--camara-frente-p2", "60"])

    def test_si_el_servo_falla_solo_avisa_y_sigue(self):
        def broken(args):
            raise OSError("sin HAT")
        logs = []
        self.assertIsNone(aim_front(parse([*CONFIRMED, "--camara-frente"]), logs.append, servo_factory=broken))
        self.assertIn("AVISO", logs[0])

    def test_camara_suelo_tiene_prioridad(self):
        args = parse([*CONFIRMED, "--camara-frente", *AIM])
        self.assertIsNone(aim_front(args, lambda t: None, servo_factory=lambda a: self.fail("no")))

