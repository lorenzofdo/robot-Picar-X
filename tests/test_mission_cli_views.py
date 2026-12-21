"""--examen-vistas: opciones, validación, sello de la configuración, montaje en los hooks y voz."""

from __future__ import annotations

import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from robotica import mission_cli
from robotica.mission_camera_aim import CameraAimError, aim_camera
from robotica.mission_floor_cli import check_floor
from robotica.mission_voice import voice_event_for
from robotica.voice import PHRASES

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


class ViewsValidationTests(unittest.TestCase):
    def test_off_by_default_and_api_mode_default(self):
        args = parse(CONFIRMED)
        self.assertFalse(args.examen_vistas)
        self.assertEqual(args.vistas_api, "frente_y_sospechosa")
        self.assertIsNone(check_floor(args))

    def test_requires_camera_aim(self):
        self.assertEqual(validate([*CONFIRMED, "--examen-vistas"]), "VIEWS_REQUIRE_CAMERA_AIM")

    def test_requires_floor_watch_off_even_with_aim(self):
        argv = [*CONFIRMED, "--simulado", *AIM, "--examen-vistas", "--vigilancia-camara", "observar"]
        self.assertEqual(check_floor(parse(argv)), "VIEWS_REQUIRE_FLOOR_WATCH_OFF")
        self.assertEqual(check_floor(parse([*CONFIRMED, "--simulado", "--examen-vistas", "--vigilancia-camara",
                                            "observar", "--pan-pin", "P0", "--tilt-pin", "P2", "--camara-verificada"])),
                         "VIEWS_REQUIRE_FLOOR_WATCH_OFF")

    def test_accepted_with_aim_and_verified_servo(self):
        with tempfile.TemporaryDirectory() as tmp:
            argv = [*CONFIRMED, *AIM, "--examen-vistas", "--verificacion-camara", verification_file(tmp)]
            self.assertIsNone(validate(argv))
            self.assertEqual(validate([*argv[:-2], "--verificacion-camara", f"{tmp}/falta.json", "--examen-vistas"]),
                             "CAMERA_VERIFICATION_MISSING")

    def test_accepted_in_simulation(self):
        self.assertIsNone(check_floor(parse([*CONFIRMED, "--simulado", *AIM, "--examen-vistas",
                                             "--vistas-api", "todas"])))

    def test_vistas_api_rejects_unknown_value(self):
        with self.assertRaises(SystemExit), patch("sys.stderr"):
            parse([*CONFIRMED, "--vistas-api", "mitad"])


class ViewsWiringTests(unittest.TestCase):
    def test_settings_are_sealed_so_the_config_hash_changes(self):
        off = parse([*CONFIRMED, "--simulado"])
        on = parse([*CONFIRMED, "--simulado", *AIM, "--examen-vistas", "--vistas-api", "todas"])
        s_off = mission_cli._effective_settings(off, mission_cli._autonomy(off), None)
        s_on = mission_cli._effective_settings(on, mission_cli._autonomy(on), None)
        self.assertNotIn("examen_vistas", s_off)  # apagada no se sella: la config_sha256 no cambia
        self.assertNotIn("vistas_api", s_off)
        self.assertEqual((s_on["examen_vistas"], s_on["vistas_api"]), (True, "todas"))

    def test_aim_camera_hands_over_the_same_servo(self):
        servo, out = FakeServo(), []
        args = parse([*CONFIRMED, *AIM])
        aim_camera(args, lambda text: None, servo_factory=lambda a: servo, servo_out=out)
        self.assertEqual(out, [servo])

    def test_wire_views_sets_servo_and_base_pose_on_the_hooks(self):
        servo, hooks = FakeServo(), SimpleNamespace()
        args = parse([*CONFIRMED, "--simulado", *AIM, "--examen-vistas", "--vistas-api", "todas",
                      "--pan-suelo", "5", "--tilt-suelo", "-25"])
        info = {"pan_deg": 5.0, "tilt_deg": -25.0}
        mission_cli._wire_views(args, hooks, info, [servo])
        self.assertIs(hooks.camera_servo, servo)
        self.assertEqual((hooks.camera_base, hooks.views_api), ((5.0, -25.0), "todas"))

    def test_wire_views_does_nothing_without_the_option(self):
        hooks = SimpleNamespace()
        mission_cli._wire_views(parse([*CONFIRMED, "--simulado"]), hooks, None, [])
        self.assertFalse(hasattr(hooks, "camera_servo"))

    def test_wire_views_fails_closed_without_a_servo(self):
        args = parse([*CONFIRMED, "--simulado", *AIM, "--examen-vistas"])
        with self.assertRaises(CameraAimError):
            mission_cli._wire_views(args, SimpleNamespace(), {"pan_deg": 0.0, "tilt_deg": -30.0}, [])

    def test_simulated_mission_reaches_the_runner_with_views_available(self):
        from test_mission_cli import SimulatedModeTests

        seen = {}
        _, _, captured = SimulatedModeTests.run_simulated(
            None, [*AIM, "--examen-vistas"], runner_run=lambda c: seen.update(hooks=c["hooks"]))
        hooks = seen["hooks"]
        self.assertIsNotNone(hooks.camera_servo)
        self.assertEqual(hooks.camera_base, (0.0, -30.0))
        self.assertEqual(hooks.views_api, "frente_y_sospechosa")
        self.assertIsNotNone(captured["hooks"])

    def test_simulated_mission_without_the_option_has_no_servo_in_hooks(self):
        seen = {}
        from test_mission_cli import SimulatedModeTests

        SimulatedModeTests.run_simulated(None, AIM, runner_run=lambda c: seen.update(hooks=c["hooks"]))
        self.assertIsNone(seen["hooks"].camera_servo)


class ViewsVoiceTests(unittest.TestCase):
    def test_start_and_end_phrases(self):
        self.assertEqual(PHRASES["VISTAS_INICIO"], "Examino en varias direcciones")
        self.assertEqual(PHRASES["VISTAS_FIN"], "Examen terminado. Cámara al frente")
        self.assertEqual(voice_event_for("VIEWS_STARTED:MANUAL:e1"), "VISTAS_INICIO")
        self.assertEqual(voice_event_for("VIEWS_FINISHED:MANUAL:e1"), "VISTAS_FIN")


if __name__ == "__main__":
    unittest.main()
