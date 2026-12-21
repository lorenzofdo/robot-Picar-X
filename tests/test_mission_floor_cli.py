"""Opciones --vigilancia-camara y afines: validación, montaje y adaptador del clasificador."""

from __future__ import annotations

import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robotica import mission_cli
from robotica.camera_grabber import Frame
from robotica.floor_classifier import FloorClassifierError, frame_classifier
from robotica.floor_hazard import HazardCalibrationError
from robotica.floor_watch import FloorWatch
from robotica.mission_floor import make_cliff_detector
from robotica.mission_floor_cli import build_floor, check_floor
from robotica.simulation import SimConfig, SimWorld, write_sim_calibration
from robotica.waste_classes import CLEAN_CLASS

from test_mission_cli import CONFIRMED, run_main

PINS = ["--pan-pin", "P0", "--tilt-pin", "P2", "--camara-verificada"]
MODEL = ["--modelo-dir", "models/x"]


def parse(argv):
    return mission_cli._parser().parse_args(argv)


def validate(argv):
    with patch.dict(os.environ, {mission_cli.TOKEN_ENV: "clave-de-prueba-suficientemente-larga"}):
        return mission_cli._validate(parse(argv))


class FloorOptionsTests(unittest.TestCase):
    def test_defaults_leave_everything_off(self):
        args = parse(CONFIRMED)
        self.assertEqual((args.vigilancia_camara, args.precipicio_grises), ("off", "off"))
        self.assertEqual((args.tilt_suelo, args.barrido_pan, args.umbral_residuo_ruta,
                          args.confirmaciones_residuo, args.vigilancia_gracia_s), (-30.0, 30.0, 0.75, 2, 2.0))
        self.assertIsNone(args.pan_pin)
        self.assertIsNone(validate(CONFIRMED))

    def test_off_builds_nothing(self):
        setup = build_floor(parse(CONFIRMED), None, lambda text: None)
        self.assertEqual((setup.watch, setup.cliff, setup.config), (None, None, None))

    def test_real_watch_needs_pins_verification_and_model(self):
        base = [*CONFIRMED, "--vigilancia-camara", "avisar"]
        self.assertEqual(validate(base), "FLOOR_WATCH_REQUIRES_PAN_AND_TILT_PINS")
        self.assertEqual(validate([*base, "--pan-pin", "P0", "--tilt-pin", "P2"]),
                         "CAMERA_PINS_REQUIRE_CAMERA_VERIFIED")
        self.assertEqual(validate([*base, *PINS]), "FLOOR_WATCH_REQUIRES_LOCAL_MODEL")
        with patch("robotica.mission_cli._check_model", return_value=None), tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(validate([*base, *PINS, *MODEL, "--verificacion-camara", verification_file(tmp)]))

    def test_rejects_steering_pin_and_equal_pins(self):
        base = [*CONFIRMED, "--vigilancia-camara", "observar", "--camara-verificada", *MODEL]
        self.assertEqual(validate([*base, "--pan-pin", "P1", "--tilt-pin", "P2"]), "CAMERA_PIN_IS_STEERING")
        self.assertEqual(validate([*base, "--pan-pin", "P0", "--tilt-pin", "P1"]), "CAMERA_PIN_IS_STEERING")
        self.assertEqual(validate([*base, "--pan-pin", "P2", "--tilt-pin", "P2"]), "CAMERA_PINS_MUST_DIFFER")
        self.assertEqual(validate([*base, "--pan-pin", "P0", "--tilt-pin", "P2", "--servo-direccion", "P2"]),
                         "CAMERA_PIN_IS_STEERING")

    def test_pins_without_watch_are_rejected(self):
        self.assertEqual(validate([*CONFIRMED, *PINS]), "CAMERA_PINS_REQUIRE_FLOOR_WATCH")

    def test_invalid_values_are_refused_by_the_parser(self):
        for argv in (["--pan-pin", "P12"], ["--pan-pin", "A0"], ["--tilt-suelo", "-60"], ["--barrido-pan", "50"],
                    ["--umbral-residuo-ruta", "0.2"], ["--confirmaciones-residuo", "0"],
                    ["--vigilancia-gracia-s", "0"], ["--vigilancia-camara", "si"], ["--precipicio-grises", "si"]):
            with self.subTest(argv=argv), self.assertRaises(SystemExit), patch("sys.stderr"):
                parse([*CONFIRMED, *argv])

    def test_main_rejects_with_exit_code_2(self):
        code, out = run_main([*CONFIRMED, "--vigilancia-camara", "exigir"])
        self.assertEqual((code, json.loads(out)["reason"]), (2, "FLOOR_WATCH_REQUIRES_PAN_AND_TILT_PINS"))

    def test_simulated_watch_uses_null_servo_and_sim_camera(self):
        from robotica.camera_servo import NullCameraServo
        from robotica.simulation import SimFloorGrabber

        args = parse(["--simulado", "--vigilancia-camara", "exigir", "--barrido-pan", "10", "--tilt-suelo", "-20"])
        self.assertIsNone(check_floor(args))
        setup = build_floor(args, SimWorld(SimConfig()), lambda text: None)
        self.assertIsInstance(setup.watch, FloorWatch)
        self.assertIsInstance(setup.watch._servo, NullCameraServo)
        self.assertIsInstance(setup.watch._grabber, SimFloorGrabber)
        self.assertEqual(setup.watch._pattern.config.pan_positions, (-10.0, 0.0, 10.0, 0.0))
        self.assertEqual(setup.watch._pattern.config.tilt_deg, -20.0)
        self.assertEqual((setup.config.mode, setup.config.cliff_mode, setup.config.grace_s), ("exigir", "off", 2.0))
        self.assertIsNone(setup.cliff)

    def test_cliff_is_built_in_line_mode_and_independent_of_the_camera(self):
        with tempfile.TemporaryDirectory() as tmp:
            calibration = Path(tmp) / "c.json"
            write_sim_calibration(calibration)
            args = parse(["--simulado", "--modo", "linea", "--calibracion-grises", str(calibration),
                          "--precipicio-grises", "parar"])
            logs: list[str] = []
            setup = build_floor(args, SimWorld(SimConfig()), logs.append)
        self.assertIsNotNone(setup.cliff)
        self.assertIsNone(setup.watch)
        self.assertEqual((setup.config.mode, setup.config.cliff_mode), ("off", "parar"))
        self.assertTrue(any("precipicio" in line for line in logs))

    def test_cliff_with_unusable_calibration_is_not_fatal(self):
        with tempfile.TemporaryDirectory() as tmp:
            calibration = write_sim_calibration(Path(tmp) / "c.json")
        with patch("robotica.mission_floor.CliffDetector.from_calibration",
                   side_effect=HazardCalibrationError("no separa")):
            detector, message = make_cliff_detector(calibration)
        self.assertEqual((detector, message), (None, "no separa"))

    def test_sim_options_reach_the_world(self):
        args = parse(["--simulado", "--sim-hueco-cm", "40", "--sim-hueco-cm", "90", "--sim-residuo-ruta-cm", "20",
                      "--sim-fallo-camara-s", "5"])
        self.assertEqual((args.sim_hueco_cm, args.sim_residuo_ruta_cm, args.sim_fallo_camara_s),
                         ([40.0, 90.0], [20.0], 5.0))
        self.assertIsNone(parse(["--simulado"]).sim_hueco_cm)


class FrameClassifierTests(unittest.TestCase):
    FRAME = Frame(2, 2, bytes(12))

    def test_classifies_through_a_temp_jpeg_that_is_always_removed(self):
        seen: list[Path] = []

        class Result:
            scores = {"plastico": 0.8, CLEAN_CLASS: 0.2}

        def fake_classify(model_dir, path, **kw):
            seen.append(Path(path))
            self.assertTrue(Path(path).exists())
            self.assertEqual(kw["dark_threshold"], 0)
            return Result()

        classify = frame_classifier("models/x", classify_photo=fake_classify,
                                    encoder=lambda frame, target: target.write_bytes(b"jpeg"))
        result = classify(self.FRAME)
        self.assertEqual((result.category, result.confidence), ("plastico", 0.8))
        self.assertFalse(seen[0].exists())

    def test_empty_scores_raise_and_temp_is_removed(self):
        seen: list[Path] = []

        def failing(model_dir, path, **kw):
            seen.append(Path(path))
            return type("R", (), {"scores": {}, "reason": "MODEL_MISSING"})()

        classify = frame_classifier("m", classify_photo=failing, encoder=lambda f, t: t.write_bytes(b"x"))
        with self.assertRaises(FloorClassifierError):
            classify(self.FRAME)
        self.assertFalse(seen[0].exists())

    def test_encoder_failure_removes_the_temp_file(self):
        created: list[Path] = []

        def encoder(frame, target):
            created.append(Path(target))
            raise OSError("disco")

        with self.assertRaises(OSError):
            frame_classifier("m", classify_photo=lambda *a, **k: None, encoder=encoder)(self.FRAME)
        self.assertFalse(created[0].exists())

    def test_legacy_ok_label_counts_as_clean(self):
        class Result:
            scores = {"ok": 0.9, "incidencia": 0.1}

        classify = frame_classifier("m", classify_photo=lambda *a, **k: Result(),
                                    encoder=lambda f, t: t.write_bytes(b"x"))
        self.assertEqual(classify(self.FRAME).category, CLEAN_CLASS)


class TempDirTests(unittest.TestCase):
    def test_jpeg_goes_to_dev_shm_when_it_exists_and_is_writable(self):
        from robotica import floor_classifier

        with patch("os.path.isdir", return_value=True), patch("os.access", return_value=True):
            self.assertEqual(floor_classifier.temp_dir(), "/dev/shm")
        with patch("os.path.isdir", return_value=False):
            self.assertIsNone(floor_classifier.temp_dir())
        with patch("os.path.isdir", return_value=True), patch("os.access", return_value=False):
            self.assertIsNone(floor_classifier.temp_dir())

    def test_classifier_asks_mkstemp_for_that_directory(self):
        from robotica import floor_classifier

        seen = {}
        real = tempfile.mkstemp

        def spy(**kw):
            seen.update(kw)
            return real(**{k: v for k, v in kw.items() if k != "dir"})

        class Result:
            scores = {"plastico": 0.8, CLEAN_CLASS: 0.2}

        with patch.object(floor_classifier, "temp_dir", return_value="/dev/shm"),                 patch("tempfile.mkstemp", side_effect=spy):
            frame_classifier("m", classify_photo=lambda *a, **k: Result(),
                             encoder=lambda f, t: t.write_bytes(b"x"))(Frame(2, 2, bytes(12)))
        self.assertEqual(seen["dir"], "/dev/shm")


def verification_file(directory, *, pan_invert=False, tilt_invert=True, extra=()):
    """JSON de verificación en banco: P0 = pan, P2 = tilt."""
    def entry(channel, axis, invert, high, low):
        return {"canal": channel, "eje": axis, "estado": "completa",
                "rango_util": {"positivo_deg": high, "negativo_deg": low, "minimo_visible_deg": 5.0},
                "conclusion": {"canal": channel, "eje": axis, "ok": True, "invertir_sugerido": invert}}
    path = Path(directory) / "verificacion_servo_camara.json"
    path.write_text(json.dumps([entry("P0", "pan", pan_invert, 10.0, -10.0),
                                entry("P2", "tilt", tilt_invert, 10.0, -5.0), *extra]), encoding="utf-8")
    return str(path)


class NewFlagsTests(unittest.TestCase):
    def test_defaults_of_the_new_flags(self):
        args = parse(CONFIRMED)
        self.assertEqual((args.vigilancia_arranque_s, args.precipicio_lecturas, args.verificacion_camara),
                         (5.0, 2, "registros/verificacion_servo_camara.json"))

    def test_invalid_values_are_refused_by_the_parser(self):
        for argv in (["--precipicio-lecturas", "3"], ["--precipicio-lecturas", "0"],
                     ["--vigilancia-arranque-s", "0"], ["--vigilancia-arranque-s", "100"]):
            with self.subTest(argv=argv), self.assertRaises(SystemExit), patch("sys.stderr"):
                parse([*CONFIRMED, *argv])

    def test_help_says_the_camera_does_not_protect_against_edges_or_water(self):
        import io
        from contextlib import redirect_stdout

        buffer = io.StringIO()
        with redirect_stdout(buffer), self.assertRaises(SystemExit):
            parse(["--help"])
        text = " ".join(buffer.getvalue().split())
        self.assertIn("la cámara no protege ante bordes ni agua; solo los grises (precipicio) paran", text)

    def test_startup_and_readings_reach_the_configuration(self):
        args = parse(["--simulado", "--vigilancia-camara", "exigir", "--vigilancia-arranque-s", "3"])
        self.assertEqual(build_floor(args, SimWorld(SimConfig()), lambda text: None).config.startup_s, 3.0)
        with tempfile.TemporaryDirectory() as tmp:
            calibration = Path(tmp) / "c.json"
            write_sim_calibration(calibration)
            args = parse(["--simulado", "--modo", "linea", "--calibracion-grises", str(calibration),
                          "--precipicio-grises", "parar", "--precipicio-lecturas", "1"])
            setup = build_floor(args, SimWorld(SimConfig()), lambda text: None)
        self.assertEqual(setup.cliff.required, 1)


class CliffUnavailableTests(unittest.TestCase):
    """ALTO-4 y ALTO-5."""

    def test_parar_in_wait_mode_is_refused_before_starting(self):
        code = validate([*CONFIRMED, "--precipicio-grises", "parar"])
        self.assertTrue(code.startswith("CLIFF_UNAVAILABLE:"), code)

    def test_main_exits_with_code_2_and_the_reason(self):
        code, out = run_main([*CONFIRMED, "--precipicio-grises", "parar"])
        self.assertEqual(code, 2)
        self.assertTrue(json.loads(out)["reason"].startswith("CLIFF_UNAVAILABLE:"), out)

    def test_parar_with_a_calibration_without_margin_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            calibration = Path(tmp) / "c.json"
            write_sim_calibration(calibration)
            argv = [*CONFIRMED, "--modo", "linea", "--servo-verificado", "--calibracion-grises", str(calibration),
                    "--precipicio-grises", "parar"]
            with patch("robotica.mission_floor_cli.make_cliff_detector", return_value=(None, "sin margen")):
                code = validate(argv)
        self.assertTrue(code.startswith("CLIFF_UNAVAILABLE:") and "sin margen" in code, code)

    def test_parar_with_an_unreadable_calibration_is_refused(self):
        code = validate([*CONFIRMED, "--modo", "linea", "--servo-verificado", "--calibracion-grises", "no/existe.json",
                         "--precipicio-grises", "parar"])
        self.assertTrue(code.startswith("CLIFF_UNAVAILABLE:"), code)

    def test_parar_with_a_valid_calibration_passes_the_check(self):
        with tempfile.TemporaryDirectory() as tmp:
            calibration = Path(tmp) / "c.json"
            write_sim_calibration(calibration)
            args = parse([*CONFIRMED, "--modo", "linea", "--calibracion-grises", str(calibration),
                          "--precipicio-grises", "parar"])
            self.assertIsNone(check_floor(args))

    def test_avisar_unavailable_keeps_the_request_visible_and_logs_a_warning(self):
        logs: list[str] = []
        args = parse(["--simulado", "--precipicio-grises", "avisar"])  # modo esperar: sin calibración
        setup = build_floor(args, SimWorld(SimConfig()), logs.append)
        self.assertIsNone(setup.cliff)
        self.assertEqual((setup.config.cliff_mode, setup.config.mode), ("avisar", "off"))
        self.assertTrue(any("AVISO" in line and "NO DISPONIBLE" in line for line in logs), logs)

    def test_the_startup_log_gives_threshold_and_margin_per_channel(self):
        with tempfile.TemporaryDirectory() as tmp:
            calibration = Path(tmp) / "c.json"
            write_sim_calibration(calibration)
            logs: list[str] = []
            args = parse(["--simulado", "--modo", "linea", "--calibracion-grises", str(calibration),
                          "--precipicio-grises", "avisar"])
            build_floor(args, SimWorld(SimConfig()), logs.append)
        text = " ".join(logs)
        for name in ("izquierdo", "central", "derecho"):
            self.assertRegex(text, rf"{name} umbral \d+ margen \d+%")

    def test_the_cliff_detector_compares_the_line_minimum_with_a_20_percent_margin(self):
        from robotica.grayscale_calibration import ChannelCalibration, GrayscaleCalibration, SurfaceStats

        def stats(center, spread):
            return SurfaceStats.from_samples([center - spread, center, center + spread, center - 1, center + 1])

        thin = GrayscaleCalibration(*(ChannelCalibration(n, stats(1000, 5), stats(650, 450), stats(3000, 5))
                                      for n in ("A0", "A1", "A2")))
        detector, message = make_cliff_detector(thin)
        self.assertIsNone(detector)
        self.assertIn("margen", message)


class CameraVerificationOptionTests(unittest.TestCase):
    """ALTO-6."""

    BASE = [*CONFIRMED, "--vigilancia-camara", "avisar", *PINS, *MODEL]

    def validate_with(self, extra):
        with patch("robotica.mission_cli._check_model", return_value=None):
            return validate([*self.BASE, *extra])

    def test_real_watch_needs_the_bench_verification_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            code = self.validate_with(["--verificacion-camara", str(Path(tmp) / "no.json")])
        self.assertEqual(code, "CAMERA_VERIFICATION_MISSING")

    def test_valid_verification_passes(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(self.validate_with(["--verificacion-camara", verification_file(tmp)]))

    def test_a_channel_verified_as_the_other_axis_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = verification_file(tmp)
            code = self.validate_with(["--verificacion-camara", path, "--pan-pin", "P2", "--tilt-pin", "P0"])
        self.assertEqual(code, "CAMERA_VERIFICATION_AXIS_MISMATCH:P2")

    def test_a_failed_last_verification_is_refused(self):
        failed = {"canal": "P2", "eje": None, "estado": "completa", "rango_util": {},
                  "conclusion": {"ok": False, "invertir_sugerido": None}}
        with tempfile.TemporaryDirectory() as tmp:
            code = self.validate_with(["--verificacion-camara", verification_file(tmp, extra=[failed])])
        self.assertEqual(code, "CAMERA_VERIFICATION_NOT_OK:P2")

    def test_camera_verified_declaration_is_still_required(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = verification_file(tmp)
            with patch("robotica.mission_cli._check_model", return_value=None):
                code = validate([*CONFIRMED, "--vigilancia-camara", "avisar", "--pan-pin", "P0", "--tilt-pin", "P2",
                                 *MODEL, "--verificacion-camara", path])
        self.assertEqual(code, "CAMERA_PINS_REQUIRE_CAMERA_VERIFIED")

    def test_simulated_runs_do_not_need_the_file(self):
        args = parse(["--simulado", "--vigilancia-camara", "exigir", "--verificacion-camara", "no/existe.json"])
        self.assertIsNone(check_floor(args))

    def test_measured_inversion_and_limits_are_applied_to_the_real_servo(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = parse([*self.BASE, "--verificacion-camara", verification_file(tmp, pan_invert=False, tilt_invert=True)])
            logs: list[str] = []
            setup = build_floor(args, None, logs.append)
        axes = setup.watch._servo._axes
        self.assertEqual((axes["pan"].channel, axes["pan"].invert, axes["pan"].limits), ("P0", False, (-10.0, 10.0)))
        self.assertEqual((axes["tilt"].channel, axes["tilt"].invert, axes["tilt"].limits), ("P2", True, (-5.0, 10.0)))
        self.assertTrue(any("límites medidos" in line for line in logs), logs)
        self.assertTrue(any("AVISO" in line and "recortad" in line for line in logs), logs)  # tilt -30 > -5

    def test_wide_measured_range_is_applied_and_clipping_hint_mentions_rango_amplio(self):
        def entry(channel, axis, high, low):
            return {"canal": channel, "eje": axis, "estado": "completa",
                    "rango_util": {"positivo_deg": high, "negativo_deg": low, "minimo_visible_deg": 5.0},
                    "conclusion": {"canal": channel, "eje": axis, "ok": True, "invertir_sugerido": False}}
        with tempfile.TemporaryDirectory() as tmp:
            wide = verification_file(tmp, extra=[entry("P0", "pan", 30.0, -30.0), entry("P2", "tilt", 30.0, -30.0)])
            logs: list[str] = []
            setup = build_floor(parse([*self.BASE, "--verificacion-camara", wide]), None, logs.append)
            axes = setup.watch._servo._axes
            self.assertEqual(axes["pan"].limits, (-30.0, 30.0))
            self.assertEqual(axes["tilt"].limits, (-30.0, 30.0))
            self.assertFalse(any("AVISO" in line for line in logs), logs)
            narrow = verification_file(tmp)
            logs = []
            build_floor(parse([*self.BASE, "--verificacion-camara", narrow]), None, logs.append)
        self.assertTrue(any("--rango-amplio" in line for line in logs), logs)

    def test_the_watch_gets_a_closed_motion_gate_until_the_runner_binds_it(self):
        args = parse(["--simulado", "--vigilancia-camara", "observar"])
        setup = build_floor(args, SimWorld(SimConfig()), lambda text: None)
        self.assertFalse(setup.gate())
        setup.gate.bind(lambda: True)
        self.assertTrue(setup.gate())
        self.assertIs(setup.watch._motion_allowed, setup.gate)


class PanelTextTests(unittest.TestCase):
    def test_card_warns_that_the_camera_does_not_protect_and_shows_unavailable_cliff(self):
        from robotica.web_panel_page import PAGE_HTML

        self.assertIn("la cámara no protege ante bordes ni agua; solo los grises (precipicio) paran", PAGE_HTML)
        self.assertIn("NO_DISPONIBLE", PAGE_HTML)
        self.assertIn("precipicio: ", PAGE_HTML)

    def test_off_camera_while_driving_is_bad_in_avisar_and_exigir(self):
        from robotica.web_panel_page import PAGE_HTML

        body = PAGE_HTML.split("function renderFloor", 1)[1].split("function renderOdometry", 1)[0]
        self.assertIn("en_marcha", body)
        self.assertIn('health === "OFF"', body)
        self.assertIn("espera_arranque", body)


if __name__ == "__main__":
    unittest.main()
