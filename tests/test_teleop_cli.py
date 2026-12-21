"""Pruebas del lanzador del mando: parseo de argumentos y arranque/cierre con controlador inyectado."""

import io
import os
import threading
import unittest
from contextlib import redirect_stderr
from types import SimpleNamespace
from unittest.mock import patch

from robotica import teleop_cli


class FakeController:
    def __init__(self) -> None:
        self.started = self.closed = 0
        self.stops: list[str] = []

    def start(self) -> None:
        self.started += 1

    def request_stop(self, reason: str) -> None:
        self.stops.append(reason)

    def close(self) -> None:  # idempotente, como el real
        self.closed = 1

    def snapshot(self) -> dict:
        return {"modo": "MANDO", "distancia_cm": 50.0}


def parse(*argv: str):
    return teleop_cli.build_parser().parse_args(list(argv))


class ParserTests(unittest.TestCase):
    def test_defaults(self) -> None:
        args = parse("--simulado")
        self.assertEqual((args.host, args.puerto, args.velocidad_max), ("0.0.0.0", 8090, 0.6))
        self.assertEqual(args.servo_direccion, "P1")
        self.assertIsNone(args.camara_pan)
        self.assertFalse(args.sin_camara)

    def test_ultrasound_and_channels(self) -> None:
        args = parse("--ultrasonido", "D2:D3", "--camara-pan", "p0", "--camara-tilt", "P2")
        self.assertEqual((args.ultrasonido, args.camara_pan, args.camara_tilt), (("D2", "D3"), "P0", "P2"))

    def test_invalid_values_exit_with_usage_error(self) -> None:
        for argv in (["--velocidad-max", "1.5"], ["--velocidad-max", "0"], ["--puerto", "70000"],
                     ["--ultrasonido", "D2"], ["--camara-pan", "X1"], ["--offset-direccion", "40"]):
            with self.subTest(argv=argv), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as ctx:
                parse(*argv)
            self.assertEqual(ctx.exception.code, 2)

    def test_validation_rules(self) -> None:
        self.assertIsNotNone(teleop_cli.validate_args(parse()))  # sin ultrasonido ni simulado
        self.assertIsNone(teleop_cli.validate_args(parse("--simulado")))
        self.assertIsNotNone(teleop_cli.validate_args(parse("--simulado", "--camara-pan", "P0")))
        self.assertIsNotNone(teleop_cli.validate_args(
            parse("--simulado", "--camara-pan", "P0", "--camara-tilt", "P0")))
        self.assertIsNotNone(teleop_cli.validate_args(
            parse("--simulado", "--camara-pan", "P1", "--camara-tilt", "P2")))


class TokenTests(unittest.TestCase):
    def test_env_token_generated_or_rejected_when_short(self) -> None:
        with patch.dict(os.environ, {"UAX_PANEL_TOKEN": "x" * 20}):
            self.assertEqual(teleop_cli.resolve_token(), ("x" * 20, None))
        with patch.dict(os.environ, {"UAX_PANEL_TOKEN": "corta"}):
            self.assertIsNone(teleop_cli.resolve_token()[0])
        with patch.dict(os.environ, {}, clear=True):
            token, error = teleop_cli.resolve_token()
            self.assertGreaterEqual(len(token), 16)
            self.assertIsNone(error)


class MainTests(unittest.TestCase):
    def run_main(self, argv, **kwargs):
        controller = FakeController()
        closed = []
        stop = threading.Event()
        stop.set()  # arranca y cierra enseguida
        limits = SimpleNamespace(max_speed=0.6)
        err = io.StringIO()
        with patch.object(teleop_cli, "_make_limits", return_value=limits), redirect_stderr(err), \
                patch.object(teleop_cli, "_stderr_is_tty", return_value=True), \
                patch.dict(os.environ, {"UAX_PANEL_TOKEN": "token-de-prueba-123456"}):
            code = teleop_cli.main(
                argv, stop_event=stop,
                build_simulated=lambda args, lim: (controller, lambda: closed.append("sim")),
                build_hardware=lambda args, lim: (controller, lambda: closed.append("hw")), **kwargs)
        return code, controller, closed, err.getvalue()

    def test_simulated_starts_prints_url_and_closes_everything(self) -> None:
        code, controller, closed, err = self.run_main(["--simulado", "--host", "127.0.0.1", "--puerto", "8765"])
        self.assertEqual(code, 0)
        self.assertEqual((controller.started, controller.closed, closed), (1, 1, ["sim"]))
        self.assertIn("http://127.0.0.1:8765/?clave=token-de-prueba-123456", err)

    def test_lan_host_prints_lan_warning_and_default_stays_lan(self) -> None:
        self.assertEqual("0.0.0.0", parse("--simulado").host)  # el móvil entra por la wifi
        _, _, _, err = self.run_main(["--simulado", "--host", "0.0.0.0", "--puerto", "8771", "--sin-camara"])
        self.assertIn("accesible desde la red", err)
        _, _, _, err = self.run_main(["--simulado", "--host", "127.0.0.1", "--puerto", "8772", "--sin-camara"])
        self.assertNotIn("accesible desde la red", err)

    def test_hardware_factory_used_without_simulado(self) -> None:
        code, controller, closed, _ = self.run_main(
            ["--ultrasonido", "D2:D3", "--host", "127.0.0.1", "--sin-camara", "--puerto", "8766"])
        self.assertEqual((code, closed, controller.closed), (0, ["hw"], 1))

    def test_usage_errors_return_2_without_building_controller(self) -> None:
        code, controller, closed, err = self.run_main([])
        self.assertEqual((code, controller.started, closed), (2, 0, []))
        self.assertIn("--ultrasonido", err)

    def test_speed_above_safe_limit_warns(self) -> None:
        _, _, _, err = self.run_main(["--simulado", "--host", "127.0.0.1", "--puerto", "8767",
                                      "--velocidad-max", "0.9", "--sin-camara"])
        self.assertIn("AVISO", err)

    def test_factory_failure_returns_1_and_never_leaks_traceback(self) -> None:
        def broken(args, limits):
            raise RuntimeError("sin hardware")

        stop = threading.Event()
        stop.set()
        err = io.StringIO()
        with patch.object(teleop_cli, "_make_limits", return_value=SimpleNamespace()), redirect_stderr(err):
            code = teleop_cli.main(["--simulado"], stop_event=stop, build_simulated=broken)
        self.assertEqual(code, 1)
        self.assertIn("No se pudo preparar", err.getvalue())

    def test_hardware_runtime_errors_give_clear_message(self) -> None:
        for reason, expected in (("ARM_FAILED", "armar"), ("CLIFF_CALIBRATION_INVALID: x", "calibración")):
            def broken(args, limits, reason=reason):
                raise RuntimeError(reason)

            err = io.StringIO()
            with patch.object(teleop_cli, "_make_limits", return_value=SimpleNamespace()), redirect_stderr(err):
                code = teleop_cli.main(["--ultrasonido", "D2:D3"], build_hardware=broken)
            self.assertEqual(code, 1)
            self.assertIn(expected, err.getvalue())

    def test_new_hardware_options_parse(self) -> None:
        args = parse("--simulado", "--grises", "a3,a4,a5", "--invertir-direccion", "--calibracion-grises", "c.json")
        self.assertEqual((args.grises, args.invertir_direccion), (("A3", "A4", "A5"), True))
        self.assertTrue(parse("--simulado").invertir_direccion)
        self.assertFalse(parse("--simulado", "--no-invertir-direccion").invertir_direccion)
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            parse("--grises", "A1,A1,A2")

    def test_port_in_use_closes_controller(self) -> None:
        import socket

        with socket.socket() as busy:
            busy.bind(("127.0.0.1", 0))
            busy.listen(1)
            port = str(busy.getsockname()[1])
            code, controller, _, _ = self.run_main(
                ["--simulado", "--host", "127.0.0.1", "--puerto", port, "--sin-camara"])
        self.assertEqual((code, controller.started, controller.closed), (1, 0, 1))


if __name__ == "__main__":
    unittest.main()
