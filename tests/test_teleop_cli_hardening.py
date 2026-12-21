"""Lanzador del mando: orden de cierre, señales, precipicio por defecto y URL con clave."""

import io
import os
import signal
import threading
import unittest
from contextlib import redirect_stderr
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from robotica import teleop_cli, teleop_hardware, teleop_server

TOKEN = "token-de-prueba-123456"


def parse(*argv: str):
    return teleop_cli.build_parser().parse_args(list(argv))


class RecordingController:
    def __init__(self, events: list[str]) -> None:
        self.events = events
        self.closed = False

    def start(self) -> None:
        self.events.append("start")

    def request_stop(self, reason: str) -> None:
        self.events.append(f"request_stop:{reason}")

    def close(self) -> None:
        self.events.append("close")

    def snapshot(self) -> dict:
        return {"distancia_cm": 50.0}


def run_main(argv, *, tty: bool, events: list[str] | None = None):
    events = [] if events is None else events
    controller = RecordingController(events)
    stop = threading.Event()
    stop.set()
    err = io.StringIO()
    original_stop = teleop_server.TeleopServer.stop

    def recording_stop(self) -> None:
        events.append("server_stop")
        original_stop(self)

    with patch.object(teleop_cli, "_make_limits", return_value=SimpleNamespace()), redirect_stderr(err), \
            patch.object(teleop_cli, "_stderr_is_tty", return_value=tty), \
            patch.object(teleop_server.TeleopServer, "stop", recording_stop), \
            patch.dict(os.environ, {"UAX_PANEL_TOKEN": TOKEN}):
        code = teleop_cli.main(argv, stop_event=stop,
                               build_simulated=lambda a, lim: (controller, lambda: events.append("closer")),
                               build_hardware=lambda a, lim: (controller, lambda: events.append("closer")))
    return code, events, err.getvalue()


class ShutdownOrderTests(unittest.TestCase):
    def test_controller_is_stopped_and_closed_before_server(self) -> None:
        code, events, _ = run_main(["--simulado", "--host", "127.0.0.1", "--puerto", "8771", "--sin-camara"],
                                   tty=True)
        self.assertEqual(code, 0)
        self.assertLess(events.index("request_stop:CIERRE"), events.index("close"))
        self.assertLess(events.index("close"), events.index("server_stop"))
        self.assertEqual(events[-1], "closer")

    def test_controller_still_closed_if_server_cannot_start(self) -> None:
        import socket

        events: list[str] = []
        with socket.socket() as busy:
            busy.bind(("127.0.0.1", 0))
            busy.listen(1)
            code, _, _ = run_main(["--simulado", "--host", "127.0.0.1", "--sin-camara",
                                   "--puerto", str(busy.getsockname()[1])], tty=True, events=events)
        self.assertEqual(code, 1)
        self.assertIn("request_stop:CIERRE", events)
        self.assertIn("close", events)

    def test_failing_request_stop_does_not_skip_close(self) -> None:
        events: list[str] = []

        class Broken(RecordingController):
            def request_stop(self, reason: str) -> None:
                raise RuntimeError("boom")

        controller = Broken(events)
        teleop_cli._shutdown_controller(controller)
        self.assertEqual(events, ["close"])


class SignalTests(unittest.TestCase):
    def test_term_hup_and_quit_share_one_handler(self) -> None:
        registered: dict[int, object] = {}
        stop = threading.Event()
        with patch.object(teleop_cli.signal, "signal", side_effect=lambda n, h: registered.update({n: h})):
            teleop_cli._install_signals(stop)
        expected = {getattr(signal, name) for name in ("SIGTERM", "SIGHUP", "SIGQUIT") if hasattr(signal, name)}
        self.assertEqual(set(registered), expected)
        self.assertIn(signal.SIGTERM, registered)
        next(iter(registered.values()))(signal.SIGTERM, None)
        self.assertTrue(stop.is_set())


class CliffDefaultTests(unittest.TestCase):
    def build_cliff(self, *extra: str) -> bool:
        captured: dict = {}

        def fake_build(**kwargs):
            captured.update(kwargs)
            return "controller", lambda: None

        args = parse("--ultrasonido", "D2:D3", "--run-dir", "ruta", *extra)
        with patch.object(teleop_hardware, "build_hardware_controller", fake_build):
            teleop_cli._default_hardware(args, SimpleNamespace())
        return captured["cliff"]

    def test_cliff_is_on_by_default_in_hardware(self) -> None:
        self.assertTrue(self.build_cliff())
        self.assertTrue(self.build_cliff("--precipicio"))  # se conserva por compatibilidad

    def test_cliff_off_only_with_named_authorization(self) -> None:
        self.assertFalse(self.build_cliff("--sin-precipicio-autorizado-por", "ana"))

    def test_validation_of_cliff_flags(self) -> None:
        self.assertIsNotNone(teleop_cli.validate_args(
            parse("--ultrasonido", "D2:D3", "--sin-precipicio-autorizado-por", "  ")))
        self.assertIsNotNone(teleop_cli.validate_args(
            parse("--ultrasonido", "D2:D3", "--precipicio", "--sin-precipicio-autorizado-por", "ana")))
        self.assertIsNone(teleop_cli.validate_args(
            parse("--ultrasonido", "D2:D3", "--sin-precipicio-autorizado-por", "ana")))

    def test_disabling_cliff_in_hardware_warns_on_stderr(self) -> None:
        _, _, err = run_main(["--ultrasonido", "D2:D3", "--host", "127.0.0.1", "--puerto", "8772",
                              "--sin-camara", "--sin-precipicio-autorizado-por", "ana"], tty=True)
        self.assertIn("AVISO", err)
        self.assertIn("precipicio", err.lower())
        self.assertIn("ana", err)

    def test_no_warning_in_simulation_or_by_default(self) -> None:
        _, _, err = run_main(["--simulado", "--host", "127.0.0.1", "--puerto", "8773", "--sin-camara"], tty=True)
        self.assertNotIn("precipicio", err.lower())

    def test_calibration_error_hint_mentions_authorization_flag(self) -> None:
        self.assertIn("--sin-precipicio-autorizado-por", teleop_cli._explain("CLIFF_CALIBRATION_INVALID:x"))


class UrlPrintingTests(unittest.TestCase):
    def test_key_in_url_only_on_a_terminal(self) -> None:
        _, _, tty_err = run_main(["--simulado", "--host", "127.0.0.1", "--puerto", "8774", "--sin-camara"],
                                 tty=True)
        self.assertIn(f"?clave={TOKEN}", tty_err)
        _, _, pipe_err = run_main(["--simulado", "--host", "127.0.0.1", "--puerto", "8775", "--sin-camara"],
                                  tty=False)
        self.assertNotIn(TOKEN, pipe_err)
        self.assertNotIn("clave=", pipe_err.replace("?clave=<", ""))
        self.assertIn("http://127.0.0.1:8775/", pipe_err)
        self.assertIn("UAX_PANEL_TOKEN", pipe_err)

    def test_module_documents_private_wpa2_wifi(self) -> None:
        self.assertIn("WPA2", teleop_cli.__doc__)
        self.assertIn("WPA2", teleop_server.__doc__)


if __name__ == "__main__":
    unittest.main()


class CameraInvertFlagsTests(unittest.TestCase):
    def build_kwargs(self, *extra: str) -> dict:
        captured: dict = {}

        def fake_build(**kwargs):
            captured.update(kwargs)
            return "controller", lambda: None

        args = parse("--ultrasonido", "D2:D3", "--run-dir", "ruta", "--camara-pan", "P0", "--camara-tilt", "P2", *extra)
        with patch.object(teleop_hardware, "build_hardware_controller", fake_build):
            teleop_cli._default_hardware(args, SimpleNamespace())
        return captured

    def test_camera_axes_not_inverted_by_default(self) -> None:
        kwargs = self.build_kwargs()
        self.assertFalse(kwargs["invertir_pan"])
        self.assertFalse(kwargs["invertir_tilt"])

    def test_invert_flags_reach_the_hardware_builder(self) -> None:
        kwargs = self.build_kwargs("--invertir-tilt")
        self.assertTrue(kwargs["invertir_tilt"])
        self.assertFalse(kwargs["invertir_pan"])
        self.assertTrue(self.build_kwargs("--invertir-pan")["invertir_pan"])

    def test_camera_servo_receives_inversion(self) -> None:
        from unittest.mock import MagicMock
        fake_module = MagicMock()
        with patch.dict("sys.modules", {"robotica.camera_servo": fake_module}):
            teleop_hardware._camera_servo("P0", "P2", "P1", SimpleNamespace(pan_limits_deg=(-1, 1), tilt_limits_deg=(-1, 1)),
                                          invert_tilt=True)
        kwargs = fake_module.RobotHatCameraServo.call_args.kwargs
        self.assertTrue(kwargs["invert_tilt"])
        self.assertFalse(kwargs["invert_pan"])
