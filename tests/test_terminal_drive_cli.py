from __future__ import annotations

from datetime import datetime, timezone
import io
import json
import signal
import unittest

from robotica import terminal_drive_cli
from robotica.contracts import ObservationQuality, SensorObservation

NOW = datetime(2026, 11, 17, tzinfo=timezone.utc)
CONFIRMED = [
    "--ultrasonido", "D2:D3", "--umbral-obstaculo-cm", "25", "--recorrido-s", "3",
    "--cableado-verificado", "--zona-despejada-confirmada",
    "--interruptor-hat-accesible", "--avance-fisico-supervisado",
]


class FakeReader:
    def read(self, sensor_id):
        return SensorObservation(sensor_id, 120.0, "cm", NOW, ObservationQuality.VALID)


class FakeBackend:
    def __init__(self):
        self.events = []

    def drive_forward(self, speed_fraction):
        self.events.append(("forward", speed_fraction))

    def stop(self):
        self.events.append(("stop",))


class Harness:
    """Reloj falso; simula Ctrl+C tras ``ctrl_c_after`` segundos del primer avance."""

    def __init__(self, ctrl_c_after=4.0):
        self.now = 0.0
        self.backend = FakeBackend()
        self.flag = terminal_drive_cli.StopFlag()
        self.out = io.StringIO()
        self.prompts = []
        self._ctrl_c_at = None
        self._ctrl_c_after = ctrl_c_after

    def wait(self, seconds):
        self.now += seconds
        if self._ctrl_c_at is not None and self.now >= self._ctrl_c_at:
            self._ctrl_c_at = None
            self.flag.requested = True

    def input(self, prompt):
        self.prompts.append(prompt)
        if len(self.prompts) == 1 and self._ctrl_c_after is not None:
            self._ctrl_c_at = self.now + self._ctrl_c_after
        return ""

    def main(self, argv, **overrides):
        kwargs = {
            "reader_factory": lambda pins: FakeReader(), "backend_factory": lambda: self.backend,
            "input_func": self.input, "stdout": self.out, "monotonic": lambda: self.now,
            "wait": self.wait, "stop_flag": self.flag,
        }
        kwargs.update(overrides)
        return terminal_drive_cli.main(argv, **kwargs)

    def summary(self):
        return json.loads(self.out.getvalue().strip().splitlines()[-1])


class TerminalDriveCliTests(unittest.TestCase):
    def test_requires_confirmations_before_building_hardware(self):
        built = []
        harness = Harness()
        code = harness.main(
            ["--ultrasonido", "D2:D3", "--umbral-obstaculo-cm", "25", "--recorrido-s", "3"],
            backend_factory=lambda: built.append(1), reader_factory=lambda pins: built.append(2),
        )
        self.assertEqual(code, 2)
        self.assertEqual(built, [])
        self.assertIn("SUPERVISED_PHYSICAL_CONFIRMATION_REQUIRED", harness.out.getvalue())

    def test_full_demo_reads_stops_on_ctrl_c_and_runs_timed_route(self):
        harness = Harness(ctrl_c_after=4.0)
        code = harness.main(CONFIRMED)
        summary = harness.summary()
        self.assertEqual(code, 0)
        self.assertEqual(summary["free_drive"]["outcome"], "OPERATOR_STOP")
        self.assertAlmostEqual(summary["free_drive"]["driven_s"], 4.0, delta=0.15)
        self.assertEqual(summary["route"]["outcome"], "TIME_LIMIT")
        self.assertAlmostEqual(summary["route"]["driven_s"], 3.0, delta=0.15)
        self.assertEqual(harness.backend.events, [("forward", 0.30), ("stop",), ("forward", 0.30), ("stop",)])
        self.assertIn("lectura 5:  120.0 cm", harness.out.getvalue())
        self.assertEqual(len(harness.prompts), 1)
        self.assertIn("  1...", harness.out.getvalue())

    def test_ctrl_c_during_route_countdown_cancels_without_driving_again(self):
        harness = Harness(ctrl_c_after=2.0)
        original_wait = harness.wait

        def wait(seconds):
            if seconds == 1.0:
                raise KeyboardInterrupt
            original_wait(seconds)

        code = harness.main(CONFIRMED, wait=wait)
        self.assertEqual(code, 130)
        self.assertEqual(harness.backend.events, [("forward", 0.30), ("stop",), ("stop",)])

    def test_without_ctrl_c_first_phase_stops_at_fifteen_seconds(self):
        harness = Harness(ctrl_c_after=None)
        code = harness.main(CONFIRMED)
        self.assertEqual(code, 1)
        self.assertEqual(harness.summary()["free_drive"]["outcome"], "TIME_LIMIT")
        self.assertLess(harness.summary()["free_drive"]["driven_s"], 15.2)

    def test_ctrl_c_at_prompt_cancels_with_zero_speed(self):
        harness = Harness()

        def cancel(prompt):
            raise KeyboardInterrupt

        code = harness.main(CONFIRMED, input_func=cancel)
        self.assertEqual(code, 130)
        self.assertEqual(harness.backend.events, [("stop",)])

    def test_failed_stop_on_cancel_warns_to_use_hat_switch(self):
        harness = Harness()

        class BrokenStop(FakeBackend):
            def stop(self):
                raise OSError("i2c")

        def cancel(prompt):
            raise KeyboardInterrupt

        code = harness.main(CONFIRMED, input_func=cancel, backend_factory=BrokenStop)
        self.assertEqual(code, 3)
        self.assertIn("INTERRUPTOR DE LA HAT", harness.out.getvalue())
        self.assertNotIn("se ordenó velocidad cero", harness.out.getvalue())

    def test_stop_error_while_driving_aborts_before_route(self):
        harness = Harness()

        class BrokenStop(FakeBackend):
            def stop(self):
                raise OSError("i2c")

        code = harness.main(CONFIRMED, backend_factory=BrokenStop)
        self.assertEqual(code, 1)
        self.assertEqual(len(harness.prompts), 1)
        self.assertEqual(harness.summary()["free_drive"]["outcome"], "STOP_ERROR")
        self.assertIn("INTERRUPTOR DE LA HAT", harness.out.getvalue())

    def test_termination_signal_skips_route(self):
        harness = Harness(ctrl_c_after=2.0)
        original_wait = harness.wait

        def wait(seconds):
            original_wait(seconds)
            if harness.flag.requested:
                harness.flag.terminate = True

        code = harness.main(CONFIRMED, wait=wait)
        self.assertEqual(code, 1)
        self.assertEqual(len(harness.prompts), 1)
        self.assertIsNone(harness.summary()["route"])
        self.assertEqual(harness.backend.events, [("forward", 0.30), ("stop",)])

    def test_rejects_out_of_range_values(self):
        for extra in (["--avance-max-s", "20"], ["--velocidad-fraccion", "0.5"], ["--recorrido-s", "30"]):
            with self.subTest(extra=extra), self.assertRaises(SystemExit):
                Harness().main([*CONFIRMED, *extra])

    def test_signal_handler_only_sets_flag_and_restores_previous_handler(self):
        flag = terminal_drive_cli.StopFlag()
        before = signal.getsignal(signal.SIGINT)
        with terminal_drive_cli._stop_signals(flag):
            signal.getsignal(signal.SIGINT)(signal.SIGINT, None)
        self.assertTrue(flag.requested)
        self.assertFalse(flag.terminate)
        self.assertIs(signal.getsignal(signal.SIGINT), before)

    def test_signal_handlers_are_restored_after_an_exception(self):
        names = [name for name in ("SIGINT", "SIGTERM", "SIGHUP") if hasattr(signal, name)]
        before = {name: signal.getsignal(getattr(signal, name)) for name in names}
        with self.assertRaises(RuntimeError):
            with terminal_drive_cli._stop_signals(terminal_drive_cli.StopFlag()):
                raise RuntimeError("fallo dentro de la fase")
        for name in names:
            self.assertIs(signal.getsignal(getattr(signal, name)), before[name])

    @unittest.skipUnless(hasattr(signal, "SIGHUP"), "requiere señales POSIX")
    def test_real_sigint_during_drive_stops_and_continues_to_route(self):
        import os

        harness = Harness(ctrl_c_after=None)
        sent = {"done": False}
        original_wait = harness.wait

        def wait(seconds):
            original_wait(seconds)
            if len(harness.prompts) == 1 and harness.now >= 2.0 and not sent["done"]:
                sent["done"] = True
                os.kill(os.getpid(), signal.SIGINT)

        code = harness.main(CONFIRMED, wait=wait)
        self.assertEqual(code, 0)
        self.assertEqual(harness.summary()["free_drive"]["outcome"], "OPERATOR_STOP")
        self.assertEqual(harness.summary()["route"]["outcome"], "TIME_LIMIT")


if __name__ == "__main__":
    unittest.main()
