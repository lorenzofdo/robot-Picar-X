"""Pruebas de centrado de ruedas: lógica, CLI, stop_arbiter, offset y simulado."""

from __future__ import annotations

import io
import json
import unittest

from robotica.center_wheels import center_wheels
from robotica.center_wheels_cli import main
from robotica.steering_backend import RobotHatV4SteeringBackend
from robotica.stop_arbiter import StopArbiter, StopSource

CONFIRM = ["--ruedas-elevadas", "--interruptor-hat-accesible"]


class FakeDrive:
    def __init__(self, *, fail_stop: bool = False, initial_speed: float = 0.4) -> None:
        self.speed = initial_speed
        self.stops = 0
        self.fail_stop = fail_stop
        self.forward_calls = 0

    def drive_forward(self, speed_fraction: float) -> None:
        self.forward_calls += 1
        self.speed = float(speed_fraction)

    def stop(self) -> None:
        self.stops += 1
        if self.fail_stop:
            raise RuntimeError("STOP_BROKEN")
        self.speed = 0.0


class FakeServo:
    def __init__(self, log: list[float], fail_at: int | None = None) -> None:
        self.log, self.fail_at = log, fail_at

    def angle(self, value: float) -> None:
        self.log.append(float(value))
        if self.fail_at is not None and len(self.log) >= self.fail_at:
            raise RuntimeError("SERVO_FAIL")


class FakeSdk:
    def __init__(self, log: list[float], fail_at: int | None = None) -> None:
        self.log, self.fail_at = log, fail_at

    def Servo(self, channel: str) -> FakeServo:  # noqa: N802
        return FakeServo(self.log, self.fail_at)


def make_steering(log: list[float], *, offset: float = 0.0, invert: bool = False,
                  fail_at: int | None = None, initial_logical: float | None = None):
    backend = RobotHatV4SteeringBackend(
        channel="P1", offset_deg=offset, invert=invert,
        sdk_loader=lambda: FakeSdk(log, fail_at))
    if initial_logical is not None:
        backend.set_steering(initial_logical)
    return backend


class CenterWheelsLogicTests(unittest.TestCase):
    def test_from_positive_angle_centers_to_zero(self) -> None:
        angles: list[float] = []
        drive = FakeDrive(initial_speed=0.3)
        steering = make_steering(angles, initial_logical=15.0)
        result = center_wheels(drive=drive, steering=steering, arbiter=StopArbiter(),
                               channel="P1", offset_deg=0.0, invert=False)
        self.assertEqual(result.outcome, "CENTERED")
        self.assertEqual(steering.last_angle_deg, 0.0)
        self.assertEqual(angles[-1], 0.0)
        self.assertEqual(drive.speed, 0.0)
        self.assertTrue(result.traction_stopped)
        self.assertGreaterEqual(drive.stops, 1)

    def test_from_negative_angle_centers_to_zero(self) -> None:
        angles: list[float] = []
        drive = FakeDrive()
        steering = make_steering(angles, initial_logical=-20.0)
        result = center_wheels(drive=drive, steering=steering, arbiter=StopArbiter())
        self.assertEqual(result.outcome, "CENTERED")
        self.assertEqual(result.logical_deg, 0.0)
        self.assertEqual(angles[-1], 0.0)
        self.assertEqual(drive.speed, 0.0)

    def test_traction_stays_zero_even_if_already_centered(self) -> None:
        angles: list[float] = []
        drive = FakeDrive(initial_speed=0.5)
        steering = make_steering(angles, initial_logical=0.0)
        result = center_wheels(drive=drive, steering=steering, arbiter=StopArbiter())
        self.assertEqual(result.outcome, "CENTERED")
        self.assertEqual(drive.speed, 0.0)
        self.assertEqual(drive.forward_calls, 0)

    def test_stop_latched_does_not_energize_steering(self) -> None:
        angles: list[float] = []
        drive = FakeDrive(initial_speed=0.2)
        steering = make_steering(angles, initial_logical=12.0)
        before = list(angles)
        arbiter = StopArbiter()
        arbiter.request(StopSource.PANEL, "PANEL_STOP")
        result = center_wheels(drive=drive, steering=steering, arbiter=arbiter,
                               channel="P1", offset_deg=0.0, invert=False)
        self.assertEqual(result.outcome, "STOP_LATCHED")
        self.assertIn("PANEL", result.reason or "")
        self.assertEqual(angles, before)  # center() no se llamó
        self.assertEqual(drive.speed, 0.0)
        self.assertTrue(result.traction_stopped)

    def test_offset_is_applied_on_physical_zero(self) -> None:
        angles: list[float] = []
        drive = FakeDrive()
        steering = make_steering(angles, offset=3.0, invert=False, initial_logical=10.0)
        result = center_wheels(drive=drive, steering=steering, arbiter=StopArbiter(),
                               offset_deg=3.0, invert=False)
        self.assertEqual(result.outcome, "CENTERED")
        self.assertEqual(result.logical_deg, 0.0)
        self.assertEqual(angles[-1], 3.0)  # 0 lógico + offset

    def test_offset_with_invert(self) -> None:
        angles: list[float] = []
        drive = FakeDrive()
        steering = make_steering(angles, offset=2.0, invert=True, initial_logical=8.0)
        result = center_wheels(drive=drive, steering=steering, arbiter=StopArbiter(),
                               offset_deg=2.0, invert=True)
        self.assertEqual(result.outcome, "CENTERED")
        # lógico 0, invertido sigue 0, + offset 2
        self.assertEqual(angles[-1], 2.0)

    def test_hardware_failure_on_center_stops_and_latches(self) -> None:
        angles: list[float] = []
        drive = FakeDrive(initial_speed=0.4)
        steering = make_steering(angles, fail_at=1)  # falla al centrar (primera angle())
        arbiter = StopArbiter()
        result = center_wheels(drive=drive, steering=steering, arbiter=arbiter)
        self.assertEqual(result.outcome, "HARDWARE_ERROR")
        self.assertEqual(result.reason, "RuntimeError")
        self.assertEqual(drive.speed, 0.0)
        self.assertTrue(result.traction_stopped)
        self.assertTrue(arbiter())
        self.assertEqual(arbiter.latched.source, StopSource.INTERNAL_ERROR)

    def test_stop_failure_reports_hardware_error(self) -> None:
        angles: list[float] = []
        drive = FakeDrive(fail_stop=True)
        steering = make_steering(angles)
        arbiter = StopArbiter()
        result = center_wheels(drive=drive, steering=steering, arbiter=arbiter)
        self.assertEqual(result.outcome, "HARDWARE_ERROR")
        self.assertEqual(result.reason, "STOP_FAILED")
        self.assertTrue(arbiter())


class CenterWheelsCliTests(unittest.TestCase):
    def run_cli(self, argv, *, drive=None, steering_log=None, offset=0.0, invert=True,
                arbiter=None, fail_at=None):
        out = io.StringIO()
        angles = steering_log if steering_log is not None else []
        drive = drive or FakeDrive()

        def steering_factory(channel, offset_deg, invert_flag):
            return make_steering(angles, offset=offset_deg, invert=invert_flag, fail_at=fail_at)

        code = main(
            argv,
            drive_factory=lambda: drive,
            steering_factory=steering_factory,
            arbiter_factory=(lambda: arbiter) if arbiter is not None else StopArbiter,
            stdout=out,
        )
        text = out.getvalue().strip()
        payload = json.loads(text) if text else {}
        return code, payload, drive, angles

    def test_simulado_exits_zero(self) -> None:
        code, payload, drive, angles = self.run_cli(["--simulado"])
        self.assertEqual(code, 0)
        self.assertEqual(payload["outcome"], "CENTERED")
        self.assertTrue(payload["simulated"])
        self.assertEqual(payload["logical_deg"], 0.0)
        self.assertEqual(drive.speed, 0.0)
        self.assertEqual(angles[-1], 0.0)  # invert default: (-0)+0 = 0

    def test_simulado_with_offset(self) -> None:
        code, payload, drive, angles = self.run_cli(
            ["--simulado", "--offset-direccion", "4", "--no-invertir-direccion"])
        self.assertEqual(code, 0)
        self.assertEqual(payload["offset_deg"], 4.0)
        self.assertEqual(angles[-1], 4.0)
        self.assertEqual(drive.speed, 0.0)

    def test_real_without_confirmations_exits_2(self) -> None:
        code, payload, drive, angles = self.run_cli([])
        self.assertEqual(code, 2)
        self.assertEqual(payload["outcome"], "CONFIG_ERROR")
        self.assertEqual(drive.stops, 0)
        self.assertEqual(angles, [])

    def test_real_with_confirmations_centers(self) -> None:
        code, payload, drive, angles = self.run_cli([*CONFIRM, "--offset-direccion", "1"])
        self.assertEqual(code, 0)
        self.assertEqual(payload["outcome"], "CENTERED")
        self.assertFalse(payload["simulated"])
        self.assertEqual(drive.speed, 0.0)

    def test_latched_arbiter_exits_1_without_steering(self) -> None:
        arbiter = StopArbiter()
        arbiter.request(StopSource.KEYBOARD, "SPACE")
        angles: list[float] = []
        code, payload, drive, _ = self.run_cli(["--simulado"], steering_log=angles, arbiter=arbiter)
        self.assertEqual(code, 1)
        self.assertEqual(payload["outcome"], "STOP_LATCHED")
        self.assertEqual(angles, [])
        self.assertEqual(drive.speed, 0.0)

    def test_invalid_channel_exits_2(self) -> None:
        out = io.StringIO()
        with self.assertRaises(SystemExit) as caught:
            main(["--simulado", "--servo-direccion", "P99"], stdout=out)
        self.assertEqual(caught.exception.code, 2)

    def test_invalid_offset_exits_2(self) -> None:
        out = io.StringIO()
        with self.assertRaises(SystemExit) as caught:
            main(["--simulado", "--offset-direccion", "20"], stdout=out)
        self.assertEqual(caught.exception.code, 2)

    def test_hardware_error_exits_1(self) -> None:
        code, payload, drive, _ = self.run_cli(["--simulado"], fail_at=1)
        self.assertEqual(code, 1)
        self.assertEqual(payload["outcome"], "HARDWARE_ERROR")
        self.assertEqual(drive.speed, 0.0)


if __name__ == "__main__":
    unittest.main()
