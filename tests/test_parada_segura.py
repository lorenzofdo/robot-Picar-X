"""Decisión de seguridad: ante pérdida de enlace o cualquier fallo, el robot PARA de inmediato y se enclava."""
from __future__ import annotations

import subprocess
import sys
import textwrap
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch

from robotica import mission_cli
from robotica.autonomy import AutonomyConfig, AutonomyPolicy, DriveMode, MotionState
from robotica.mission_runner import MissionConfig
from robotica.robot_hat_motion_backend import (
    RobotHatV4MotionBackend, install_last_resort_stop, stop_last_resort,
)
from robotica.sensor_timeout import SENSOR_READ_TIMEOUT_S, SensorTimeout, bounded
from robotica.stop_arbiter import StopSource
from test_mission_cli import CONFIRMED
from test_mission_runner import World, build, start_at

SRC = Path(__file__).resolve().parents[1] / "src"


def blind_zero_autonomy(mode=DriveMode.ESPERAR):
    return AutonomyConfig(mode=mode, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.5, max_blind_s=0.0)


class LinkTimeoutTests(unittest.TestCase):
    def test_default_link_timeout_is_half_a_second(self):
        self.assertEqual(MissionConfig(drive_s=5).link_timeout_s, 0.5)

    def test_link_timeout_limits(self):
        MissionConfig(drive_s=5, link_timeout_s=0.3)
        for bad in (0.1, 1.5, 3.0):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                MissionConfig(drive_s=5, link_timeout_s=bad)

    def test_link_loss_latches_within_half_second_plus_one_tick(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        world.script.append((1.0, lambda: setattr(world, "heartbeat", False)))
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "STOPPED:LINK_LOST")
        snap = world.bus.latest()
        self.assertGreater(snap["link_lost_age_s"], 0.5)
        self.assertLessEqual(snap["link_lost_age_s"], 0.7)
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])


class ZeroBlindToleranceTests(unittest.TestCase):
    def test_policy_holds_in_the_same_cycle_with_invalid_sensor(self):
        policy = AutonomyPolicy(blind_zero_autonomy())
        now = 0.0
        for _ in range(30):  # arranca y reanuda: crucero
            policy.step(150.0, now)
            now += 0.1
        self.assertIs(policy.state, MotionState.CRUISE)
        command = policy.step(None, now)
        self.assertEqual((command.speed, command.state, command.reason),
                         (0.0, MotionState.HOLD, "SENSOR_INVALID"))

    def test_resume_still_needs_valid_clear_path(self):
        policy = AutonomyPolicy(blind_zero_autonomy())
        now = 0.0
        for _ in range(30):
            policy.step(150.0, now)
            now += 0.1
        policy.step(None, now)
        now += 0.1
        command = policy.step(150.0, now)
        self.assertEqual((command.speed, command.reason), (0.0, "CONFIRMING_PATH_CLEAR"))

    def test_default_keeps_tolerance_for_other_modes(self):
        self.assertEqual(AutonomyConfig(mode=DriveMode.ESPERAR, stop_cm=20, avoid_cm=40, clear_cm=60).max_blind_s, 0.6)

    def test_negative_blind_is_rejected(self):
        with self.assertRaises(ValueError):
            AutonomyConfig(mode=DriveMode.ESPERAR, stop_cm=20, avoid_cm=40, clear_cm=60, max_blind_s=-0.1)

    def test_mission_cli_sets_zero_tolerance_in_wait_modes(self):
        for mode in ("esperar", "sortear"):
            with self.subTest(mode=mode):
                args = mission_cli._parser().parse_args([*CONFIRMED, "--modo", mode])
                self.assertEqual(mission_cli._autonomy(args).max_blind_s, 0.0)

    def test_line_mode_tolerates_short_ultrasonic_gaps_only_if_configured(self):
        # Revisión 10 dic: en línea cada lectura -1 suelta paraba y exigía 2 s de vía libre.
        args = mission_cli._parser().parse_args([*CONFIRMED, "--modo", "linea"])
        self.assertEqual(mission_cli._autonomy(args).max_blind_s, mission_cli.DEFAULT_LINE_MAX_BLIND_S)
        self.assertLessEqual(mission_cli.DEFAULT_LINE_MAX_BLIND_S, 0.5)
        args = mission_cli._parser().parse_args([*CONFIRMED, "--modo", "linea", "--max-ciego-s", "0"])
        self.assertEqual(mission_cli._autonomy(args).max_blind_s, 0.0)

    def test_runner_stops_on_the_first_invalid_reading(self):
        world = World(distances=lambda t: None if t >= 1.0 else 150.0)
        runner = build(world, drive_s=6.0)
        runner._policy_factory = lambda: AutonomyPolicy(blind_zero_autonomy())
        start_at(world, 0.2)
        times = []
        original = world.drive_forward
        world.drive_forward = lambda speed: (times.append(world.t), original(speed))
        runner._hooks.drive = world
        world.exit_at = 4.0
        runner.run()
        self.assertTrue(times)
        self.assertLess(max(times), 1.0)  # ningún avance desde la primera lectura inválida


class LineModeZeroBlindTests(unittest.TestCase):
    def test_line_drive_holds_in_the_same_cycle_with_invalid_ultrasonic(self):
        from robotica.line_drive import LineDrivePolicy
        from robotica.line_follow import LineFollowPolicy
        from test_line_follow import make_calibration, readings

        policy = LineDrivePolicy(blind_zero_autonomy(DriveMode.LINEA), LineFollowPolicy(make_calibration()))
        centered, now = readings(0.0, 1.0, 0.0), 0.0
        for _ in range(40):
            command = policy.step(150.0, now, centered)
            now = round(now + 0.1, 6)
        self.assertGreater(command.speed, 0.0)
        command = policy.step(None, now, centered)
        self.assertEqual((command.speed, command.reason), (0.0, "SENSOR_INVALID"))


class BoundedReadTests(unittest.TestCase):
    def test_timeout_constant_is_at_most_300_ms(self):
        self.assertLessEqual(SENSOR_READ_TIMEOUT_S, 0.3)

    def test_returns_value_and_propagates_errors(self):
        self.assertEqual(bounded(lambda: 42, 0.3)(), 42)

        def boom():
            raise ValueError("i2c")

        with self.assertRaises(ValueError):
            bounded(boom, 0.3)()

    def test_hung_read_raises_sensor_timeout_without_blocking(self):
        release = threading.Event()
        read = bounded(lambda: release.wait(5.0), 0.05)
        started = time.monotonic()
        try:
            with self.assertRaises(SensorTimeout):
                read()
            self.assertLess(time.monotonic() - started, 0.5)
        finally:
            release.set()

    def test_second_call_while_thread_is_hung_fails_fast_and_spawns_nothing(self):
        release = threading.Event()
        calls = []

        def slow():
            calls.append(1)
            release.wait(5.0)

        read = bounded(slow, 0.05)
        try:
            with self.assertRaises(SensorTimeout):
                read()
            started = time.monotonic()
            with self.assertRaises(SensorTimeout):
                read()
            self.assertLess(time.monotonic() - started, 0.04)
            self.assertEqual(len(calls), 1)
        finally:
            release.set()

    def test_first_call_gets_the_longer_budget_for_loading_the_sdk(self):
        def slow_first(state=[0]):
            state[0] += 1
            if state[0] == 1:
                time.sleep(0.15)
            return state[0]

        read = bounded(slow_first, 0.05, first_timeout_s=1.0)
        self.assertEqual(read(), 1)
        self.assertEqual(read(), 2)

    def test_daemon_thread_does_not_keep_the_process_alive(self):
        code = ("import time; from robotica.sensor_timeout import bounded\n"
                "read = bounded(lambda: time.sleep(30), 0.05)\n"
                "try:\n    read()\nexcept Exception as e:\n    print(type(e).__name__)\n")
        done = subprocess.run([sys.executable, "-I", "-c", f"import sys; sys.path.insert(0, r'{SRC}')\n{code}"],
                              capture_output=True, text=True, timeout=10)
        self.assertEqual(done.stdout.strip(), "SensorTimeout")


class SensorTimeoutStopsMissionTests(unittest.TestCase):
    def _latched(self, world, runner):
        start_at(world, 0.2)
        world.exit_at = 4.0
        outcome = runner.run()
        latched = world.arbiter.latched
        self.assertIsNotNone(latched)
        self.assertEqual((latched.source, latched.reason), (StopSource.MISSION, "SENSOR_TIMEOUT"))
        self.assertEqual(outcome, "STOPPED:MISSION")
        self.assertEqual(world.bus.latest()["stop_reason"], "SENSOR_TIMEOUT")
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])

    def test_ultrasonic_timeout_latches_stop(self):
        world = World()
        runner = build(world, drive_s=10.0)
        real = world.read

        def read():
            if world.t >= 1.0:
                raise SensorTimeout("ultrasonido")
            return real()

        runner._hooks.read_distance = read
        self._latched(world, runner)
        self.assertEqual(world.events.count(("forward", 0.30)) > 0, True)

    def test_grayscale_timeout_latches_stop(self):
        world = World()
        runner = build(world, drive_s=10.0)
        policy = types.SimpleNamespace(
            step=lambda d, t, g=None: AutonomyPolicy(blind_zero_autonomy()).step(150.0, t))
        runner._policy_factory = lambda: policy

        def gray():
            if world.t >= 1.0:
                raise SensorTimeout("grises")
            return (0.0, 1.0, 0.0)

        runner._hooks.read_grayscale = gray
        self._latched(world, runner)

    def test_cli_wraps_distance_and_gray_readers_with_the_cap(self):
        release = threading.Event()
        hang = lambda: release.wait(5.0)  # noqa: E731
        args = mission_cli._parser().parse_args([*CONFIRMED, "--modo", "linea"])
        try:
            with patch.object(mission_cli, "_raw_distance_reader", return_value=hang), \
                    patch.object(mission_cli, "_raw_gray_reader", return_value=hang), \
                    patch.object(mission_cli, "SENSOR_READ_TIMEOUT_S", 0.05), \
                    patch.object(mission_cli, "SENSOR_FIRST_READ_TIMEOUT_S", 0.05):
                for factory in (mission_cli._distance_reader, mission_cli._gray_reader):
                    with self.subTest(factory=factory.__name__), self.assertRaises(SensorTimeout):
                        factory(args)()
        finally:
            release.set()


class ApplyRaceTests(unittest.TestCase):
    def test_stop_latched_between_check_and_write_never_writes_drive(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        note = runner._note_motion

        def note_then_stop(command):
            note(command)
            if command.speed > 0:  # la PARADA llega justo después de la comprobación del bucle
                world.arbiter.request(StopSource.PANEL, "race")

        runner._note_motion = note_then_stop
        world.exit_at = 3.0
        runner.run()
        self.assertNotIn(("forward", 0.30), world.events)
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])


class ConfirmedExternalStopTests(unittest.TestCase):
    def _run(self, fail_stop):
        world = World()
        requests = []
        runner = build(world, drive_s=10.0)
        runner._hooks.request_external_stop = lambda reason, confirmada=False: requests.append(
            (reason, confirmada)) or True
        start_at(world, 0.2)

        def panel_stop():
            world.fail_stop = fail_stop
            world.bus.submit_stop("p")

        world.script.append((1.0, panel_stop))
        world.exit_at = 3.0
        runner.run()
        return requests

    def test_confirmed_stop_is_flagged_confirmed(self):
        self.assertEqual(self._run(False), [("PANEL", True)])

    def test_failed_stop_is_not_flagged_confirmed(self):
        self.assertEqual(self._run(True), [("PANEL", False)])

    def test_cli_hook_forwards_confirmada(self):
        calls = []
        with patch("robotica.heartbeat.request_external_stop",
                   lambda reason, **kw: calls.append((reason, kw)) or True):
            hook = mission_cli.external_stop_hook(Path("run"))
            hook("LINK_LOST", confirmada=True)
            hook("LINK_LOST")
        self.assertEqual([kw["confirmada"] for _, kw in calls], [True, False])


class ExitSafetyTests(unittest.TestCase):
    def test_exception_in_the_loop_stops_and_centers(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)

        def boom(distance, elapsed, *rest):
            if elapsed > 0.5:
                raise RuntimeError("fallo de política")
            return AutonomyPolicy(blind_zero_autonomy()).step(150.0, elapsed)

        runner._policy_factory = lambda: types.SimpleNamespace(step=boom)
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "INTERNAL_ERROR")
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])
        self.assertEqual(world.arbiter.latched.source, StopSource.INTERNAL_ERROR)

    def test_exception_writing_motors_stops_and_centers(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)

        def broken(speed):
            raise OSError("i2c")

        world.drive_forward = broken
        runner._hooks.drive = types.SimpleNamespace(drive_forward=broken, stop=world.stop)
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "INTERNAL_ERROR")
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])

    def test_process_exit_request_stops_and_centers(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        world.exit_at = 1.0
        self.assertEqual(runner.run(), "STOPPED:OPERATOR_SIGNAL")
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])


class FakeSdk:
    def __init__(self, log):
        self.log = log
        sdk = self

        class Motor:
            def __init__(self, pwm, pin):
                self.name = pwm

            def speed(self, value):
                sdk.log.append((self.name, value))

        self.Motor, self.PWM, self.Pin = Motor, (lambda c: c), (lambda p: p)


class LastResortStopTests(unittest.TestCase):
    def _backend(self):
        log = []
        backend = RobotHatV4MotionBackend(sdk_loader=lambda: FakeSdk(log))
        backend.drive_forward(0.3)
        log.clear()
        return backend, log

    def test_registers_once_with_atexit_and_stops_both_motors(self):
        backend, log = self._backend()
        registered = []
        install_last_resort_stop(backend, register=registered.append)
        install_last_resort_stop(backend, register=registered.append)
        self.assertEqual(len(registered), 1)
        registered[0]()
        self.assertEqual(log, [("P12", 0), ("P13", 0)])

    def test_never_raises_even_if_stop_and_steering_fail(self):
        class Broken:
            def stop(self):
                raise OSError("i2c")

        steering = types.SimpleNamespace(last_angle_deg=10.0,
                                         center=lambda: (_ for _ in ()).throw(OSError("servo")))
        self.assertFalse(stop_last_resort(Broken(), steering))

    def test_centers_steering_only_if_it_was_ever_commanded(self):
        backend, _ = self._backend()
        centered = []
        used = types.SimpleNamespace(last_angle_deg=12.0, center=lambda: centered.append("c"))
        unused = types.SimpleNamespace(last_angle_deg=None, center=lambda: centered.append("n"))
        self.assertTrue(stop_last_resort(backend, used))
        self.assertTrue(stop_last_resort(backend, unused))
        self.assertEqual(centered, ["c"])

    def test_before_any_motor_command_touches_nothing(self):
        loaded = []
        backend = RobotHatV4MotionBackend(sdk_loader=lambda: loaded.append(1))
        self.assertTrue(stop_last_resort(backend, None))
        self.assertEqual(loaded, [])

    def _child(self, ending):
        script = textwrap.dedent(f"""
            import sys
            sys.path.insert(0, r"{SRC}")
            from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend, install_last_resort_stop

            class Motor:
                def __init__(self, pwm, pin): self.n = pwm
                def speed(self, v): print("speed", self.n, v, flush=True)

            class Sdk:
                Motor = Motor
                PWM = staticmethod(lambda c: c)
                Pin = staticmethod(lambda p: p)

            backend = RobotHatV4MotionBackend(sdk_loader=lambda: Sdk)
            backend.drive_forward(0.3)
            install_last_resort_stop(backend)
            {ending}
        """)
        done = subprocess.run([sys.executable, "-I", "-c", script], capture_output=True, text=True, timeout=20)
        return done.stdout.splitlines()

    def test_atexit_stops_on_normal_exit_sys_exit_and_uncaught_exception(self):
        for ending in ("pass", "sys.exit(3)", "raise RuntimeError('x')"):
            with self.subTest(ending=ending):
                lines = self._child(ending)
                self.assertEqual(lines[-2:], ["speed P12 0", "speed P13 0"])


if __name__ == "__main__":
    unittest.main()
