from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace
import threading
import time
import unittest

from robotica.autonomy import AutonomyConfig, DriveMode
from robotica.contracts import ObservationQuality, SensorObservation
from robotica.control_bus import ControlBus
from robotica.mission_runner import MissionConfig, MissionHooks, MissionRunner
from robotica.stop_arbiter import StopArbiter, StopSource

BASE = datetime(2026, 11, 18, 18, 30, tzinfo=timezone.utc)



def _sin_hora(report):
    """El informe lleva la hora en que se conoció (reported_at): se comprueba y se quita."""
    assert report.get("reported_at"), report
    return {k: v for k, v in report.items() if k != "reported_at"}

class World:
    """Reloj, panel y robot simulados; ``script`` ejecuta acciones en ciertos tiempos."""

    def __init__(self, distances=None, *, heartbeat=True):
        self.t = 0.0
        self.distances = distances or (lambda t: 150.0)
        self.heartbeat = heartbeat
        self.events: list[tuple] = []
        self.script: list[tuple[float, callable]] = []
        self.exit_at: float | None = None
        self.armed_calls: list[bool] = []
        self.beats = 0
        self.fail_stop = False

    def monotonic(self) -> float:
        return self.t

    def wall(self) -> datetime:
        return BASE + timedelta(seconds=self.t)

    def wait(self, seconds: float) -> None:
        self.t = round(self.t + seconds, 6)
        if self.heartbeat:
            self.bus.heartbeat()
        for item in list(self.script):
            if self.t >= item[0]:
                self.script.remove(item)
                item[1]()

    def should_exit(self) -> bool:
        return self.exit_at is not None and self.t >= self.exit_at

    def read(self) -> SensorObservation:
        value = self.distances(self.t)
        if value is None:
            return SensorObservation("ultrasonic_front", None, "cm", self.wall(), ObservationQuality.INVALID, "NO_ECHO")
        return SensorObservation("ultrasonic_front", value, "cm", self.wall(), ObservationQuality.VALID)

    # motores y dirección
    def drive_forward(self, speed):
        self.events.append(("forward", speed))

    def stop(self):
        self.events.append(("stop",))
        if self.fail_stop:
            raise OSError("i2c")

    def set_steering(self, deg):
        self.events.append(("steer", deg))

    def center(self):
        self.events.append(("center",))


@dataclass
class FakeResult:
    decision: str
    confidence: float
    latency_ms: float
    reason: str
    category: str | None = None
    can_report_ok: bool = True  # modelo con clase sin_residuo


def build(world, *, drive_s=2.0, mode=DriveMode.ESPERAR, supervisor=(True, "OK"),
          capture=lambda: Path("foto.jpg"), classify=None, require_supervisor=True,
          on_round_end=None, **config_extra):
    arbiter = StopArbiter(monotonic=world.monotonic)
    bus = ControlBus(arbiter=arbiter, monotonic=world.monotonic)
    world.bus, world.arbiter = bus, arbiter
    hooks = MissionHooks(
        read_distance=world.read, drive=world, steering=world,
        beat_control=lambda: setattr(world, "beats", world.beats + 1) or True,
        set_armed=world.armed_calls.append,
        supervisor_ready=lambda: supervisor,
        capture_photo=capture,
        classify=classify or (lambda path: FakeResult("OK", 0.93, 41.0, "CONFIDENT")),
    )
    runner = MissionRunner(
        config=MissionConfig(drive_s=drive_s, require_supervisor=require_supervisor, **config_extra),
        autonomy=AutonomyConfig(mode=mode, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.5),
        hooks=hooks, bus=bus, arbiter=arbiter, monotonic=world.monotonic,
        wall_clock=world.wall, wait=world.wait, should_exit=world.should_exit,
        on_round_end=on_round_end,
    )
    runner.logs = []
    hooks.log = runner.logs.append
    return runner


def start_at(world, t, intent="inicio-1"):
    world.script.append((t, lambda: world.bus.submit_start(intent)))


def confirm_at(world, runner, t):
    world.script.append((t, runner.confirm_next_round))


class MissionRunnerTests(unittest.TestCase):
    def test_complete_mission_drives_stops_and_runs_local_ai(self):
        world = World()
        runner = build(world, drive_s=2.0)
        start_at(world, 0.3)
        world.exit_at = 4.0
        outcome = runner.run()
        snap = world.bus.latest()
        self.assertEqual(outcome, "ROUTE_COMPLETED")
        self.assertIn(("forward", 0.30), world.events)
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])
        self.assertEqual(snap["mission_phase"], "SAFE_STOPPED")
        self.assertEqual(snap["local_decision"], "OK")
        self.assertEqual(snap["local_latency_ms"], 41.0)
        self.assertFalse(snap["stop_latched"])
        self.assertEqual(world.armed_calls, [True, False])
        self.assertGreater(world.beats, 15)
        self.assertAlmostEqual(snap["elapsed_s"], 2.0, delta=0.15)

    def test_panel_stop_interrupts_driving(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        world.script.append((1.0, lambda: world.bus.submit_stop("p1")))
        world.exit_at = 2.0
        outcome = runner.run()
        self.assertEqual(outcome, "STOPPED:PANEL")
        snap = world.bus.latest()
        self.assertEqual(snap["mission_phase"], "SAFE_STOPPED")
        self.assertEqual(snap["local_decision"], "UNKNOWN")
        self.assertLess(snap["elapsed_s"], 1.0)
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])

    def test_link_loss_stops_within_timeout(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        world.script.append((1.0, lambda: setattr(world, "heartbeat", False)))
        world.exit_at = 3.0
        outcome = runner.run()
        self.assertEqual(outcome, "STOPPED:LINK_LOST")
        self.assertLess(world.bus.latest()["elapsed_s"], 1.0 + 1.0 + 0.2)

    def test_start_rejected_without_panel_link(self):
        world = World(heartbeat=False)
        runner = build(world)
        start_at(world, 0.2)
        world.exit_at = 1.0
        self.assertEqual(runner.run(), "EXITED_BEFORE_START")
        self.assertNotIn(("forward", 0.30), world.events)
        self.assertIn("LINK_NOT_ALIVE", world.bus.latest()["last_event"])

    def test_start_rejected_when_supervisor_not_ready(self):
        world = World()
        runner = build(world, supervisor=(False, "LATCHED"))
        start_at(world, 0.2)
        world.exit_at = 1.0
        self.assertEqual(runner.run(), "EXITED_BEFORE_START")
        self.assertIn("SUPERVISOR_NOT_READY:LATCHED", world.bus.latest()["last_event"])

    def test_supervisor_check_can_be_disabled_explicitly(self):
        world = World()
        runner = build(world, supervisor=(False, "ABSENT"), require_supervisor=False, drive_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 2.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")

    def test_operator_signal_before_start_exits_without_moving(self):
        world = World()
        runner = build(world)
        # Como el manejador real de Ctrl+C: enclava la parada y pide salir.
        def ctrl_c():
            world.arbiter.request(StopSource.OPERATOR_SIGNAL, "SIGINT")
            world.exit_at = world.t

        world.script.append((0.3, ctrl_c))
        self.assertEqual(runner.run(), "EXITED_BEFORE_START")
        self.assertEqual([e for e in world.events if e[0] == "forward"], [])

    def test_obstacle_hold_then_resume_in_wait_mode(self):
        world = World(distances=lambda t: 15.0 if 1.0 <= t < 1.5 else 150.0)
        runner = build(world, drive_s=3.0)
        start_at(world, 0.2)
        world.exit_at = 4.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        speeds = [e for e in world.events if e[0] in ("forward", "stop")]
        self.assertIn(("stop",), speeds[:-1])
        self.assertLessEqual({e[1] for e in world.events if e[0] == "steer"}, {0.0})

    def test_avoid_mode_steers(self):
        world = World(distances=lambda t: 35.0 if 1.0 <= t < 1.6 else 150.0)
        runner = build(world, drive_s=4.0, mode=DriveMode.SORTEAR)
        start_at(world, 0.2)
        world.exit_at = 5.0
        runner.run()
        steers = [e[1] for e in world.events if e[0] == "steer"]
        self.assertIn(-20.0, steers)
        self.assertIn(20.0, steers)
        self.assertIn(0.0, steers)

    def test_failed_stop_keeps_armed_for_external_supervisor(self):
        world = World()
        world.fail_stop = True
        runner = build(world, drive_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 2.0
        self.assertEqual(runner.run(), "STOP_FAILED")
        self.assertEqual(world.armed_calls, [True])
        self.assertTrue(world.arbiter())

    def test_capture_failure_gives_incidencia(self):
        world = World()
        runner = build(world, drive_s=1.0, capture=lambda: None)
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        self.assertEqual(world.bus.latest()["local_decision"], "INCIDENCIA")
        # Con capturas fallidas no hay fotos válidas suficientes para votar.
        self.assertEqual(world.bus.latest()["local_reason"], "INSUFFICIENT_PHOTOS")

    def test_model_exception_gives_incidencia(self):
        world = World()

        def broken(path):
            raise RuntimeError("modelo")

        runner = build(world, drive_s=1.0, classify=broken)
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        self.assertEqual(world.bus.latest()["local_decision"], "INCIDENCIA")

    def test_sensor_exception_is_treated_as_missing_reading(self):
        world = World()

        def boom():
            raise OSError("i2c")

        runner = build(world, drive_s=3.0)
        runner._hooks.read_distance = boom
        start_at(world, 0.2)
        world.exit_at = 4.0
        runner.run()
        forwards = [e for e in world.events if e[0] == "forward"]
        self.assertLessEqual(len(forwards), 7)  # para tras ~0,6 s sin lectura válida

    def test_watchdog_keeps_alive_during_slow_inspection(self):
        import time as real_time

        world = World()
        pings = []

        def slow_classify(path):
            real_time.sleep(0.5)
            return FakeResult("OK", 0.9, 500.0, "CONFIDENT")

        runner = build(world, drive_s=1.0, classify=slow_classify)
        runner._hooks.notify_watchdog = lambda: pings.append(real_time.monotonic())
        start_at(world, 0.2)
        world.exit_at = 2.0
        before = len(pings)
        runner.run()
        self.assertGreater(len(pings) - before, 1)
        self.assertEqual(world.bus.latest()["local_decision"], "OK")

    def test_stop_arriving_during_sensor_read_prevents_further_forward(self):
        world = World()
        runner = build(world, drive_s=10.0)
        reads = {"n": 0}

        def read_and_maybe_stop():
            reads["n"] += 1
            if reads["n"] == 12:  # ya en marcha (tras ~0,5 s de confirmación)
                world.bus.submit_stop("durante-lectura")
                world.events.append(("stop-requested",))
            return world.read()

        runner._hooks.read_distance = read_and_maybe_stop
        start_at(world, 0.2)
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "STOPPED:PANEL")
        marker = world.events.index(("stop-requested",))
        self.assertTrue(any(e[0] == "forward" for e in world.events[:marker]))
        self.assertFalse(any(e[0] == "forward" for e in world.events[marker:]))

    def test_actuation_exception_mid_mission_stops_and_disarms(self):
        world = World()
        calls = {"n": 0}
        original = world.drive_forward

        def flaky(speed):
            calls["n"] += 1
            if calls["n"] == 3:
                raise OSError("i2c")
            original(speed)

        world.drive_forward = flaky
        runner = build(world, drive_s=5.0)
        start_at(world, 0.2)
        world.exit_at = 2.0
        self.assertEqual(runner.run(), "INTERNAL_ERROR")
        self.assertEqual(world.armed_calls, [True, False])
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])

    def test_arm_failure_never_moves(self):
        world = World()

        def refuse(armed):
            if armed:
                raise RuntimeError("ARM_FAILED")
            world.armed_calls.append(armed)

        runner = build(world, drive_s=5.0)
        runner._hooks.set_armed = refuse
        start_at(world, 0.2)
        world.exit_at = 1.0
        self.assertEqual(runner.run(), "INTERNAL_ERROR")
        self.assertEqual([e for e in world.events if e[0] == "forward"], [])

    def test_panel_stop_in_idle_keeps_serving_until_exit(self):
        world = World()
        runner = build(world)
        world.script.append((0.3, lambda: world.bus.submit_stop("reposo")))
        world.exit_at = 2.0
        self.assertEqual(runner.run(), "EXITED_BEFORE_START")
        self.assertGreaterEqual(world.t, 2.0)
        self.assertEqual(world.bus.latest()["mission_phase"], "SAFE_STOPPED")

    def test_stop_during_inspection_is_not_hidden(self):
        world = World()

        def classify(path):
            world.arbiter.request(StopSource.KEYBOARD, "KEY_SPACE")
            return FakeResult("OK", 0.9, 10.0, "CONFIDENT")

        runner = build(world, drive_s=1.0, classify=classify)
        start_at(world, 0.2)
        world.exit_at = 2.0
        self.assertEqual(runner.run(), "STOPPED:KEYBOARD")
        self.assertIn("KEYBOARD", str(world.bus.latest()))

    def test_stopped_state_published_before_inspection(self):
        world = World()
        seen = {}

        def classify(path):
            seen.update(world.bus.latest())
            return FakeResult("OK", 0.9, 10.0, "CONFIDENT")

        runner = build(world, drive_s=1.0, classify=classify)
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        self.assertEqual(seen["speed"], 0.0)
        self.assertEqual(seen["last_event"], "STATION_REACHED")

    def test_stop_retried_before_declaring_failure(self):
        world = World()
        attempts = {"n": 0}
        original = world.stop

        def flaky_stop():
            moved = any(e[0] == "forward" for e in world.events)
            if moved:
                attempts["n"] += 1
                if attempts["n"] == 1:  # el primer stop tras haberse movido (el final) falla
                    raise OSError("i2c")
            original()

        world.stop = flaky_stop
        runner = build(world, drive_s=2.0)
        start_at(world, 0.2)
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        self.assertEqual(world.armed_calls, [True, False])

    def test_supervisor_lost_while_driving_stops(self):
        world = World()
        runner = build(world, drive_s=10.0)
        runner._hooks.supervisor_ready = lambda: (world.t < 1.5, "LATCHED" if world.t >= 1.5 else "OK")
        start_at(world, 0.2)
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "STOPPED:SUPERVISOR")

    def test_latched_stop_is_also_requested_from_external_supervisor(self):
        world = World()
        requests = []
        runner = build(world, drive_s=10.0)
        runner._hooks.request_external_stop = lambda reason, confirmada=False: requests.append(reason) or True
        start_at(world, 0.2)
        world.script.append((1.5, lambda: world.bus.submit_stop("p")))
        world.exit_at = 2.5
        runner.run()
        self.assertEqual(requests, ["PANEL"])

    def test_clean_completion_does_not_request_external_stop(self):
        world = World()
        requests = []
        runner = build(world, drive_s=1.0)
        runner._hooks.request_external_stop = lambda reason, confirmada=False: requests.append(reason) or True
        start_at(world, 0.2)
        world.exit_at = 2.5
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        self.assertEqual(requests, [])

    def test_unwritable_heartbeat_never_moves(self):
        world = World()
        runner = build(world, drive_s=5.0)
        runner._hooks.beat_control = lambda: False
        start_at(world, 0.2)
        world.exit_at = 1.0
        self.assertEqual(runner.run(), "INTERNAL_ERROR")
        self.assertEqual([e for e in world.events if e[0] == "forward"], [])

    def test_avoid_give_up_latches_mission_stop(self):
        world = World(distances=lambda t: 35.0 if t > 1.2 else 150.0)
        runner = build(world, drive_s=20.0, mode=DriveMode.SORTEAR)
        start_at(world, 0.2)
        world.exit_at = 12.0
        self.assertEqual(runner.run(), "STOPPED:MISSION")
        self.assertIn(world.arbiter.latched.reason, {"AVOID_TIMEOUT", "AVOID_TOTAL_TIME_EXCEEDED"})

    def test_waste_category_is_published(self):
        world = World()
        runner = build(world, drive_s=1.0,
                       classify=lambda path: FakeResult("INCIDENCIA", 0.91, 30.0, "WASTE_DETECTED", "plastico"))
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        snap = world.bus.latest()
        self.assertEqual((snap["local_decision"], snap["local_category"]), ("INCIDENCIA", "plastico"))

    def test_station_votes_over_several_photos(self):
        world = World()
        results = iter([FakeResult("OK", 0.9, 10.0, "CLASSIFIED", "sin_residuo"),
                        FakeResult("INCIDENCIA", 0.8, 10.0, "WASTE_DETECTED", "plastico"),
                        FakeResult("OK", 0.9, 10.0, "CLASSIFIED", "sin_residuo")])
        logged = []
        runner = build(world, drive_s=1.0, classify=lambda path: next(results))
        runner._hooks.station_photos = 3
        runner._hooks.log_incident = lambda **kw: logged.append(kw) or None
        start_at(world, 0.2)
        world.exit_at = 3.0
        runner.run()
        snap = world.bus.latest()
        # Una sola foto con residuo basta para INCIDENCIA: el error grave es el falso OK.
        self.assertEqual((snap["local_decision"], snap["local_category"], snap["local_photos"]),
                         ("INCIDENCIA", "plastico", 3))
        self.assertEqual(len(logged), 1)

    def test_last_valid_distance_reaches_report_preparation(self):
        world = World()
        seen = {}

        def prepare(photo, **kwargs):
            seen.update(kwargs)
            return None

        runner = build(world, drive_s=1.0)
        runner._hooks.prepare_report = prepare
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        self.assertEqual(seen["distance"].value, 150.0)

    # --- informe externo en segundo plano ---------------------------------
    def _api_runner(self, world, send, *, request=True, log_api=None):
        runner = build(world, drive_s=1.0)
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(
            ok=request, request=object() if request else None, reason=None if request else "NO_DISTANCE")
        runner._hooks.send_report = send
        runner._hooks.log_api = log_api
        start_at(world, 0.2)
        world.exit_at = 2.0
        return runner

    @staticmethod
    def _wait_until(cond, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not cond():
            time.sleep(0.01)

    def test_api_report_available_in_snapshot_and_logged(self):
        world, logged = World(), []
        result = SimpleNamespace(state="AVAILABLE", reason="OK", latency_ms=812.4, report=SimpleNamespace(
            observacion="obs", riesgo="BAJO", recomendacion="rec"))
        runner = self._api_runner(world, lambda req: result, log_api=lambda *a, **k: logged.append(k))
        runner.run()
        self._wait_until(lambda: runner.snapshot()["api_state"] == "AVAILABLE")
        snap = runner.snapshot()
        self.assertEqual(snap["api_state"], "AVAILABLE")
        self.assertEqual(_sin_hora(snap["api_report"]), {"observacion": "obs", "riesgo": "BAJO", "recomendacion": "rec",
                                              "reason": "OK", "latency_ms": 812.4})
        self._wait_until(lambda: logged)
        self.assertEqual(len(logged), 1)

    def test_slow_send_does_not_delay_safe_stopped_and_is_pending(self):
        world, gate = World(), threading.Event()
        runner = self._api_runner(world, lambda req: gate.wait(5) and None)
        seen = []
        world.script.append((1.9, lambda: seen.append(world.bus.latest())))
        started = time.monotonic()
        runner.run()
        elapsed = time.monotonic() - started
        try:
            self.assertLess(elapsed, 2.0)
            self.assertEqual(seen[0]["mission_phase"], "SAFE_STOPPED")
            self.assertEqual(seen[0]["api_state"], "PENDING")
            self.assertIsNone(seen[0]["api_report"])
            events_before = list(world.events)
            gate.set()
            self._wait_until(lambda: runner.snapshot()["api_state"] != "PENDING")
            self.assertEqual(world.events, events_before)
            self.assertEqual(world.bus.latest()["mission_phase"], "SAFE_STOPPED")
        finally:
            gate.set()

    def test_send_exception_becomes_client_error(self):
        world = World()

        def boom(request):
            raise RuntimeError("fallo")

        runner = self._api_runner(world, boom)
        runner.run()
        self._wait_until(lambda: runner.snapshot()["api_state"] == "UNAVAILABLE")
        snap = runner.snapshot()
        self.assertEqual(snap["api_report"]["reason"], "CLIENT_ERROR")
        self.assertEqual(snap["mission_phase"], "SAFE_STOPPED")

    def test_log_failure_does_not_break_report(self):
        world = World()
        result = SimpleNamespace(state="UNAVAILABLE", reason="TIMEOUT", latency_ms=10000.0, report=None)

        def bad_log(*a, **k):
            raise OSError("disco")

        runner = self._api_runner(world, lambda req: result, log_api=bad_log)
        runner.run()
        self._wait_until(lambda: runner.snapshot()["api_state"] == "UNAVAILABLE")
        self.assertEqual(_sin_hora(runner.snapshot()["api_report"]), {"reason": "TIMEOUT", "latency_ms": 10000.0})

    def test_no_report_request_is_unavailable_and_never_sends(self):
        world, calls = World(), []
        runner = self._api_runner(world, calls.append, request=False)
        runner.run()
        snap = world.bus.latest()
        self.assertEqual(snap["api_state"], "UNAVAILABLE")
        self.assertIn("reason", snap["api_report"])
        self.assertEqual(calls, [])

    def test_api_not_requested_without_send_hook(self):
        world = World()
        runner = build(world, drive_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        snap = world.bus.latest()
        self.assertEqual((snap["api_state"], snap["api_report"]), ("NOT_REQUESTED", None))

    def test_config_validation(self):
        for kwargs in ({"drive_s": 0.5}, {"drive_s": 3601}, {"drive_s": 5, "tick_s": 1.0},
                       {"drive_s": 5, "link_timeout_s": 3.0}, {"drive_s": 5, "link_timeout_s": 1.5}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                MissionConfig(**kwargs)


class StationByObstacleTests(unittest.TestCase):
    def test_bay_reached_after_seconds_of_obstacle_and_inspected(self):
        world = World(distances=lambda t: 15.0 if t >= 1.0 else 150.0)
        runner = build(world, drive_s=20.0, station_by_obstacle_s=2.0)
        start_at(world, 0.2)
        world.exit_at = 8.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        snap = world.bus.latest()
        self.assertIn("STATION_BY_OBSTACLE", runner.logs)
        self.assertEqual(snap["local_decision"], "OK")
        self.assertGreaterEqual(snap["station_hold_s"], 2.0)
        self.assertLess(snap["elapsed_s"], 6.0)
        self.assertEqual(world.armed_calls, [True, False])

    def test_obstacle_removed_before_limit_resets_counter_and_resumes(self):
        world = World(distances=lambda t: 15.0 if 1.0 <= t < 2.0 else 150.0)
        runner = build(world, drive_s=6.0, station_by_obstacle_s=2.0)
        start_at(world, 0.2)
        seen = []
        world.script.append((1.8, lambda: seen.append(world.bus.latest()["station_hold_s"])))
        world.script.append((3.5, lambda: seen.append(world.bus.latest()["station_hold_s"])))
        world.exit_at = 9.0
        runner.run()
        self.assertNotIn("STATION_BY_OBSTACLE", runner.logs)
        self.assertGreater(seen[0], 0.0)
        self.assertIsNone(seen[1])

    def test_invalid_sensor_never_counts_as_bay(self):
        world = World(distances=lambda t: None if t >= 1.0 else 150.0)
        runner = build(world, drive_s=6.0, station_by_obstacle_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 10.0
        runner.run()
        self.assertNotIn("STATION_BY_OBSTACLE", runner.logs)
        self.assertIsNone(world.bus.latest()["station_hold_s"])

    def test_require_station_without_bay_stops_without_inspection(self):
        world = World()
        runner = build(world, drive_s=2.0, station_by_obstacle_s=5.0, require_station=True)
        start_at(world, 0.2)
        world.exit_at = 6.0
        outcome = runner.run()
        snap = world.bus.latest()
        self.assertEqual(outcome, "STOPPED:MISSION")
        self.assertEqual(snap["stop_reason"], "STATION_NOT_REACHED")
        self.assertEqual(snap["local_photos"], 0)
        self.assertEqual(snap["local_decision"], "UNKNOWN")

    def test_without_bay_and_not_required_inspects_at_end(self):
        world = World()
        runner = build(world, drive_s=2.0, station_by_obstacle_s=5.0)
        start_at(world, 0.2)
        world.exit_at = 6.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        self.assertEqual(world.bus.latest()["local_decision"], "OK")

    def test_config_validation(self):
        for extra in ({"station_by_obstacle_s": 0.5}, {"station_by_obstacle_s": 31},
                      {"station_by_obstacle_s": float("nan")}, {"rounds": 0}, {"rounds": 11},
                      {"rounds": True}, {"rounds": 2.0}):
            with self.subTest(extra=extra), self.assertRaises(ValueError):
                MissionConfig(drive_s=5, **extra)


class RoundsTests(unittest.TestCase):
    def test_three_rounds_need_three_starts(self):
        world = World()
        reports = []
        runner = build(world, drive_s=1.5, rounds=3,
                       on_round_end=lambda k, o, snap: reports.append((k, o, snap)))
        for index, t in enumerate((0.3, 6.0, 12.0), start=1):
            start_at(world, t, f"inicio-{index}")
        confirm_at(world, runner, 5.0)
        confirm_at(world, runner, 11.0)
        world.exit_at = 18.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        self.assertEqual([r[:2] for r in reports], [(1, "ROUTE_COMPLETED"), (2, "ROUTE_COMPLETED")])
        self.assertEqual(world.armed_calls, [True, False] * 3)
        self.assertEqual(runner.rounds_started, 3)
        snap = world.bus.latest()
        self.assertEqual((snap["ronda"], snap["rondas"]), (3, 3))
        self.assertEqual(reports[0][2]["ronda"], 1)
        self.assertEqual(sum(1 for m in runner.logs if m == "LOCAL_DECISION:OK"), 3)

    def test_round_two_does_not_start_without_new_start(self):
        world = World()
        runner = build(world, drive_s=1.5, rounds=2)
        start_at(world, 0.3, "inicio-1")
        world.exit_at = 12.0
        runner.run()
        self.assertEqual(world.armed_calls, [True, False])
        snap = world.bus.latest()
        self.assertEqual((snap["mission_phase"], snap["ronda"]), ("IDLE", 2))
        self.assertEqual(runner.rounds_started, 1)

    def test_start_pressed_during_round_does_not_start_next(self):
        world = World()
        runner = build(world, drive_s=2.0, rounds=2)
        start_at(world, 0.3, "inicio-1")
        world.script.append((1.0, lambda: world.bus.submit_start("pulsado-de-mas")))
        world.exit_at = 10.0
        runner.run()
        self.assertEqual(world.armed_calls, [True, False])

    def test_reused_start_id_is_rejected(self):
        world = World()
        runner = build(world, drive_s=1.5, rounds=2)
        start_at(world, 0.3, "inicio-1")
        start_at(world, 6.0, "inicio-1")
        confirm_at(world, runner, 5.0)
        world.exit_at = 10.0
        runner.run()
        self.assertEqual(world.armed_calls, [True, False])
        self.assertTrue(any("INTENT_ID_USED" in m for m in runner.logs))

    def test_round_two_requires_live_link(self):
        world = World()
        runner = build(world, drive_s=1.5, rounds=2)
        start_at(world, 0.3, "inicio-1")
        world.script.append((3.0, lambda: setattr(world, "heartbeat", False)))
        world.script.append((9.0, lambda: world.bus.submit_start("inicio-2")))
        confirm_at(world, runner, 8.0)
        world.exit_at = 12.0
        runner.run()
        self.assertEqual(world.armed_calls, [True, False])
        self.assertTrue(any("LINK_NOT_ALIVE" in m for m in runner.logs))

    def test_round_two_requires_supervisor_ready(self):
        world = World()
        state = {"ready": (True, "OK")}
        runner = build(world, drive_s=1.5, rounds=2)
        runner._hooks.supervisor_ready = lambda: state["ready"]
        start_at(world, 0.3, "inicio-1")
        world.script.append((3.0, lambda: state.update(ready=(False, "STALE"))))
        world.script.append((6.0, lambda: world.bus.submit_start("inicio-2")))
        confirm_at(world, runner, 5.0)
        world.exit_at = 9.0
        runner.run()
        self.assertEqual(world.armed_calls, [True, False])
        self.assertTrue(any("SUPERVISOR_NOT_READY" in m for m in runner.logs))

    def test_latched_stop_in_round_one_means_no_round_two(self):
        world = World()
        reports = []
        runner = build(world, drive_s=10.0, rounds=3,
                       on_round_end=lambda k, o, snap: reports.append(k))
        start_at(world, 0.2, "inicio-1")
        world.script.append((1.0, lambda: world.bus.submit_stop("p1")))
        world.script.append((3.0, lambda: world.bus.submit_start("inicio-2")))
        world.exit_at = 8.0
        self.assertEqual(runner.run(), "STOPPED:PANEL")
        self.assertEqual(reports, [])
        self.assertEqual(world.armed_calls, [True, False])
        snap = world.bus.latest()
        self.assertEqual((snap["mission_phase"], snap["stop_latched"]), ("SAFE_STOPPED", True))

    def test_latched_stop_while_waiting_round_two_never_moves(self):
        world = World()
        runner = build(world, drive_s=1.5, rounds=2)
        start_at(world, 0.3, "inicio-1")
        world.script.append((5.0, lambda: world.bus.submit_stop("p2")))
        world.script.append((6.0, lambda: world.bus.submit_start("inicio-2")))
        world.exit_at = 9.0
        runner.run()
        self.assertEqual(world.armed_calls, [True, False])
        self.assertTrue(world.bus.latest()["stop_latched"])

    def test_round_two_gets_clean_state_and_station_hold(self):
        world = World(distances=lambda t: 15.0 if t >= 7.0 else 150.0)
        runner = build(world, drive_s=3.0, rounds=2, station_by_obstacle_s=1.0)
        start_at(world, 0.3, "inicio-1")
        start_at(world, 6.0, "inicio-2")
        confirm_at(world, runner, 5.0)
        world.exit_at = 14.0
        runner.run()
        snap = world.bus.latest()
        self.assertEqual(snap["ronda"], 2)
        self.assertIn("STATION_BY_OBSTACLE", runner.logs)
        self.assertEqual(world.armed_calls, [True, False, True, False])

    def test_default_single_round_reports_round_one(self):
        world = World()
        runner = build(world, drive_s=1.5)
        start_at(world, 0.3)
        world.exit_at = 5.0
        runner.run()
        snap = world.bus.latest()
        self.assertEqual((snap["ronda"], snap["rondas"]), (1, 1))


class RoundConfirmationTests(unittest.TestCase):
    def test_round_two_rejected_without_r_and_accepted_after_r_plus_new_start(self):
        world = World()
        runner = build(world, drive_s=1.5, rounds=2)
        start_at(world, 0.3, "inicio-1")
        start_at(world, 6.0, "inicio-2")  # sin R: rechazado
        seen = []
        world.script.append((6.5, lambda: seen.append(world.bus.latest()["waiting_round_confirmation"])))
        confirm_at(world, runner, 7.0)
        start_at(world, 8.0, "inicio-3")
        world.exit_at = 14.0
        runner.run()
        self.assertTrue(any("START_REJECTED:inicio-2:ROUND_NOT_CONFIRMED" in m for m in runner.logs))
        self.assertEqual(seen, [True])
        self.assertEqual(runner.rounds_started, 2)
        self.assertEqual(world.armed_calls, [True, False, True, False])
        self.assertFalse(world.bus.latest()["waiting_round_confirmation"])

    def test_confirmation_is_consumed_when_round_starts(self):
        world = World()
        runner = build(world, drive_s=1.5, rounds=3)
        start_at(world, 0.3, "inicio-1")
        confirm_at(world, runner, 5.0)
        start_at(world, 6.0, "inicio-2")
        start_at(world, 12.0, "inicio-3")  # sin segunda R
        world.exit_at = 18.0
        runner.run()
        self.assertEqual(runner.rounds_started, 2)
        self.assertTrue(any("START_REJECTED:inicio-3:ROUND_NOT_CONFIRMED" in m for m in runner.logs))

    def test_r_before_incident_ack_is_ignored_with_message(self):
        world = World()
        runner = build(world, drive_s=1.5, rounds=2, classify=INCIDENT)
        start_at(world, 0.3, "inicio-1")
        confirm_at(world, runner, 5.0)  # R antes de revisar la incidencia: no cuenta
        world.script.append((6.0, lambda: world.bus.post_ack(world.t)))
        start_at(world, 7.0, "inicio-2")
        world.exit_at = 14.0
        runner.run()
        self.assertEqual(runner.rounds_started, 1)
        self.assertTrue(any("R ignorada" in m for m in runner.logs))
        self.assertTrue(any("START_REJECTED:inicio-2:ROUND_NOT_CONFIRMED" in m for m in runner.logs))

    def test_r_in_round_one_or_while_driving_has_no_effect(self):
        world = World()
        runner = build(world, drive_s=3.0, rounds=2)
        results = []
        world.script.append((0.1, lambda: results.append(runner.confirm_next_round())))
        start_at(world, 0.3, "inicio-1")
        world.script.append((1.0, lambda: results.append(runner.confirm_next_round())))
        start_at(world, 8.0, "inicio-2")  # las R de antes no valen para la ronda 2
        world.exit_at = 12.0
        runner.run()
        self.assertEqual(results, [False, False])
        self.assertEqual(runner.rounds_started, 1)

    def test_start_sent_during_inspection_is_not_accepted_in_round_two(self):
        world = World()
        runner = build(world, drive_s=1.5, rounds=2,
                       classify=lambda path: world.bus.submit_start("durante") or FakeResult("OK", 0.9, 1.0, "C"))
        start_at(world, 0.3, "inicio-1")
        confirm_at(world, runner, 5.0)
        world.exit_at = 9.0
        runner.run()
        self.assertEqual(runner.rounds_started, 1)
        self.assertFalse(any("START_ACCEPTED:durante" in m for m in runner.logs))

    def test_start_queued_before_ready_is_rejected_as_stale(self):
        world = World()
        runner = build(world, drive_s=1.5, rounds=2)
        start_at(world, 0.3, "inicio-1")
        original = runner._begin_round

        def begin_with_old_start(number):
            world.bus.submit_start("viejo")  # llega antes de quedar lista
            world.t = round(world.t + 1.0, 6)
            original(number)
            runner._set_awaiting_confirmation(False)  # aísla el motivo: solo falta la marca de tiempo
        runner._begin_round = begin_with_old_start
        world.exit_at = 9.0
        runner.run()
        self.assertTrue(any("START_REJECTED:viejo:STALE_START" in m for m in runner.logs))
        self.assertEqual(runner.rounds_started, 1)

    def test_intermediate_round_waits_for_api_report(self):
        world, printed, gate = World(), [], threading.Event()
        result = SimpleNamespace(state="AVAILABLE", reason="OK", latency_ms=5.0, report=SimpleNamespace(
            observacion="obs", riesgo="BAJO", recomendacion="rec"))

        def send(request):
            gate.wait(2.0)
            return result
        runner = build(world, drive_s=1.5, rounds=2,
                       on_round_end=lambda k, o, snap: printed.append(snap["api_state"]))
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=object(), reason=None)
        runner._hooks.send_report = send
        world.script.append((1.0, gate.set))
        start_at(world, 0.3)
        world.exit_at = 6.0
        runner.run()
        self.assertEqual(printed, ["AVAILABLE"])

    def test_intermediate_round_reports_pending_if_api_times_out(self):
        import robotica.mission_runner as module

        world, printed, gate = World(), [], threading.Event()
        runner = build(world, drive_s=1.5, rounds=2,
                       on_round_end=lambda k, o, snap: printed.append(snap["api_state"]))
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=object(), reason=None)
        runner._hooks.send_report = lambda request: gate.wait(5.0)
        runner._hooks.api_timeout_s = 0.0
        original = module.API_JOIN_MARGIN_S
        module.API_JOIN_MARGIN_S = 0.3
        try:
            start_at(world, 0.3)
            world.exit_at = 6.0
            runner.run()
        finally:
            module.API_JOIN_MARGIN_S = original
            gate.set()
        self.assertEqual(printed, ["PENDING"])

    def test_rest_stop_after_clean_round_changes_outcome(self):
        world = World()
        runner = build(world, drive_s=1.5)
        start_at(world, 0.3)
        world.script.append((5.0, lambda: world.bus.submit_stop("reposo")))
        world.exit_at = 8.0
        self.assertEqual(runner.run(), "STOPPED:PANEL")

    def test_signal_after_clean_round_keeps_route_completed(self):
        world = World()
        runner = build(world, drive_s=1.5)
        start_at(world, 0.3)
        world.script.append((5.0, lambda: world.arbiter.request(StopSource.OPERATOR_SIGNAL, "SIGINT")))
        world.exit_at = 8.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")


INCIDENT = lambda path: FakeResult("INCIDENCIA", 0.91, 30.0, "WASTE_DETECTED", "plastico")  # noqa: E731


def _events(snap):
    return [item["event"] for item in snap["events"]]


class LinkResumeTests(unittest.TestCase):
    """Se pierde el enlace (wifi/Internet del móvil): para; al volver, INICIO lo reanuda sin terminal."""

    def _drop_link(self, world, off_at, on_at):
        world.script.append((off_at, lambda: setattr(world, "heartbeat", False)))
        world.script.append((on_at, lambda: setattr(world, "heartbeat", True)))

    def test_new_leg_does_not_report_previous_stop_latency(self):
        runner = build(World(), drive_s=3.0, link_resume_max=3)
        runner._live.stop_applied_ms = 31.0
        runner._reset_after_link_resume()
        self.assertIsNone(runner._live.stop_applied_ms)

    def _external(self, runner):
        calls = []
        runner._hooks.request_external_stop = lambda reason, confirmada=False: calls.append(reason) or True
        return calls

    def test_link_loss_pauses_and_inicio_resumes_the_same_round(self):
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        external = self._external(runner)
        start_at(world, 0.2)
        self._drop_link(world, 1.0, 3.0)
        start_at(world, 5.0, "reanudar-1")
        world.exit_at = 12.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        events = _events(world.bus.latest())
        self.assertNotIn("STOP_REQUESTED_DURING_PAUSE", " ".join(events))
        self.assertIn("LINK_LOST_PAUSED", events)
        self.assertIn("LINK_RESUMED:reanudar-1", events)
        self.assertEqual(external, [])  # el supervisor no se enclava: no hace falta sudo para seguir
        self.assertEqual(world.armed_calls.count(True), 2)  # se vuelve a armar al reanudar
        self.assertEqual(world.bus.latest()["local_decision"], "OK")

    def test_robot_never_moves_while_paused(self):
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        start_at(world, 0.2)
        self._drop_link(world, 1.0, 3.0)
        marks = {}
        world.script.append((1.8, lambda: marks.setdefault("a", len(world.events))))
        world.script.append((4.9, lambda: marks.setdefault("b", len(world.events))))
        start_at(world, 5.0, "reanudar-1")
        world.exit_at = 12.0
        runner.run()
        between = world.events[marks["a"]:marks["b"]]
        self.assertFalse([e for e in between if e[0] == "forward"])

    def test_inicio_before_the_link_is_stable_waits_for_it_instead_of_failing(self):
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        start_at(world, 0.2)
        self._drop_link(world, 1.0, 3.0)
        start_at(world, 3.3, "reanudar-pronto")  # enlace vuelto hace 0,3 s: espera a que sea estable
        world.exit_at = 6.0
        runner.run()
        events = _events(world.bus.latest())
        self.assertIn("LINK_RESUMED:reanudar-pronto", events)
        self.assertFalse(any(e.startswith("START_REJECTED:reanudar-pronto") for e in events))

    def test_panel_stop_while_paused_ends_the_mission(self):
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        external = self._external(runner)
        start_at(world, 0.2)
        self._drop_link(world, 1.0, 3.0)
        world.script.append((4.0, lambda: world.bus.submit_stop("p1")))
        start_at(world, 5.0, "reanudar-1")
        world.exit_at = 7.0
        self.assertEqual(runner.run(), "STOPPED:PANEL")  # el motivo real, no LINK_LOST
        self.assertNotIn("LINK_RESUMED:reanudar-1", _events(world.bus.latest()))
        self.assertEqual(external, ["PANEL"])  # al rendirse, la parada pasa también al supervisor

    def test_without_resume_link_loss_ends_as_before(self):
        world = World()
        runner = build(world, drive_s=3.0)
        external = self._external(runner)
        start_at(world, 0.2)
        self._drop_link(world, 1.0, 3.0)
        start_at(world, 5.0, "reanudar-1")
        world.exit_at = 7.0
        self.assertEqual(runner.run(), "STOPPED:LINK_LOST")
        self.assertTrue(external)

    def test_resumes_are_bounded(self):
        world = World()
        runner = build(world, drive_s=10.0, link_resume_max=1)
        start_at(world, 0.2)
        self._drop_link(world, 1.0, 2.0)
        start_at(world, 3.5, "reanudar-r1")
        self._drop_link(world, 5.0, 6.0)
        start_at(world, 7.5, "reanudar-r2")
        world.exit_at = 10.0
        self.assertEqual(runner.run(), "STOPPED:LINK_LOST")
        events = _events(world.bus.latest())
        self.assertIn("LINK_RESUMED:reanudar-r1", events)
        self.assertNotIn("LINK_RESUMED:reanudar-r2", events)

    def test_other_stop_right_after_link_loss_forbids_the_pause(self):
        from robotica.stop_arbiter import StopSource
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        runner._link_seen = len(world.arbiter.history())
        world.arbiter.request(StopSource.LINK_LOST, "PANEL_HEARTBEAT_AGE:0.6")
        self.assertTrue(runner._link_pause_allowed(True))
        world.arbiter.request(StopSource.PANEL, "PANEL_STOP:p1")
        self.assertFalse(runner._link_pause_allowed(True))

    def test_unconfirmed_stop_never_pauses(self):
        from robotica.stop_arbiter import StopSource
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        runner._link_seen = len(world.arbiter.history())
        world.arbiter.request(StopSource.LINK_LOST, "PANEL_HEARTBEAT_AGE:0.6")
        self.assertFalse(runner._link_pause_allowed(False))  # sin parada confirmada: supervisor, como siempre

    def test_exit_during_pause_reports_operator_signal(self):
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        start_at(world, 0.2)
        world.script.append((1.0, lambda: setattr(world, "heartbeat", False)))
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "STOPPED:OPERATOR_SIGNAL")

    def test_leg_state_is_clean_after_resume(self):
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        start_at(world, 0.2)
        self._drop_link(world, 1.0, 3.0)
        start_at(world, 5.0, "reanudar-1")
        seen = {}
        world.script.append((6.0, lambda: seen.update(ended=runner._live.drive_ended,
                                                      phase=runner.snapshot().get("motion_state"))))
        world.exit_at = 12.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        self.assertIsNone(seen["ended"])  # tramo reanudado en marcha: no hereda el fin del anterior

    def test_plain_inicio_from_before_the_pause_does_not_resume(self):
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        start_at(world, 0.2)
        self._drop_link(world, 1.0, 3.0)
        start_at(world, 5.0, "inicio-viejo")  # sin el prefijo del botón REANUDAR
        world.exit_at = 7.0
        runner.run()
        self.assertTrue(any(e.startswith("START_REJECTED:inicio-viejo:NOT_A_RESUME")
                            for e in _events(world.bus.latest())))

    def test_panel_stop_racing_with_resume_wins(self):
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=3)
        start_at(world, 0.2)
        self._drop_link(world, 1.0, 3.0)
        # La PARADA y el REANUDAR llegan en el mismo tick.
        world.script.append((5.0, lambda: (world.bus.submit_start("reanudar-x"), world.bus.submit_stop("p"))))
        world.exit_at = 8.0
        self.assertEqual(runner.run(), "STOPPED:PANEL")
        self.assertNotIn("LINK_RESUMED:reanudar-x", _events(world.bus.latest()))

    def test_resume_max_validated(self):
        for bad in (-1, 11, 1.5, True):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    MissionConfig(drive_s=5.0, link_resume_max=bad)


class StallTests(unittest.TestCase):
    """Ruedas bloqueadas / robot levantado: se manda avanzar y la distancia no cambia."""

    def test_constant_distance_while_driving_stops_with_stall(self):
        world = World(lambda t: 80.0)
        runner = build(world, drive_s=10.0, stall_window_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 6.0
        self.assertEqual(runner.run(), "STOPPED:MISSION")
        self.assertIn("STALL_DETECTED", _events(world.bus.latest()))

    def test_approaching_wall_is_not_a_stall(self):
        world = World(lambda t: 140.0 - 10.0 * t)
        runner = build(world, drive_s=3.0, stall_window_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 6.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        self.assertNotIn("STALL_DETECTED", _events(world.bus.latest()))

    def test_stall_off_by_default(self):
        world = World(lambda t: 80.0)
        runner = build(world, drive_s=3.0)
        start_at(world, 0.2)
        world.exit_at = 6.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")

    def test_stall_window_validated(self):
        for bad in (-1.0, 31.0, float("nan")):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    MissionConfig(drive_s=5.0, stall_window_s=bad)


class FinalStateAndAckTests(unittest.TestCase):
    def test_ok_decision_gives_clean_bay_and_robot_stays_stopped(self):
        world = World()
        runner = build(world, drive_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 4.0
        runner.run()
        snap = world.bus.latest()
        self.assertEqual(snap["final_state"], "BAHIA_LIMPIA")
        self.assertEqual(snap["phase_label"], "BAHÍA LIMPIA")
        self.assertFalse(snap["waiting_incident_ack"])
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])
        events = _events(snap)
        for name in ("START_ACCEPTED:inicio-1", "STATION_REACHED", "INSPECTING", "LOCAL_DECISION:OK",
                     "FINAL_STATE:BAHIA_LIMPIA"):
            self.assertIn(name, events)

    def test_incident_decision_opens_incident_and_waits_for_ack(self):
        world = World()
        runner = build(world, drive_s=1.0, classify=INCIDENT)
        start_at(world, 0.2)
        world.exit_at = 4.0
        runner.run()
        snap = world.bus.latest()
        self.assertEqual((snap["final_state"], snap["phase_label"]), ("INCIDENCIA_ABIERTA", "INCIDENCIA ABIERTA"))
        self.assertTrue(snap["waiting_incident_ack"])
        self.assertIsNone(snap["incident_ack_at"])
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])

    def test_final_state_is_null_before_inspection(self):
        world = World()
        runner = build(world, drive_s=1.0)
        self.assertIsNone(runner.snapshot()["final_state"])
        self.assertEqual(runner.snapshot()["phase_label"], "ESPERA")

    def test_ack_marks_incident_reviewed(self):
        world = World()
        runner = build(world, drive_s=1.0, classify=INCIDENT)
        start_at(world, 0.2)
        world.script.append((3.0, lambda: world.replies.append(world.bus.post_ack(world.t))))
        world.replies = []
        world.exit_at = 5.0
        runner.run()
        self.assertEqual([(r.accepted, r.reason) for r in world.replies], [(True, "ACK_QUEUED")])
        snap = world.bus.latest()
        self.assertEqual((snap["final_state"], snap["phase_label"]), ("INCIDENCIA_REVISADA", "INCIDENCIA REVISADA"))
        self.assertFalse(snap["waiting_incident_ack"])
        self.assertIsNotNone(snap["incident_ack_at"])
        self.assertIn("INCIDENT_ACK", _events(snap))

    def test_nothing_to_ack_is_rejected(self):
        world = World()
        runner = build(world, drive_s=1.0)
        reply = world.bus.post_ack(0.0)
        self.assertEqual((reply.accepted, reply.reason), (False, "NOTHING_TO_ACK"))
        start_at(world, 0.2)
        world.script.append((3.0, lambda: world.replies.append(world.bus.post_ack(world.t))))
        world.replies = []
        world.exit_at = 5.0
        runner.run()
        self.assertEqual([(r.accepted, r.reason) for r in world.replies], [(False, "NOTHING_TO_ACK")])
        self.assertFalse(world.bus.take_ack())

    def test_second_ack_after_review_is_rejected(self):
        world = World()
        runner = build(world, drive_s=1.0, classify=INCIDENT)
        start_at(world, 0.2)
        world.replies = []
        for t in (3.0, 3.5):
            world.script.append((t, lambda: world.replies.append(world.bus.post_ack(world.t).reason)))
        world.exit_at = 5.0
        runner.run()
        self.assertEqual(world.replies, ["ACK_QUEUED", "NOTHING_TO_ACK"])

    def test_round_two_blocked_without_ack(self):
        world = World()
        runner = build(world, drive_s=1.0, rounds=2, classify=INCIDENT)
        start_at(world, 0.2, "inicio-1")
        start_at(world, 6.0, "inicio-2")
        world.exit_at = 12.0
        runner.run()
        self.assertEqual(runner.rounds_started, 1)
        self.assertEqual(world.armed_calls, [True, False])
        self.assertTrue(any("INCIDENT_NOT_ACKNOWLEDGED" in m for m in runner.logs))
        snap = world.bus.latest()
        self.assertTrue(snap["waiting_incident_ack"])
        self.assertEqual(snap["final_state"], "INCIDENCIA_ABIERTA")

    def test_round_two_allowed_after_ack(self):
        world = World()
        reports = []
        runner = build(world, drive_s=1.0, rounds=2, classify=INCIDENT,
                       on_round_end=lambda k, o, snap: reports.append(snap))
        start_at(world, 0.2, "inicio-1")
        world.script.append((4.0, lambda: world.bus.post_ack(world.t)))
        confirm_at(world, runner, 5.0)
        start_at(world, 6.0, "inicio-2")
        world.exit_at = 12.0
        runner.run()
        self.assertEqual(runner.rounds_started, 2)
        self.assertEqual(world.armed_calls, [True, False] * 2)
        self.assertEqual(reports[0]["final_state"], "INCIDENCIA_ABIERTA")

    def test_start_with_unreviewed_incident_is_rejected(self):
        world = World()
        runner = build(world, drive_s=1.0)
        runner._incident_unacked = True
        start_at(world, 0.2)
        world.exit_at = 1.0
        runner.run()
        self.assertEqual(world.armed_calls, [])
        self.assertIn("START_REJECTED:inicio-1:INCIDENT_NOT_ACKNOWLEDGED", runner.logs)


class StopTimingAndHistoryTests(unittest.TestCase):
    def test_panel_stop_reports_applied_time_and_latch_instant(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        world.script.append((1.0, lambda: world.bus.submit_stop("p1")))
        world.exit_at = 2.0
        runner.run()
        snap = world.bus.latest()
        self.assertIsInstance(snap["stop_applied_ms"], float)
        self.assertGreaterEqual(snap["stop_applied_ms"], 0.0)
        self.assertLess(snap["stop_applied_ms"], 2000.0)
        self.assertIsNotNone(snap["stop_requested_at"])
        self.assertIsNone(snap["link_lost_age_s"])
        self.assertIn("STOPPED:PANEL", _events(snap))

    def test_link_loss_reports_heartbeat_age_within_two_seconds(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        world.script.append((1.0, lambda: setattr(world, "heartbeat", False)))
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "STOPPED:LINK_LOST")
        snap = world.bus.latest()
        self.assertGreater(snap["link_lost_age_s"], 0.5)
        self.assertLessEqual(snap["link_lost_age_s"], 0.7)
        self.assertLessEqual(snap["stop_applied_ms"], 2000.0)

    def test_stop_fields_exist_without_stop(self):
        snap = build(World()).snapshot()
        for key in ("stop_requested_at", "stop_applied_ms", "link_lost_age_s"):
            self.assertIn(key, snap)
            self.assertIsNone(snap[key])

    def test_events_record_only_motion_changes_and_are_bounded(self):
        world = World(distances=lambda t: 15.0 if 1.0 <= t < 1.6 else 150.0)
        runner = build(world, drive_s=3.0)
        start_at(world, 0.2)
        world.exit_at = 5.0
        runner.run()
        events = _events(world.bus.latest())
        self.assertLessEqual(len(events), 12)
        self.assertEqual(events.count("OBSTACLE_HOLD"), 1)
        self.assertEqual(events.count("RESUMED"), 1)
        self.assertLess(events.index("OBSTACLE_HOLD"), events.index("RESUMED"))
        self.assertTrue(all({"t", "event"} == set(item) for item in world.bus.latest()["events"]))

    def test_phase_labels_follow_the_mission(self):
        world = World(distances=lambda t: 15.0 if 1.0 <= t < 1.6 else 150.0)
        runner = build(world, drive_s=3.0)
        seen = []
        original = world.bus.publish

        start_at(world, 0.2)
        world.exit_at = 5.0
        runner._bus.publish = lambda snap: (seen.append(snap["phase_label"]), original(snap))[1]
        runner.run()
        for label in ("ESPERA", "DESPLAZAMIENTO", "OBSTÁCULO", "INSPECCIÓN", "BAHÍA LIMPIA"):
            self.assertIn(label, seen)

    def test_stop_without_inspection_is_parada(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        world.script.append((1.0, lambda: world.bus.submit_stop("p1")))
        world.exit_at = 2.0
        runner.run()
        self.assertEqual(world.bus.latest()["phase_label"], "PARADA")


def _wait_until_true(cond, timeout=5.0):
    deadline = time.time() + timeout
    while time.time() < deadline and not cond():
        time.sleep(0.01)
    return cond()


class BatteryTests(unittest.TestCase):
    def _run(self, reader, **config):
        world = World()
        runner = build(world, drive_s=1.0, **config)
        runner._hooks.read_battery = reader
        world.exit_at = 0.5
        runner.run()
        return world.bus.latest()

    def test_battery_unavailable_is_none(self):
        snap = self._run(lambda: None)
        self.assertIsNone(snap["battery_v"])
        self.assertFalse(snap["battery_low"])

    def test_reader_exception_is_none_and_never_stops(self):
        def broken():
            raise OSError("i2c")

        snap = self._run(broken)
        self.assertIsNone(snap["battery_v"])

    def test_battery_value_rounded(self):
        snap = self._run(lambda: 7.8349)
        self.assertEqual((snap["battery_v"], snap["battery_low"]), (7.83, False))

    def test_low_battery_only_warns(self):
        world = World()
        runner = build(world, drive_s=1.0, battery_low_v=7.0)
        runner._hooks.read_battery = lambda: 6.6
        start_at(world, 0.2)
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        snap = world.bus.latest()
        self.assertEqual(snap["battery_v"], 6.6)
        self.assertIn(("forward", 0.30), world.events)
        for _ in range(3):
            runner._battery_at = None
            runner._sample_battery()
        snap = runner.snapshot()
        self.assertEqual((snap["battery_v"], snap["battery_low"]), (6.6, True))
        self.assertIn("BATTERY_LOW:6.6", _events(snap))

    def _confirmed_low(self, **config):
        world = World()
        runner = build(world, drive_s=1.0, battery_low_v=7.0, **config)
        runner._hooks.read_battery = lambda: 6.6
        for _ in range(3):
            runner._battery_at = None
            runner._sample_battery()
        self.assertTrue(runner.snapshot()["battery_low"])
        return world, runner

    def test_confirmed_low_battery_rejects_start(self):
        world, runner = self._confirmed_low()
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        self.assertNotIn(("forward", 0.30), world.events)
        self.assertTrue(any("START_REJECTED:inicio-1:BATTERY_LOW" in e for e in _events(world.bus.latest())))

    def test_low_battery_start_allowed_when_operator_overrides(self):
        world, runner = self._confirmed_low(reject_start_on_low_battery=False)
        start_at(world, 0.2)
        world.exit_at = 3.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        self.assertIn(("forward", 0.30), world.events)

    def _sampler(self, readings):
        runner = build(World(), drive_s=1.0, battery_low_v=7.0)
        it = iter(readings)
        runner._hooks.read_battery = lambda: next(it)
        def step():
            runner._battery_at = None
            runner._sample_battery()
            return runner.snapshot()["battery_low"]
        return runner, step

    def test_battery_low_needs_three_consecutive_readings(self):
        runner, step = self._sampler([6.8, 6.8, 7.4, 6.8, 6.8, 6.8])
        self.assertEqual([step() for _ in range(6)], [False] * 5 + [True])

    def test_battery_low_clears_after_three_good_readings(self):
        runner, step = self._sampler([6.5] * 3 + [7.5, 7.5, 6.5, 7.5, 7.5, 7.5])
        self.assertEqual([step() for _ in range(9)],
                         [False, False, True, True, True, True, True, True, False])

    def test_implausible_readings_are_discarded_without_warning(self):
        runner, step = self._sampler([0.0, 0.0, 0.0, 4.9, 9.1, float("nan")])
        self.assertEqual([step() for _ in range(6)], [False] * 6)
        snap = runner.snapshot()
        self.assertIsNone(snap["battery_v"])
        self.assertFalse(any("BATTERY_LOW" in e for e in _events(snap)))

    def test_sampling_is_at_most_every_two_seconds(self):
        world, calls = World(), []
        runner = build(world, drive_s=2.0)
        runner._hooks.read_battery = lambda: calls.append(world.t) or 7.5
        start_at(world, 0.2)
        world.exit_at = 5.0
        runner.run()
        self.assertTrue(all(b - a >= 2.0 - 1e-6 for a, b in zip(calls, calls[1:])))
        self.assertGreaterEqual(len(calls), 2)


class BatteryThreadingTests(unittest.TestCase):
    def test_battery_read_only_from_mission_thread_and_never_while_driving(self):
        world, reads = World(), []
        runner = build(world, drive_s=2.0)

        def reader():
            live = runner._live
            reads.append((threading.get_ident(), live.drive_started is not None and live.drive_ended is None))
            return 7.5

        runner._hooks.read_battery = reader
        start_at(world, 0.2)
        world.exit_at = 7.0
        publisher = threading.Thread(target=lambda: [runner._safe_publish() for _ in range(50)])
        publisher.start()
        publisher.join()
        runner.run()
        self.assertGreaterEqual(len(reads), 2)
        self.assertEqual({ident for ident, _ in reads}, {threading.get_ident()})
        self.assertFalse(any(driving for _, driving in reads))

    def test_api_thread_publish_does_not_touch_hardware(self):
        world, reads = World(), []
        runner = build(world, drive_s=1.0)
        runner._hooks.read_battery = lambda: reads.append(1) or 7.5
        worker = threading.Thread(target=runner._safe_publish)
        worker.start()
        worker.join()
        self.assertEqual(reads, [])

    def test_slow_battery_read_never_delays_the_stop_command(self):
        world, marks = World(), {}
        runner = build(world, drive_s=10.0)
        runner._hooks.read_battery = lambda: (time.sleep(0.3), 7.5)[1]
        original_stop = world.stop

        def timed_stop():
            marks.setdefault("stop", time.perf_counter())
            original_stop()

        world.stop = timed_stop
        runner._hooks.drive = world
        start_at(world, 0.2)

        def request_stop():
            marks["asked"] = time.perf_counter()
            world.bus.submit_stop("p1")

        world.script.append((1.0, request_stop))
        world.exit_at = 3.0
        runner.run()
        stops_after = marks["stop"] - marks["asked"]
        self.assertGreaterEqual(stops_after, -1.0)
        self.assertLess(marks["stop"] - marks["asked"], 0.25)


class ApiRetryTests(unittest.TestCase):
    @staticmethod
    def _timeout():
        return SimpleNamespace(state="UNAVAILABLE", reason="TIMEOUT", latency_ms=30000.0, report=None)

    @staticmethod
    def _ok():
        return SimpleNamespace(state="AVAILABLE", reason="OK", latency_ms=500.0, report=SimpleNamespace(
            observacion="obs", riesgo="BAJO", recomendacion="rec"))

    def _runner(self, world, send, log_api=None, slow=True, **config):
        config.setdefault("api_retry_s", 0.05)
        config.setdefault("api_retry_window_s", 5.0)
        runner = build(world, drive_s=1.0, **config)
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=object(), reason=None)
        runner._hooks.send_report = send
        runner._hooks.log_api = log_api
        start_at(world, 0.2)
        world.exit_at = 6.0 if slow else 2.0
        if slow:  # la misión sigue viva unos segundos reales: los reintentos dependen de ello
            original = runner._wait
            runner._wait = lambda seconds: (time.sleep(0.01), original(seconds))[1]
        return runner

    def test_timeout_retries_then_becomes_available_on_second_attempt(self):
        world, logged, requests = World(), [], []
        results = [self._timeout(), self._ok()]

        def send(request):
            requests.append(request)
            return results.pop(0)

        runner = self._runner(world, send, log_api=lambda req, res, **kw: logged.append(res.reason))
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "AVAILABLE")
        snap = runner.snapshot()
        self.assertEqual((snap["api_state"], snap["api_attempts"]), ("AVAILABLE", 2))
        self.assertIsNone(snap["api_next_retry_s"])
        self.assertIs(requests[0], requests[1])  # la MISMA petición
        self.assertEqual(logged, ["TIMEOUT", "OK"])
        self.assertEqual(snap["api_report"]["riesgo"], "BAJO")

    def test_http_429_retries_same_photo_and_distance_with_motors_stopped(self):
        world, requests, motion_at_send = World(), [], []
        photo = SimpleNamespace(photo_name="bahia.jpg", distance_cm=39.0)
        results = [
            SimpleNamespace(state="UNAVAILABLE", reason="HTTP_429", latency_ms=10.0, report=None),
            self._ok(),
        ]

        def send(request):
            requests.append(request)
            motion_at_send.append((tuple(world.events), tuple(world.armed_calls)))
            return results.pop(0)

        runner = self._runner(world, send)
        runner._hooks.prepare_report = lambda path, **kw: SimpleNamespace(ok=True, request=photo, reason=None)
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "AVAILABLE")
        self.assertEqual(len(requests), 2)
        self.assertTrue(all(request is photo for request in requests))
        self.assertEqual(motion_at_send[0], motion_at_send[1])
        motor_events, armed = motion_at_send[0]
        self.assertIn(("stop",), motor_events)
        self.assertEqual(armed, (True, False))
        self.assertEqual((photo.photo_name, photo.distance_cm), ("bahia.jpg", 39.0))
        self.assertEqual(runner.snapshot()["local_decision"], "OK")
        self.assertEqual(world.armed_calls, [True, False])

    def test_retrying_state_is_visible_while_waiting(self):
        world, states = World(), []
        runner = self._runner(world, lambda request: self._timeout(), api_retry_s=0.4, slow=False)
        original = world.bus.publish
        runner._bus.publish = lambda snap: (states.append((snap["api_state"], snap["api_attempts"],
                                                           snap["api_next_retry_s"])), original(snap))[1]
        original_wait = runner._wait

        def gated_wait(seconds):  # la misión no termina hasta que el hilo de la API publicó RETRYING
            if runner._api_thread is not None:
                _wait_until_true(lambda: any(s[0] == "RETRYING" for s in states))
            original_wait(seconds)

        runner._wait = gated_wait
        runner.run()
        retrying = [s for s in states if s[0] == "RETRYING"]
        self.assertTrue(retrying)
        self.assertEqual(retrying[0][1], 1)
        self.assertGreater(retrying[0][2], 0.0)
        self.assertIn("API:RETRYING:1", _events(runner.snapshot()))

    def test_http_4xx_are_not_retried(self):
        # INVALID_RESPONSE ya no está aquí: se reintenta hasta 2 veces más (tests/test_casos_mision.py).
        for reason in ("HTTP_401", "HTTP_403", "HTTP_404"):
            with self.subTest(reason=reason):
                world, calls = World(), []
                result = SimpleNamespace(state="UNAVAILABLE", reason=reason, latency_ms=10.0, report=None)
                runner = self._runner(world, lambda request: calls.append(1) or result)
                runner.run()
                MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "UNAVAILABLE")
                time.sleep(0.2)
                self.assertEqual(len(calls), 1)
                self.assertEqual(runner.snapshot()["api_report"]["reason"], reason)

    def test_http_5xx_and_network_error_are_retried(self):
        for reason in ("HTTP_503", "NETWORK_ERROR"):
            with self.subTest(reason=reason):
                world, calls = World(), []
                results = [SimpleNamespace(state="UNAVAILABLE", reason=reason, latency_ms=1.0, report=None),
                           self._ok()]
                runner = self._runner(world, lambda request: calls.append(1) or results.pop(0))
                runner.run()
                MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "AVAILABLE")
                self.assertEqual(len(calls), 2)

    def test_window_zero_disables_retries(self):
        world, calls = World(), []
        runner = self._runner(world, lambda request: calls.append(1) or self._timeout(), api_retry_window_s=0.0)
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "UNAVAILABLE")
        time.sleep(0.2)
        self.assertEqual(len(calls), 1)
        self.assertEqual(runner.snapshot()["api_report"]["reason"], "TIMEOUT")

    def test_persistent_http_429_ends_unavailable_keeping_local_decision(self):
        world, calls = World(), []
        rate_limited = SimpleNamespace(state="UNAVAILABLE", reason="HTTP_429", latency_ms=10.0, report=None)
        runner = self._runner(world, lambda request: calls.append(time.monotonic()) or rate_limited,
                              api_retry_s=0.05, api_retry_window_s=0.2)
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "UNAVAILABLE")
        snap = runner.snapshot()
        self.assertEqual((snap["api_state"], snap["local_decision"]), ("UNAVAILABLE", "OK"))
        self.assertEqual(snap["api_report"]["reason"], "HTTP_429")
        self.assertEqual(snap["api_attempts"], len(calls))
        self.assertLessEqual(len(calls), 5)
        self.assertGreaterEqual(len(calls), 2)
        self.assertTrue(all(b - a >= 0.045 for a, b in zip(calls, calls[1:])))

    def test_retries_cancelled_on_exit_and_never_touch_motors(self):
        world, calls = World(), []
        runner = self._runner(world, lambda request: calls.append(1) or self._timeout(),
                              api_retry_s=0.3, api_retry_window_s=60.0, slow=False)
        runner.run()  # sale con el reintento esperando
        thread = runner._api_thread
        self.assertFalse(thread.is_alive())
        count = len(calls)
        motors = list(world.events)
        time.sleep(0.5)
        self.assertEqual(len(calls), count)
        self.assertEqual(world.events, motors)
        self.assertEqual(world.armed_calls, [True, False])

    def test_retry_of_round_one_never_writes_into_round_two(self):
        world, calls = World(), []
        runner = self._runner(world, lambda request: calls.append(1) or self._timeout(),
                              api_retry_s=0.2, api_retry_window_s=60.0, rounds=2, slow=False)
        confirm_at(world, runner, 5.0)
        start_at(world, 6.0, "inicio-2")
        world.exit_at = 7.0
        runner.run()
        self.assertEqual(runner.rounds_started, 2)
        time.sleep(0.3)
        self.assertEqual(runner.snapshot()["ronda"], 2)
        self.assertNotEqual(runner._api_state.value, "AVAILABLE")


class ApiBetweenRoundsTests(unittest.TestCase):
    def test_round_one_retry_succeeds_during_round_two_without_touching_its_state(self):
        world, logged, seen, first = World(), [], {}, []
        release = threading.Event()
        ok = ApiRetryTests._ok()

        def send(request):
            if not first:
                first.append(request)
            if request is not first[0]:
                return ok  # ronda 2: informe inmediato
            seen["n"] = seen.get("n", 0) + 1
            if seen["n"] == 1:
                return ApiRetryTests._timeout()
            release.wait(5.0)
            return ok

        runner = build(world, drive_s=1.0, api_retry_s=0.05, api_retry_window_s=60.0, rounds=2)
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=object(), reason=None)
        runner._hooks.send_report = send
        runner._hooks.log_api = lambda request, result, **kw: logged.append((request, result.reason))
        confirm_at(world, runner, 5.0)
        start_at(world, 0.2)
        start_at(world, 6.0, "inicio-2")
        before = {}

        def release_round_one():
            _wait_until_true(lambda: runner.snapshot()["ronda"] == 2
                             and runner.snapshot()["api_state"] == "AVAILABLE")
            snap = runner.snapshot()
            before.update(state=snap["api_state"], attempts=snap["api_attempts"],
                          report=snap["api_report"], retry=snap["api_next_retry_s"])
            release.set()
            _wait_until_true(lambda: (first[0], "OK") in logged)

        world.script.append((8.0, release_round_one))
        world.exit_at = 9.0
        runner.run()
        self.assertIn((first[0], "TIMEOUT"), logged)
        self.assertIn((first[0], "OK"), logged)  # el éxito de la ronda 1 quedó registrado
        after = runner.snapshot()
        self.assertEqual((after["ronda"], after["api_state"], after["api_attempts"]),
                         (2, before["state"], before["attempts"]))
        self.assertEqual(after["api_report"], before["report"])
        self.assertIsNone(after["api_next_retry_s"])
        # El éxito tardío sí queda en el registro de la ronda 1 (para el informe final).
        by_round = runner.api_reports_by_round()
        self.assertEqual((by_round[1][0]["state"], by_round[1][0]["attempts"]), ("AVAILABLE", 2))
        self.assertEqual(by_round[2][0]["state"], "AVAILABLE")


class PerPhotoApiTests(unittest.TestCase):
    """Una llamada a la API por cada foto de la inspección, en serie, con su registro."""

    MISSION_ID = "20261201-201500"

    def _runner(self, world, send, logged, *, photos=3, slow=True, **config):
        config.setdefault("api_retry_s", 0.05)
        config.setdefault("api_retry_window_s", 5.0)
        counter = iter(range(100))
        runner = build(world, drive_s=1.0, capture=lambda: Path(f"/capturas/mision/f{next(counter)}.jpg"),
                       **config)
        runner._mission_id = self.MISSION_ID
        runner._hooks.station_photos = photos
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(
            ok=True, reason=None,
            request=SimpleNamespace(photo_index=kw.get("photo_index"), photo_name=Path(photo).name))
        runner._hooks.send_report = send
        runner._hooks.log_api = lambda request, result, **kw: logged.append(kw | {"reason": result.reason})
        start_at(world, 0.2)
        world.exit_at = 6.0 if slow else 3.0
        if slow:
            original = runner._wait
            runner._wait = lambda seconds: (time.sleep(0.01), original(seconds))[1]
        return runner

    @staticmethod
    def _fail(reason):
        return SimpleNamespace(state="UNAVAILABLE", reason=reason, latency_ms=5.0, report=None)

    def test_n_photos_give_n_calls_and_n_log_lines(self):
        world, logged, sent = World(), [], []
        runner = self._runner(world, lambda request: sent.append(request) or ApiRetryTests._ok(), logged)
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "AVAILABLE")
        snap = runner.snapshot()
        self.assertEqual([r.photo_index for r in sent], [0, 1, 2])
        self.assertEqual([(k["photo_index"], k["attempt"], k["round_number"], k["mission_id"]) for k in logged],
                         [(0, 1, 1, self.MISSION_ID), (1, 1, 1, self.MISSION_ID), (2, 1, 1, self.MISSION_ID)])
        self.assertEqual([k["photo_name"] for k in logged], ["f0.jpg", "f1.jpg", "f2.jpg"])
        self.assertTrue(all(isinstance(k["sent_at"], datetime) for k in logged))
        self.assertEqual((snap["api_state"], snap["api_attempts"], snap["mission_id"]),
                         ("AVAILABLE", 3, self.MISSION_ID))
        self.assertEqual([(r["photo_index"], r["photo_name"], r["state"], r["reason"], r["attempts"])
                          for r in snap["api_reports"]],
                         [(0, "f0.jpg", "AVAILABLE", "OK", 1), (1, "f1.jpg", "AVAILABLE", "OK", 1),
                          (2, "f2.jpg", "AVAILABLE", "OK", 1)])
        self.assertEqual(snap["api_reports"][0]["report"],
                         {"observacion": "obs", "riesgo": "BAJO", "recomendacion": "rec"})
        self.assertEqual(snap["api_reports"][0]["latency_ms"], 500.0)
        self.assertTrue(snap["api_reports"][0]["reported_at"])
        self.assertEqual(_sin_hora(snap["api_report"])["riesgo"], "BAJO")  # campo antiguo del panel
        self.assertEqual(snap["local_decision"], "OK")  # la API no cambia la decisión local

    def test_retries_are_per_photo_and_every_attempt_is_logged(self):
        world, logged = World(), []
        outcomes = {1: [self._fail("TIMEOUT"), ApiRetryTests._ok()]}

        def send(request):
            queue = outcomes.get(request.photo_index)
            return queue.pop(0) if queue else ApiRetryTests._ok()

        runner = self._runner(world, send, logged)
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "AVAILABLE")
        snap = runner.snapshot()
        self.assertEqual([(k["photo_index"], k["attempt"], k["reason"]) for k in logged],
                         [(0, 1, "OK"), (1, 1, "TIMEOUT"), (1, 2, "OK"), (2, 1, "OK")])
        self.assertEqual([r["attempts"] for r in snap["api_reports"]], [1, 2, 1])
        self.assertEqual(snap["api_attempts"], 4)

    def test_some_photos_failing_gives_partial(self):
        world, logged = World(), []
        runner = self._runner(world, lambda request: self._fail("HTTP_401") if request.photo_index == 1
                              else ApiRetryTests._ok(), logged)
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "PARTIAL")
        snap = runner.snapshot()
        self.assertEqual(snap["api_state"], "PARTIAL")
        self.assertEqual([(r["state"], r["reason"]) for r in snap["api_reports"]],
                         [("AVAILABLE", "OK"), ("UNAVAILABLE", "HTTP_401"), ("AVAILABLE", "OK")])
        self.assertIsNone(snap["api_reports"][1]["report"])
        self.assertEqual(snap["api_report"]["riesgo"], "BAJO")  # el de la primera foto disponible
        self.assertIn("API:PARTIAL", _events(snap))
        self.assertEqual(len(logged), 3)

    def test_all_photos_failing_is_unavailable_with_last_reason(self):
        world, logged = World(), []
        reasons = iter(["HTTP_400", "HTTP_401", "HTTP_404"])
        runner = self._runner(world, lambda request: self._fail(next(reasons)), logged)
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "UNAVAILABLE")
        snap = runner.snapshot()
        self.assertEqual(snap["api_report"]["reason"], "HTTP_404")
        self.assertEqual(len(logged), 3)

    def test_pending_until_the_last_photo_arrives(self):
        world, logged, gate = World(), [], threading.Event()

        def send(request):
            if request.photo_index == 2:
                gate.wait(5.0)
            return ApiRetryTests._ok()

        runner = self._runner(world, send, logged)
        seen = []

        def observe():
            _wait_until_true(lambda: any(r["photo_index"] == 1 and r["state"] == "AVAILABLE"
                                         for r in runner.snapshot()["api_reports"]))
            seen.append(runner.snapshot())

        world.script.append((5.0, observe))
        try:
            runner.run()
            snap = seen[0]
            self.assertEqual(snap["api_state"], "PENDING")
            self.assertEqual([r["state"] for r in snap["api_reports"]], ["AVAILABLE", "AVAILABLE", "PENDING"])
            self.assertEqual(snap["api_report"]["riesgo"], "BAJO")
        finally:
            gate.set()

    def test_exit_cancels_remaining_photos_without_sending_them(self):
        world, logged, sent = World(), [], []
        runner = self._runner(world, lambda request: sent.append(request.photo_index) or self._fail("TIMEOUT"),
                              logged, slow=False, api_retry_s=0.3, api_retry_window_s=60.0)
        runner.run()  # sale con la foto 0 esperando reintento
        self.assertFalse(runner._api_thread.is_alive())
        count = len(sent)
        time.sleep(0.4)
        self.assertEqual(len(sent), count)
        self.assertTrue(set(sent) <= {0})
        states = [(r["state"], r["reason"]) for r in runner.api_reports_by_round()[1]]
        self.assertEqual(states[1:], [("UNAVAILABLE", "CANCELLED")] * 2)
        self.assertEqual(world.armed_calls, [True, False])

    def test_round_record_is_a_copy(self):
        world, logged = World(), []
        runner = self._runner(world, lambda request: ApiRetryTests._ok(), logged)
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "AVAILABLE")
        record = runner.api_reports_by_round()
        record[1][0]["state"] = "X"
        record[1][0]["report"]["riesgo"] = "X"
        self.assertEqual(runner.api_reports_by_round()[1][0]["state"], "AVAILABLE")
        self.assertEqual(runner.api_reports_by_round()[1][0]["report"]["riesgo"], "BAJO")
        self.assertNotIn("_view", runner.snapshot()["api_reports"][0])

    def test_falls_back_to_representative_request_without_per_photo_requests(self):
        world, sent = World(), []
        runner = build(world, drive_s=1.0)
        result = SimpleNamespace(decision="OK", category="sin_residuo", confidence=0.9, latency_ms=1.0,
                                 reason="ALL_CLEAN", photo=None, votes=(), report_request="unica",
                                 report_requests=(), incident_logged=None, report_prepared=True)
        import robotica.station_inspection as station
        original = station.inspect_station
        station.inspect_station = lambda **kw: result
        try:
            runner._hooks.send_report = lambda request: sent.append(request) or ApiRetryTests._ok()
            start_at(world, 0.2)
            world.exit_at = 2.0
            world.script.append((1.9, lambda: _wait_until_true(lambda: sent)))
            runner.run()
        finally:
            station.inspect_station = original
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "AVAILABLE")
        self.assertEqual(sent, ["unica"])
        self.assertEqual(runner.snapshot()["api_reports"][0]["photo_index"], 0)


class TelemetryRecorderTests(unittest.TestCase):
    def test_runner_writes_samples_summary_and_no_secrets(self):
        import json
        import tempfile

        from robotica.telemetry import TelemetryRecorder

        token = "clave-de-prueba-suficientemente-larga"
        with tempfile.TemporaryDirectory() as tmp:
            world = World()
            recorder = TelemetryRecorder(tmp, lambda: dict(world.bus.latest(), api_token=token,
                                                           photo="C:\\fotos\\x.jpg", note=f"x {token}",
                                                           ruta="/home/pi/a.jpg"),
                                         interval_s=0.05, rest_s=0.1, secrets=[token])
            runner = build(world, drive_s=1.0)
            runner._recorder = recorder
            start_at(world, 0.2)
            world.exit_at = 3.0
            original_wait = world.wait

            def slow_wait(seconds):
                time.sleep(0.02)  # deja correr el hilo del registro en tiempo real
                original_wait(seconds)

            runner._wait = slow_wait
            runner.run()
            time.sleep(0.4)  # el reposo (0,1 s) vence y se cierra el archivo
            recorder.close()
            files = sorted(Path(tmp).glob("mision_*_r1.jsonl"))
            self.assertEqual(len(files), 1)
            text = files[0].read_text(encoding="utf-8")
            lines = [json.loads(line) for line in text.splitlines()]
        summary = lines[-1]["resumen"]
        samples = [line for line in lines if "resumen" not in line]
        self.assertEqual(summary["muestras"], len(samples))
        self.assertGreaterEqual(summary["muestras"], 5)
        self.assertLess(summary["intervalo_max_ms"], 2000.0)  # margen amplio: CI/Windows lentos
        self.assertGreaterEqual(summary["intervalo_max_ms"], summary["intervalo_medio_ms"])
        self.assertTrue(summary["fases"])
        self.assertTrue(all({"fase", "duracion_s"} == set(f) for f in summary["fases"]))
        self.assertNotIn(token, text)
        # "photo" ya no se oculta: exams[].photo lleva solo el NOMBRE del fichero (contrato H4+), nunca una ruta.
        for hidden in ('"api_token"', '"ruta"', '"note"', "x.jpg", "/home/pi"):
            self.assertNotIn(hidden, text)
        for sample in samples:
            for exam in sample.get("exams", ()):
                self.assertNotIn("/", exam.get("photo") or "")
        self.assertTrue(all("logged_at" in s and "recorded_at" in s for s in samples))

    def test_write_failure_is_logged_once_and_never_raises(self):
        import tempfile

        from robotica.telemetry import TelemetryRecorder

        with tempfile.TemporaryDirectory() as tmp:
            blocker = Path(tmp) / "archivo"
            blocker.write_text("x")
            messages = []
            recorder = TelemetryRecorder(blocker / "dentro", lambda: {"a": 1}, interval_s=0.02,
                                         log=messages.append)
            recorder.start_round(1)
            time.sleep(0.1)
            recorder.end_round()
            recorder.close()
        self.assertEqual(len(messages), 1)

    def test_file_size_is_bounded(self):
        import tempfile

        from robotica.telemetry import TelemetryRecorder

        with tempfile.TemporaryDirectory() as tmp:
            recorder = TelemetryRecorder(tmp, lambda: {"a": "x" * 50}, interval_s=0.02, max_bytes=300)
            recorder.start_round(1)
            time.sleep(0.2)
            recorder.end_round()
            recorder.close()
            lines = next(Path(tmp).glob("*.jsonl")).read_text(encoding="utf-8").splitlines(keepends=True)
        samples = sum(len(line.encode("utf-8")) for line in lines if '"resumen"' not in line)
        self.assertGreaterEqual(len(lines), 2)  # al menos una muestra y el resumen
        self.assertLessEqual(samples, 300)  # las muestras respetan max_bytes sea cual sea su tamaño


class SensorWarningTests(unittest.TestCase):
    def _run(self, distances, *, until=12.0):
        world = World(distances)
        runner = build(world, drive_s=30.0)
        start_at(world, 0.2)
        world.exit_at = until
        runner.run()
        return world, runner

    def test_missing_reading_warns_once_then_every_5_s_and_recovers(self):
        world, runner = self._run(lambda t: None if 1.0 <= t < 12.0 else 150.0, until=14.0)
        warnings = [line for line in runner.logs if line.startswith("ULTRASONIDO SIN LECTURA VÁLIDA")]
        self.assertIn("(calidad INVALID)", warnings[0])
        self.assertIn("¿cableado D2:D3? ¿nada delante a menos de 4 m? El robot espera parado", warnings[0])
        self.assertTrue(2 <= len(warnings) <= 3, warnings)  # ~11 s sin lectura: 1 + una cada 5 s
        self.assertEqual(runner.logs.count("ultrasonido OK"), 1)
        self.assertIsNone(world.bus.latest()["sensor_warning"])

    def test_snapshot_shows_sensor_warning_while_it_lasts(self):
        world, runner = self._run(lambda t: None if t >= 1.0 else 150.0, until=3.0)
        self.assertIn("ULTRASONIDO SIN LECTURA VÁLIDA", world.bus.latest()["sensor_warning"])

    def test_exception_does_not_flood_the_log(self):
        world = World()
        runner = build(world, drive_s=3.0)

        def boom():
            raise OSError("i2c caído")

        runner._hooks.read_distance = boom
        start_at(world, 0.2)
        world.exit_at = 4.0
        runner.run()
        warnings = [line for line in runner.logs if "ULTRASONIDO SIN LECTURA" in line]
        self.assertIn("OSError: i2c caído", warnings[0])
        self.assertLessEqual(len(warnings), 2)
        self.assertEqual(world.bus.latest()["telemetry_ok"], True)

    def test_telemetry_ok_false_when_recorder_failed(self):
        world = World()
        runner = build(world)
        runner._recorder = SimpleNamespace(ok=False, start_round=lambda n: None, end_round=lambda: None)
        runner._publish()
        self.assertFalse(world.bus.latest()["telemetry_ok"])



class LightWarningTests(unittest.TestCase):
    """Aviso de poca luz antes de la inspección: foto de prueba solo esperando INICIO."""

    def _run(self, check, *, start=0.2, until=6.0):
        world = World()
        runner = build(world, drive_s=2.0)
        calls = []

        def check_light():
            calls.append((world.t, len([e for e in world.events if e[0] == "forward"])))
            return check()

        runner._hooks.check_light = check_light
        start_at(world, start)
        world.exit_at = until
        runner.run()
        if runner._light_thread is not None:
            runner._light_thread.join(timeout=2)
        return world, runner, calls

    def test_dark_room_shows_warning_in_panel_and_log(self):
        warning = "POCA LUZ: prueba"
        world, runner, calls = self._run(lambda: warning)
        self.assertTrue(calls)
        self.assertEqual(world.bus.latest()["light_warning"], warning)
        self.assertIn(warning, runner.logs)
        self.assertIn("LIGHT_LOW", [e["event"] for e in world.bus.latest()["events"]])

    def test_enough_light_no_warning(self):
        world, runner, calls = self._run(lambda: None)
        self.assertTrue(calls)
        self.assertIsNone(world.bus.latest()["light_warning"])
        self.assertNotIn("LIGHT_LOW", [e["event"] for e in world.bus.latest()["events"]])

    def test_check_failure_only_logs_and_mission_goes_on(self):
        def boom():
            raise OSError("cámara ocupada")

        world, runner, _ = self._run(boom)
        self.assertIn("comprobación de luz fallida: OSError", runner.logs)
        self.assertIsNone(world.bus.latest()["light_warning"])
        self.assertTrue(any(e[0] == "forward" for e in world.events))

    def test_rechecked_while_waiting_and_never_while_driving(self):
        world, runner, calls = self._run(lambda: None, start=45.0, until=50.0)
        self.assertGreaterEqual(len(calls), 3)  # t=0, 20, 40 esperando INICIO
        self.assertTrue(all(moves == 0 for _, moves in calls), calls)
        self.assertTrue(any(e[0] == "forward" for e in world.events))

    def test_without_hook_there_is_no_check(self):
        world = World()
        runner = build(world)
        start_at(world, 0.2)
        world.exit_at = 3.0
        runner.run()
        self.assertIsNone(runner._light_thread)
        self.assertIsNone(world.bus.latest()["light_warning"])



class RampModeTests(unittest.TestCase):
    """Modo rampa en la misión: oferta en el panel, confirmación y potencia acotada."""

    def _runner(self, distances, **config):
        from robotica.ramp import RampConfig

        world = World(distances)
        runner = build(world, drive_s=8.0, ramp=RampConfig(speed=0.45, max_s=1.0), **config)
        return world, runner

    def test_offer_confirm_climb_then_normal_power(self):
        # Libre, «algo» a 20 cm desde t=1 s; tras confirmar (t=2 s) la rampa deja de verse.
        state = {"climbed": False}
        world, runner = self._runner(lambda t: 150.0 if t < 1.0 or state["climbed"] else 20.0)
        start_at(world, 0.1)
        offered = []

        def confirm():
            offered.append(world.bus.latest()["ramp_offered"])
            self.assertTrue(world.bus.post_ramp().accepted)
            state["climbed"] = True

        world.script.append((2.0, confirm))
        world.exit_at = 6.0
        runner.run()
        self.assertEqual(offered, [True])
        events = [e["event"] for e in world.bus.latest()["events"]]
        self.assertIn("RAMP_ACCEPTED", events)
        self.assertIn("RAMP", events)
        speeds = [e[1] for e in world.events if e[0] == "forward"]
        self.assertIn(0.45, speeds)
        self.assertEqual(speeds[-1], 0.30)
        self.assertLessEqual(speeds.count(0.45), 12)  # ~1 s a 0,05 s por ciclo
        snap = world.bus.latest()
        self.assertEqual((snap["ramp_enabled"], snap["ramp_speed"], snap["ramp_max_s"]), (True, 0.45, 1.0))
        self.assertFalse(snap["ramp_offered"])

    def test_without_confirmation_it_stays_stopped(self):
        world, runner = self._runner(lambda t: 150.0 if t < 1.0 else 20.0)
        start_at(world, 0.1)
        world.exit_at = 4.0
        runner.run()
        speeds = [e[1] for e in world.events if e[0] == "forward"]
        self.assertNotIn(0.45, speeds)
        self.assertNotIn("RAMP_ACCEPTED", [e["event"] for e in world.bus.latest()["events"]])

    def test_panel_request_when_not_offered_is_refused(self):
        world, runner = self._runner(lambda t: 150.0)
        start_at(world, 0.1)
        refused = []
        world.script.append((2.0, lambda: refused.append(world.bus.post_ramp())))
        world.exit_at = 3.0
        runner.run()
        self.assertEqual(refused[0].reason, "RAMP_NOT_AVAILABLE")

    def test_stop_during_climb_wins(self):
        world, runner = self._runner(lambda t: 150.0 if t < 1.0 else 18.0)
        start_at(world, 0.1)
        world.script.append((2.0, lambda: world.bus.post_ramp()))
        world.script.append((2.3, lambda: world.bus.submit_stop("parada-1")))
        world.exit_at = 4.0
        runner.run()
        after = [e for e in world.events if e[0] == "forward" and e[1] == 0.45]
        self.assertTrue(after)
        self.assertEqual(world.events[-1][0] in ("stop", "center"), True)
        self.assertTrue(str(world.bus.latest()["stop_source"]).startswith("PANEL"))

    def test_without_ramp_mode_nothing_is_offered(self):
        world = World(lambda t: 150.0 if t < 1.0 else 20.0)
        runner = build(world, drive_s=3.0)
        start_at(world, 0.1)
        world.exit_at = 3.0
        runner.run()
        snap = world.bus.latest()
        self.assertFalse(snap["ramp_offered"])
        self.assertFalse(snap["ramp_enabled"])

    def test_station_by_obstacle_needs_time_to_confirm(self):
        from robotica.ramp import RampConfig

        with self.assertRaises(ValueError):
            MissionConfig(drive_s=5, station_by_obstacle_s=3, ramp=RampConfig())
        MissionConfig(drive_s=5, station_by_obstacle_s=10, ramp=RampConfig())
        with self.assertRaises(ValueError):
            MissionConfig(drive_s=5, ramp={"speed": 0.4})



class PoseTests(unittest.TestCase):
    """Posición para el mapa: solo se muestra; un fallo nunca afecta a la misión."""

    def _run(self, read_pose):
        world = World()
        runner = build(world, drive_s=1.0)
        runner._hooks.read_pose = read_pose
        start_at(world, 0.1)
        world.exit_at = 2.0
        runner.run()
        return world

    def test_pose_is_published(self):
        world = self._run(lambda: {"x_cm": 12.0, "y_cm": 3.0, "heading_deg": 5.0, "source": "simulacion"})
        self.assertEqual(world.bus.latest()["pose"]["x_cm"], 12.0)

    def test_failing_or_bad_pose_is_none_and_mission_goes_on(self):
        def boom():
            raise RuntimeError("odometría rota")

        for reader in (boom, lambda: "no es un dict"):
            world = self._run(reader)
            self.assertIsNone(world.bus.latest()["pose"])
            self.assertTrue(any(e[0] == "forward" for e in world.events))

    def test_without_hook_pose_is_none(self):
        world = World()
        runner = build(world, drive_s=1.0)
        start_at(world, 0.1)
        world.exit_at = 2.0
        runner.run()
        self.assertIsNone(world.bus.latest()["pose"])


class ApiErrorPublishedToPanelTests(unittest.TestCase):
    """H3-04: con la API caída, lo publicado al panel lleva el error y la decisión local intacta."""

    def _run(self, result, **config):
        world = World()
        config.setdefault("api_retry_window_s", 0.0)
        runner = build(world, drive_s=1.0, **config)
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=object(), reason=None)
        runner._hooks.send_report = lambda request: result
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        want = "AVAILABLE" if result.state == "AVAILABLE" else "UNAVAILABLE"
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == want)
        runner._publish()
        return runner, world.bus.latest()

    def test_timeout_publishes_error_line_and_keeps_local_decision(self):
        result = SimpleNamespace(state="UNAVAILABLE", reason="TIMEOUT", latency_ms=10000.0, report=None)
        runner, published = self._run(result)
        self.assertEqual(published["api_state"], "UNAVAILABLE")
        self.assertEqual(published["api_error"]["tipo"], "timeout")
        self.assertEqual(published["api_error"]["linea"],
                         "API: ERROR (timeout) — decisión local conservada: OK, clase sin_residuo, confianza 0.93")
        self.assertEqual((published["local_decision"], published["local_confidence"]), ("OK", 0.93))
        self.assertEqual(runner.round_records()[0]["local_decision"], "OK")

    def test_http_error_names_the_code(self):
        result = SimpleNamespace(state="UNAVAILABLE", reason="HTTP_500", latency_ms=20.0, report=None)
        _, published = self._run(result)
        self.assertEqual(published["api_error"]["tipo"], "HTTP 500")
        self.assertIn("API: ERROR (HTTP 500)", published["api_error"]["linea"])

    def test_local_incident_stays_incident_when_api_fails(self):
        result = SimpleNamespace(state="UNAVAILABLE", reason="NETWORK_ERROR", latency_ms=None, report=None)
        world = World()
        runner = build(world, drive_s=1.0, api_retry_window_s=0.0,
                       classify=lambda path: FakeResult("INCIDENCIA", 0.88, 40.0, "WASTE", category="plastico"))
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=object(), reason=None)
        runner._hooks.send_report = lambda request: result
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        MissionRunnerTests._wait_until(lambda: runner.snapshot()["api_state"] == "UNAVAILABLE")
        snap = runner.snapshot()
        self.assertEqual(snap["local_decision"], "INCIDENCIA")
        self.assertIn("(red) — decisión local conservada: INCIDENCIA, clase plastico, confianza 0.88",
                      snap["api_error"]["linea"])

    def test_no_error_when_api_answers(self):
        result = ApiRetryTests._ok()
        _, published = self._run(result)
        self.assertIsNone(published["api_error"])

    def test_no_error_before_any_request(self):
        world = World()
        runner = build(world, drive_s=1.0)
        self.assertIsNone(runner.snapshot()["api_error"])


class RunStampPublishedTests(unittest.TestCase):
    def test_stamp_is_in_the_snapshot_only_when_set(self):
        runner = build(World(), drive_s=1.0)
        self.assertNotIn("sello", runner.snapshot())
        stamp = {"sha": "a" * 40, "arbol": "MODIFICADO", "archivos_modificados": ["x.py"],
                 "archivos_total": 1, "config_sha256": "b" * 64, "velocidad": 0.6, "api_fallo_forzado": None}
        runner.set_run_stamp(stamp)
        snap = runner.snapshot()
        self.assertEqual(snap["sello"], stamp)
        stamp["arbol"] = "LIMPIO"  # el runner guarda una copia
        self.assertEqual(runner.snapshot()["sello"]["arbol"], "MODIFICADO")


if __name__ == "__main__":
    unittest.main()
