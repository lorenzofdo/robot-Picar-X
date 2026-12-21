"""Vigilancia del suelo en MissionRunner: precipicio, residuo en ruta, salud de la cámara; sin hardware."""

from __future__ import annotations

import unittest

from robotica.autonomy import DriveCommand, MotionState
from robotica.floor_hazard import CliffDetector, HazardLevel
from robotica.floor_watch import FloorObservation, WatchHealth
from robotica.mission_floor import FloorConfig, SLOW_FACTOR
from robotica.mission_runner import MissionConfig
from robotica.stop_arbiter import StopSource

from test_mission_runner import World, build, start_at
from test_mission_patrol import Rig

CRUISE = DriveCommand(0.3, 0.0, MotionState.CRUISE, "FOLLOWING")
FLOOR = (1200.0, 1300.0, 400.0)
HOLE = (30.0, 30.0, 30.0)
THRESHOLDS = (568.0, 618.0, 168.0)


class CruisePolicy:
    def step(self, distance, elapsed, gray=None) -> DriveCommand:
        return CRUISE


class FakeWatch:
    """Vigilancia de pruebas: sana por defecto; ``obs`` devuelve la observación en el instante actual."""

    def __init__(self, world: World, *, health=WatchHealth.OK, residue=None, hazard=HazardLevel.NONE,
                 calls=None, ready_at=0.0, obs_age=0.0) -> None:
        self.world, self.health_value = world, health
        self.residue, self.hazard = residue, hazard
        self.ready_at, self.obs_age = ready_at, obs_age  # primera observación a ready_at; edad del dato
        self.gate, self.gate_seen = None, []
        self.calls: list[str] = calls if calls is not None else []

    def latest(self):
        now = self.world.t
        if self.gate is not None:
            self.gate_seen.append(self.gate())
        if now < self.ready_at:
            return None
        category, conf = self.residue if self.residue else ("sin_residuo", 0.0)
        return FloorObservation(now - self.obs_age, 0.0, -30.0, conf, category, 0.1, 180.0,
                                visual_hazard=self.hazard)

    def health(self):
        return self.health_value

    def status(self):
        latest = FloorObservation(self.world.t, 0.0, -30.0, *(
            (self.residue[1], self.residue[0]) if self.residue else (0.0, "sin_residuo")),
            0.1, 180.0, visual_hazard=self.hazard).to_dict()
        return {"health": self.health_value.value, "age_s": 0.1, "latest": latest}

    def start(self):
        self.calls.append("start")

    def stop(self):
        self.calls.append("stop")

    def pause(self):
        self.calls.append("pause")

    def resume(self):
        self.calls.append("resume")


def make_runner(*, floor=None, watch_kw=None, cliff=None, gray=None, drive_s=4.0, world=None, calls=None):
    world = world or World()
    runner = build(world, drive_s=drive_s, floor=floor)
    runner._policy_factory = CruisePolicy
    watch = FakeWatch(world, calls=calls, **(watch_kw or {})) if floor is not None and floor.mode != "off" else None
    runner._hooks.floor_watch = watch
    runner._hooks.cliff = cliff
    if gray is not None:
        runner._hooks.read_grayscale = lambda: gray(world.t)
    runner.world, runner.watch = world, watch
    return runner


def run(runner) -> str:
    start_at(runner.world, 0.2)
    runner.world.exit_at = 30.0
    return runner.run()


def speeds(runner) -> list[float]:
    return [e[1] for e in runner.world.events if e[0] == "forward"]


def track_stop(runner) -> list[float]:
    """Instantes (reloj simulado) de cada petición de parada al árbitro."""
    times: list[float] = []
    original = runner._arbiter.request

    def request(source, reason):
        times.append(runner.world.t)
        return original(source, reason)
    runner._arbiter.request = request
    return times


def count(runner, prefix: str) -> int:
    return sum(1 for line in runner.logs if line.startswith(prefix))


class CliffTests(unittest.TestCase):
    def hole_at(self, start: float):
        return lambda t: HOLE if t >= start else FLOOR

    def test_cliff_stop_latches_mission_and_no_forward_follows(self):
        forwards_at_hole: list[int] = []

        def gray(t):
            if t >= 1.0 and not forwards_at_hole:
                forwards_at_hole.append(len(speeds(runner)))
            return HOLE if t >= 1.0 else FLOOR
        runner = make_runner(floor=FloorConfig(cliff_mode="parar"), cliff=CliffDetector(THRESHOLDS), gray=gray)
        outcome = run(runner)
        snap = runner.snapshot()
        self.assertEqual(outcome, "STOPPED:MISSION")
        self.assertEqual((snap["stop_source"], snap["stop_reason"]), ("MISSION", "CLIFF_DETECTED"))
        self.assertLessEqual(len(speeds(runner)), forwards_at_hole[0] + 1)  # solo el ciclo previo a confirmar
        last_forward = max(i for i, e in enumerate(runner.world.events) if e[0] == "forward")
        self.assertTrue(all(e[0] in ("stop", "center") for e in runner.world.events[last_forward + 1:]))
        self.assertEqual(snap["vigilancia"]["precipicio"], "STOP")

    def test_single_low_reading_is_not_a_stop(self):
        runner = make_runner(floor=FloorConfig(cliff_mode="parar"), cliff=CliffDetector(THRESHOLDS),
                             gray=lambda t: HOLE if 1.0 <= t < 1.05 else FLOOR)
        self.assertEqual(run(runner), "ROUTE_COMPLETED")

    def test_avisar_slows_down_but_does_not_stop(self):
        runner = make_runner(floor=FloorConfig(cliff_mode="avisar"), cliff=CliffDetector(THRESHOLDS),
                             gray=self.hole_at(1.0))
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertEqual(count(runner, "CLIFF_WARNING"), 1)
        self.assertEqual(min(speeds(runner)), 0.2)  # 0,3 x 0,6 = 0,18 -> MIN_SPEED
        self.assertEqual(speeds(runner)[0], 0.3)

    def test_cliff_off_ignores_the_hole(self):
        runner = make_runner(floor=None, cliff=CliffDetector(THRESHOLDS), gray=self.hole_at(1.0))
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertNotIn("vigilancia", runner.snapshot())


class ResidueTests(unittest.TestCase):
    def test_residue_is_recorded_once_and_mission_continues(self):
        incidents: list[dict] = []
        floor = FloorConfig(mode="observar")
        runner = make_runner(floor=floor, watch_kw={"residue": ("plastico", 0.9)})
        runner._hooks.log_incident = lambda **kw: incidents.append(kw)
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertEqual(count(runner, "RESIDUE_EN_RUTA"), 1)
        self.assertEqual(len(incidents), 1)
        self.assertTrue(incidents[0]["station_id"].startswith("EN_RUTA:"))
        self.assertEqual((incidents[0]["reason"], incidents[0]["category"]), ("RESIDUE_EN_RUTA", "plastico"))
        entries = runner.snapshot()["vigilancia"]["residuos_en_ruta"]
        self.assertEqual([(e["categoria"], e["en_ruta"]) for e in entries], [("plastico", True)])
        self.assertGreater(entries[0]["t_s"], 0)

    def test_residue_is_counted_again_only_after_the_cooldown(self):
        runner = make_runner(floor=FloorConfig(mode="observar", cooldown_s=1.0),
                             watch_kw={"residue": ("plastico", 0.9)}, drive_s=4.0)
        run(runner)
        self.assertGreaterEqual(count(runner, "RESIDUE_EN_RUTA"), 2)
        self.assertLessEqual(count(runner, "RESIDUE_EN_RUTA"), 4)

    def test_low_confidence_is_not_a_residue(self):
        runner = make_runner(floor=FloorConfig(mode="observar"), watch_kw={"residue": ("plastico", 0.5)})
        run(runner)
        self.assertEqual(count(runner, "RESIDUE_EN_RUTA"), 0)

    def test_failing_incident_log_does_not_stop_the_mission(self):
        runner = make_runner(floor=FloorConfig(mode="observar"), watch_kw={"residue": ("plastico", 0.9)})

        def broken(**kw):
            raise OSError("disco")
        runner._hooks.log_incident = broken
        self.assertEqual(run(runner), "ROUTE_COMPLETED")

    def test_patrol_goes_on_and_residue_carries_the_bay(self):
        world = World()
        rig = Rig(bays=2, world=world)
        rig.runner._config = _with_floor(rig.runner._config, FloorConfig(mode="observar"))
        rig.runner._hooks.floor_watch = FakeWatch(world, residue=("metal", 0.95))
        outcome = rig.run()
        self.assertEqual(outcome, "ROUTE_COMPLETED")
        snap = rig.runner.snapshot()
        self.assertEqual(snap["patrulla"]["estado"], "COMPLETA")
        legs = [e["tramo"] for e in snap["vigilancia"]["residuos_en_ruta"]]
        self.assertTrue(legs and set(legs) <= {"BAHIA-1", "BAHIA-2"}, legs)


def _with_floor(config: MissionConfig, floor: FloorConfig) -> MissionConfig:
    from dataclasses import replace
    return replace(config, floor=floor)


class WatchHealthTests(unittest.TestCase):
    def test_exigir_with_stale_watch_stops_with_floor_watch_lost(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", grace_s=1.0), watch_kw={"health": WatchHealth.STALE},
                             drive_s=20.0)
        stops = track_stop(runner)
        outcome = run(runner)
        snap = runner.snapshot()
        self.assertEqual(outcome, "STOPPED:MISSION")
        self.assertEqual(snap["stop_reason"], "FLOOR_WATCH_LOST")
        self.assertGreaterEqual(stops[0], 1.0)  # la tolerancia (grace_s) se cumple una sola vez

    def test_exigir_with_healthy_watch_completes(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", grace_s=1.0))
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertEqual(count(runner, "FLOOR_WATCH_LOST"), 0)

    def test_exigir_tolerates_a_short_dropout(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", grace_s=1.5), drive_s=6.0)
        runner.world.script.append((2.0, lambda: setattr(runner.watch, "health_value", WatchHealth.STALE)))
        runner.world.script.append((2.8, lambda: setattr(runner.watch, "health_value", WatchHealth.OK)))
        self.assertEqual(run(runner), "ROUTE_COMPLETED")

    def test_avisar_degraded_slows_down_and_reports(self):
        runner = make_runner(floor=FloorConfig(mode="avisar", grace_s=1.0),
                             watch_kw={"health": WatchHealth.NO_FRAMES}, drive_s=6.0)
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertEqual(count(runner, "FLOOR_WATCH_DEGRADED"), 1)
        self.assertIn(0.2, speeds(runner))

    def test_observar_degraded_only_records(self):
        runner = make_runner(floor=FloorConfig(mode="observar", grace_s=1.0),
                             watch_kw={"health": WatchHealth.NO_FRAMES}, drive_s=6.0)
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertEqual(count(runner, "FLOOR_WATCH_DEGRADED"), 1)
        self.assertEqual(set(speeds(runner)), {0.3})

    def test_visual_warn_slows_down_in_avisar_and_exigir_never_stops(self):
        for mode in ("avisar", "exigir"):
            with self.subTest(mode=mode):
                runner = make_runner(floor=FloorConfig(mode=mode), watch_kw={"hazard": HazardLevel.WARN})
                self.assertEqual(run(runner), "ROUTE_COMPLETED")
                self.assertEqual(set(speeds(runner)), {0.2})
                self.assertEqual(SLOW_FACTOR, 0.6)

    def test_visual_warn_in_observar_keeps_speed(self):
        runner = make_runner(floor=FloorConfig(mode="observar"), watch_kw={"hazard": HazardLevel.WARN})
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertEqual(set(speeds(runner)), {0.3})

    def test_slow_speed_goes_through_the_same_drive_path(self):
        runner = make_runner(floor=FloorConfig(mode="avisar"), watch_kw={"hazard": HazardLevel.WARN})
        run(runner)
        self.assertTrue(runner.world.events and all(e[0] in ("forward", "steer", "stop", "center")
                                                    for e in runner.world.events))


class LifecycleTests(unittest.TestCase):
    def test_watch_is_paused_for_the_photos_and_not_resumed_after(self):
        calls: list[str] = []
        runner = make_runner(floor=FloorConfig(mode="observar"), calls=calls, drive_s=2.0)
        runner._hooks.capture_photo = lambda: calls.append("capture") or "foto.jpg"
        runner._hooks.station_photos = 2
        runner._hooks.station_id = "BAHIA-1"
        runner._config = _with_floor(runner._config, FloorConfig(mode="observar"))
        runner._hooks.classify = lambda path: type("R", (), {
            "decision": "OK", "confidence": 0.9, "latency_ms": 1.0, "reason": "OK", "category": None})()
        start_at(runner.world, 0.2)
        runner.world.exit_at = 10.0
        runner.runner_run = runner.run()
        first, last = calls.index("capture"), len(calls) - 1 - calls[::-1].index("capture")
        self.assertEqual(calls[first - 1], "pause")
        self.assertNotIn("resume", calls[last + 1:])  # solo se reanuda al empezar el tramo (MEDIO-10)

    def test_watch_is_stopped_in_finally_even_when_the_mission_is_stopped(self):
        calls: list[str] = []
        runner = make_runner(floor=FloorConfig(mode="exigir", grace_s=1.0), calls=calls,
                             watch_kw={"health": WatchHealth.STALE}, drive_s=20.0)
        run(runner)
        self.assertEqual(calls[-1], "stop")
        self.assertIn("start", calls)

    def test_watch_is_stopped_when_run_raises(self):
        calls: list[str] = []
        runner = make_runner(floor=FloorConfig(mode="observar"), calls=calls)

        def boom():
            raise RuntimeError("fallo")
        runner._run_rounds = boom
        with self.assertRaises(RuntimeError):
            runner.run()
        self.assertEqual(calls, ["stop"])

    def test_a_failing_watch_never_breaks_the_mission(self):
        runner = make_runner(floor=FloorConfig(mode="observar"))

        def broken():
            raise OSError("camara")
        for name in ("start", "stop", "pause", "resume"):
            setattr(runner.watch, name, broken)
        self.assertEqual(run(runner), "ROUTE_COMPLETED")


class OffTests(unittest.TestCase):
    def test_without_floor_config_nothing_is_touched(self):
        world = World()
        runner = make_runner(floor=None, world=world)
        watch = FakeWatch(world)
        runner._hooks.floor_watch = watch
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertEqual(watch.calls, [])
        self.assertNotIn("vigilancia", runner.snapshot())
        self.assertEqual(set(speeds(runner)) - {0.3}, set())

    def test_config_validation(self):
        for bad in ({"mode": "x"}, {"cliff_mode": "x"}, {"grace_s": -1}, {"min_conf": 0}, {"confirmations": 0}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                FloorConfig(**bad)
        with self.assertRaises(ValueError):
            MissionConfig(drive_s=2.0, floor="si")

    def test_snapshot_block_has_the_documented_keys(self):
        runner = make_runner(floor=FloorConfig(mode="avisar"), watch_kw={"residue": ("vidrio", 0.8)})
        block = runner.snapshot()["vigilancia"]
        self.assertEqual(set(block), {"modo", "salud", "edad_s", "pan", "tilt", "ultima_deteccion", "peligro",
                                      "precipicio", "residuos_en_ruta", "espera_arranque", "en_marcha"})
        self.assertEqual((block["modo"], block["salud"], block["ultima_deteccion"]["categoria"]),
                         ("avisar", "OK", "vidrio"))


class TelemetryAndPanelTests(unittest.TestCase):
    def test_recorder_summary_keeps_the_last_vigilancia_block(self):
        import json
        import tempfile
        import time
        from pathlib import Path

        from robotica.telemetry import TelemetryRecorder

        world = World()
        runner = make_runner(floor=FloorConfig(mode="observar"), watch_kw={"residue": ("metal", 0.9)}, world=world)
        with tempfile.TemporaryDirectory() as tmp:
            recorder = TelemetryRecorder(tmp, lambda: dict(world.bus.latest()), interval_s=0.05, rest_s=0.1)
            runner._recorder = recorder
            original = world.wait
            runner._wait = lambda seconds: (time.sleep(0.02), original(seconds))[1]
            run(runner)
            time.sleep(0.4)
            recorder.close()
            lines = [json.loads(line) for line in
                     sorted(Path(tmp).glob("mision_*_r1.jsonl"))[0].read_text(encoding="utf-8").splitlines()]
        summary = lines[-1]["resumen"]
        self.assertEqual(summary["vigilancia"]["modo"], "observar")
        self.assertEqual(summary["vigilancia"]["residuos_en_ruta"][0]["categoria"], "metal")

    def test_page_has_the_block_and_renders_with_text_content(self):
        from robotica.web_panel_page import PAGE_HTML

        self.assertIn('id="c_vigilancia"', PAGE_HTML)
        body = PAGE_HTML.split("function renderFloor", 1)[1].split("function renderHeader", 1)[0]
        self.assertIn("textContent", body + PAGE_HTML)
        self.assertNotIn("innerHTML", PAGE_HTML)
        self.assertIn("renderFloor(s);", PAGE_HTML)


class StartupHoldTests(unittest.TestCase):
    """ALTO-1: en exigir el robot no se mueve hasta la primera observación usable y fresca."""

    def forward_times(self, runner):
        times: list[float] = []
        original = runner.world.drive_forward
        runner.world.drive_forward = lambda speed: (times.append(runner.world.t), original(speed))[1]
        return times

    def test_exigir_holds_at_speed_zero_until_the_first_fresh_observation(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", grace_s=1.0, startup_s=5.0),
                             watch_kw={"ready_at": 1.5}, drive_s=4.0)
        times = self.forward_times(runner)
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertTrue(times and min(times) >= 1.5, times)
        self.assertEqual(count(runner, "FLOOR_WATCH_WAIT"), 1)
        self.assertEqual(count(runner, "FLOOR_WATCH_LOST"), 0)

    def test_the_hold_is_visible_in_the_snapshot(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", startup_s=5.0), watch_kw={"ready_at": 1.5}, drive_s=4.0)
        seen: list[object] = []
        runner.world.script.append((1.0, lambda: seen.append(runner.snapshot()["vigilancia"]["espera_arranque"])))
        runner.world.script.append((2.5, lambda: seen.append(runner.snapshot()["vigilancia"]["espera_arranque"])))
        run(runner)
        self.assertEqual(seen, [True, False])

    def test_startup_limit_latches_floor_watch_lost_without_moving(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", grace_s=1.0, startup_s=2.0),
                             watch_kw={"ready_at": 1000.0}, drive_s=20.0)
        times = self.forward_times(runner)
        stops = track_stop(runner)
        self.assertEqual(run(runner), "STOPPED:MISSION")
        snap = runner.snapshot()
        self.assertEqual((snap["stop_source"], snap["stop_reason"]), ("MISSION", "FLOOR_WATCH_LOST"))
        self.assertEqual(times, [])
        self.assertTrue(stops and 2.0 <= stops[0] < 3.5, stops)

    def test_an_old_observation_does_not_release_the_hold(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", startup_s=2.0), watch_kw={"obs_age": 9.0}, drive_s=20.0)
        times = self.forward_times(runner)
        self.assertEqual(run(runner), "STOPPED:MISSION")
        self.assertEqual(times, [])

    def test_avisar_and_observar_do_not_hold(self):
        for mode in ("avisar", "observar"):
            with self.subTest(mode=mode):
                runner = make_runner(floor=FloorConfig(mode=mode), watch_kw={"ready_at": 1000.0}, drive_s=3.0)
                times = self.forward_times(runner)
                run(runner)
                self.assertTrue(times and min(times) < 1.0, times)
                self.assertEqual(count(runner, "FLOOR_WATCH_WAIT"), 0)

    def test_running_without_fresh_data_stops_after_grace_once_not_twice(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", grace_s=1.0),
                             watch_kw={"health": WatchHealth.STALE}, drive_s=20.0)
        stops = track_stop(runner)
        self.assertEqual(run(runner), "STOPPED:MISSION")
        self.assertTrue(stops and 1.0 <= stops[0] < 2.0, stops)  # antes: margen de arranque + tolerancia (>= 2,3 s)

    def test_slow_health_with_an_old_observation_is_not_healthy_in_exigir(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", grace_s=1.0),
                             watch_kw={"health": WatchHealth.SLOW}, drive_s=20.0)
        runner.world.script.append((1.0, lambda: setattr(runner.watch, "obs_age", 4.0)))
        stops = track_stop(runner)
        self.assertEqual(run(runner), "STOPPED:MISSION")
        self.assertEqual(runner.snapshot()["stop_reason"], "FLOOR_WATCH_LOST")
        self.assertTrue(stops and stops[0] < 3.0, stops)

    def test_slow_health_with_fresh_observation_is_healthy(self):
        runner = make_runner(floor=FloorConfig(mode="exigir", grace_s=1.0),
                             watch_kw={"health": WatchHealth.SLOW}, drive_s=4.0)
        self.assertEqual(run(runner), "ROUTE_COMPLETED")

    def test_startup_must_be_positive(self):
        for bad in (0, -1, float("nan")):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                FloorConfig(mode="exigir", startup_s=bad)


class CliffUnavailableTests(unittest.TestCase):
    """ALTO-4: un precipicio pedido y no disponible nunca se queda en silencio."""

    def test_avisar_without_detector_shows_not_available_even_without_camera(self):
        runner = make_runner(floor=FloorConfig(cliff_mode="avisar"), cliff=None)
        self.assertEqual(runner.snapshot()["vigilancia"]["precipicio"], "NO_DISPONIBLE")
        self.assertEqual(run(runner), "ROUTE_COMPLETED")

    def test_parar_without_detector_does_not_move_and_latches(self):
        runner = make_runner(floor=FloorConfig(cliff_mode="parar"), cliff=None)
        self.assertEqual(run(runner), "STOPPED:MISSION")
        self.assertEqual(runner.snapshot()["stop_reason"], "CLIFF_UNAVAILABLE")
        self.assertEqual(speeds(runner), [])

    def test_parar_without_grayscale_reader_does_not_move(self):
        runner = make_runner(floor=FloorConfig(cliff_mode="parar"), cliff=CliffDetector(THRESHOLDS), gray=None)
        self.assertEqual(run(runner), "STOPPED:MISSION")
        self.assertEqual(runner.snapshot()["stop_reason"], "CLIFF_UNAVAILABLE")
        self.assertEqual(speeds(runner), [])

    def test_cliff_off_has_no_block_and_available_detector_reports_ok(self):
        self.assertNotIn("vigilancia", make_runner(floor=None).snapshot())
        runner = make_runner(floor=FloorConfig(cliff_mode="parar"), cliff=CliffDetector(THRESHOLDS),
                             gray=lambda t: FLOOR)
        self.assertEqual(runner.snapshot()["vigilancia"]["precipicio"], "ok")


class SingleGrayReadTests(unittest.TestCase):
    """MEDIO-7: una sola lectura de grises por ciclo, antes del ultrasonido y reutilizada por la política."""

    def test_policy_and_cliff_share_one_reading_per_cycle(self):
        reads: list[float] = []
        steps: list[tuple] = []

        class Spy:
            def step(self, distance, elapsed, gray=None):
                steps.append(gray)
                return CRUISE

        runner = make_runner(floor=FloorConfig(cliff_mode="parar"), cliff=CliffDetector(THRESHOLDS),
                             gray=lambda t: reads.append(t) or FLOOR)
        runner._policy_factory = Spy
        self.assertEqual(run(runner), "ROUTE_COMPLETED")
        self.assertTrue(steps)
        self.assertLessEqual(len(reads), len(steps) + 1)
        self.assertTrue(all(gray == FLOOR for gray in steps))

    def test_a_stale_reading_is_not_reused_by_the_policy(self):
        reads: list[float] = []
        steps: list[tuple] = []

        class Spy:
            def step(self, distance, elapsed, gray=None):
                steps.append(gray)
                return CRUISE

        runner = make_runner(floor=FloorConfig(cliff_mode="parar"), cliff=CliffDetector(THRESHOLDS),
                             gray=lambda t: reads.append(t) or FLOOR)
        runner._policy_factory = Spy
        original = runner._read_distance_cm

        def slow_distance():
            runner.world.t += 0.5  # el ultrasonido tarda: la lectura previa ya es vieja
            return original()
        runner._read_distance_cm = slow_distance
        run(runner)
        self.assertGreaterEqual(len(reads), 2 * len(steps) - 2)  # una para el precipicio y otra para la política


class LightCheckOrderTests(unittest.TestCase):
    """MEDIO-9: la cámara no se abre mientras la prueba de luz (rpicam-still) sigue en marcha."""

    def test_leg_begin_waits_for_the_light_check_before_starting_the_camera(self):
        import time as real_time
        state = {"light_done": False}

        def slow_light():
            real_time.sleep(0.3)
            state["light_done"] = True
            return None

        runner = make_runner(floor=FloorConfig(mode="observar"), drive_s=2.0)
        runner._hooks.check_light = slow_light
        runner.watch.start = lambda: runner.watch.calls.append(("start", state["light_done"]))
        run(runner)
        self.assertIn(("start", True), runner.watch.calls)

    def test_if_the_light_check_never_ends_the_camera_is_not_started(self):
        import threading
        from unittest.mock import patch

        release = threading.Event()
        runner = make_runner(floor=FloorConfig(mode="observar"), drive_s=2.0)
        runner._hooks.check_light = lambda: release.wait(5.0) and None
        try:
            with patch("robotica.mission_runner.LIGHT_CHECK_JOIN_S", 0.05):
                run(runner)
        finally:
            release.set()
        self.assertNotIn("start", runner.watch.calls)
        self.assertTrue(any("prueba de luz" in line for line in runner.logs), runner.logs)


class MotionGateTests(unittest.TestCase):
    """MEDIO-10: el servo de la cámara solo se mueve con la misión en marcha y sin parada enclavada."""

    def test_gate_is_closed_before_during_stop_and_after_the_leg(self):
        runner = make_runner(floor=FloorConfig(mode="observar"), drive_s=2.0)
        runner.watch.gate = runner.floor_motion_allowed
        self.assertFalse(runner.floor_motion_allowed())
        run(runner)
        self.assertTrue(runner.watch.gate_seen and all(runner.watch.gate_seen))
        self.assertFalse(runner.floor_motion_allowed())

    def test_latched_stop_closes_the_gate_while_driving(self):
        runner = make_runner(floor=FloorConfig(mode="observar"), drive_s=2.0)
        runner._floor_driving = True
        self.assertTrue(runner.floor_motion_allowed())
        runner._arbiter.request(StopSource.MISSION, "X")
        self.assertFalse(runner.floor_motion_allowed())

    def test_cliff_stop_latches_and_the_gate_closes(self):
        runner = make_runner(floor=FloorConfig(cliff_mode="parar"), cliff=CliffDetector(THRESHOLDS),
                             gray=lambda t: HOLE if t >= 1.0 else FLOOR)
        run(runner)
        self.assertFalse(runner.floor_motion_allowed())

    def test_the_camera_is_not_resumed_after_the_inspection_only_at_the_next_leg(self):
        calls: list[str] = []
        runner = make_runner(floor=FloorConfig(mode="observar"), calls=calls, drive_s=2.0)
        runner._hooks.capture_photo = lambda: calls.append("capture") or "foto.jpg"
        runner._hooks.station_photos = 1
        runner._hooks.station_id = "BAHIA-1"
        runner._hooks.classify = lambda path: type("R", (), {
            "decision": "OK", "confidence": 0.9, "latency_ms": 1.0, "reason": "OK", "category": None})()
        run(runner)
        last = len(calls) - 1 - calls[::-1].index("capture")
        self.assertNotIn("resume", calls[last + 1:])


if __name__ == "__main__":
    unittest.main()
