"""H4+: pausa manual, exámenes, sin conexión, sensores y progreso de la misión."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
import threading
import unittest
from unittest import mock

from robotica.mission_offline import OfflineTracker, link_events_for
from robotica.mission_progress import ProgressTracker
from test_mission_runner import ApiRetryTests, FakeResult, World, build, start_at


def events_of(runner):
    return [item["event"] for item in runner.events_log()]


def command_at(world, t, kind, intent):
    world.script.append((t, lambda: world.bus.submit_command(kind, intent)))


def spy_external(runner):
    calls = []
    runner._hooks.request_external_stop = lambda reason, confirmada=False: calls.append(reason) or True
    return calls


def forward_count(world):
    return sum(1 for event in world.events if event[0] == "forward")


class ManualPauseTests(unittest.TestCase):
    def test_pause_stops_motors_without_latching_or_asking_supervisor(self):
        world = World()
        runner = build(world, drive_s=10.0)
        external = spy_external(runner)
        seen = {}
        start_at(world, 0.2)
        command_at(world, 1.0, "PAUSA", "p1")

        def probe():
            seen["snap"] = runner.snapshot()
            seen["latched"] = bool(world.arbiter())
            seen["external"] = list(external)
            seen["last_event"] = world.events[-2:]

        world.script.append((2.0, probe))
        world.exit_at = 2.5
        runner.run()
        self.assertTrue(seen["snap"]["paused"])
        self.assertFalse(seen["latched"])
        self.assertEqual(seen["external"], [])
        self.assertEqual(seen["last_event"], [("stop",), ("center",)])
        self.assertIn("PAUSED:p1", events_of(runner))

    def test_resume_with_reanudar_prefix_drives_again_and_clears_pause(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        command_at(world, 1.0, "PAUSA", "p1")
        start_at(world, 3.0, "reanudar-1")
        resumed = {}
        world.script.append((3.5, lambda: resumed.update(count=forward_count(world))))
        world.exit_at = 5.0
        runner.run()
        self.assertIn("PAUSE_RESUMED:reanudar-1", events_of(runner))
        self.assertGreater(forward_count(world), resumed["count"])
        self.assertFalse(world.bus.latest()["paused"])
        self.assertEqual(world.armed_calls.count(True), 2)

    def test_resume_without_prefix_is_rejected_and_robot_stays_paused(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        command_at(world, 1.0, "PAUSA", "p1")
        start_at(world, 3.0, "inicio-2")
        world.exit_at = 4.0
        runner.run()
        self.assertIn("START_REJECTED:inicio-2:NOT_A_RESUME", events_of(runner))
        self.assertNotIn("PAUSE_RESUMED:inicio-2", events_of(runner))

    def test_panel_stop_during_pause_ends_mission_and_tells_supervisor(self):
        world = World()
        runner = build(world, drive_s=10.0)
        external = spy_external(runner)
        start_at(world, 0.2)
        command_at(world, 1.0, "PAUSA", "p1")
        world.script.append((2.0, lambda: world.bus.submit_stop("stop-1")))
        world.exit_at = 4.0
        outcome = runner.run()
        self.assertEqual(outcome, "STOPPED:PANEL")
        self.assertEqual(external, ["PANEL"])
        self.assertFalse(world.bus.latest()["paused"])

    def test_link_loss_during_pause_blocks_resume_until_stable_heartbeat(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        command_at(world, 1.0, "PAUSA", "p1")
        world.script.append((1.5, lambda: setattr(world, "heartbeat", False)))
        start_at(world, 2.5, "reanudar-sin-enlace")
        world.script.append((3.0, lambda: setattr(world, "heartbeat", True)))
        start_at(world, 3.3, "reanudar-pronto")
        start_at(world, 5.0, "reanudar-bueno")
        world.exit_at = 6.0
        runner.run()
        log = events_of(runner)
        self.assertIn("START_REJECTED:reanudar-sin-enlace:LINK_NOT_STABLE", log)
        # Con el enlace ya vivo, el CONTINUAR temprano espera a que sea estable (no se pierde).
        self.assertIn("PAUSE_RESUMED:reanudar-pronto", log)
        self.assertNotIn("START_REJECTED:reanudar-pronto:LINK_NOT_STABLE", log)
        kinds = [e["kind"] for e in runner.snapshot()["offline"]["events"]]
        self.assertIn("ENLACE_PERDIDO", kinds)
        self.assertIn("ENLACE_PAUSA", kinds)

    def test_manual_pauses_are_unlimited_even_without_link_resume_budget(self):
        world = World()
        runner = build(world, drive_s=20.0, link_resume_max=0)
        start_at(world, 0.2)
        for index in range(4):
            command_at(world, 1.0 + 3 * index, "PAUSA", f"p{index}")
            start_at(world, 2.0 + 3 * index, f"reanudar-{index}")
        world.exit_at = 14.0
        runner.run()
        log = events_of(runner)
        self.assertEqual(sum(1 for e in log if e.startswith("PAUSE_RESUMED:")), 4)

    def test_pause_time_does_not_consume_drive_s(self):
        world = World()
        runner = build(world, drive_s=2.0)
        start_at(world, 0.2)
        command_at(world, 1.0, "PAUSA", "p1")
        start_at(world, 8.0, "reanudar-1")
        world.exit_at = 14.0
        outcome = runner.run()
        self.assertEqual(outcome, "ROUTE_COMPLETED")
        self.assertGreater(world.t, 8.0)  # el tiempo de pausa no gastó el recorrido

    def test_stale_pause_is_discarded_and_does_not_stop_the_robot_later(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)

        def inject_old_pause():
            runner._deferred_commands = [SimpleNamespace(
                kind="PAUSA", intent_id="vieja", received_monotonic=runner._monotonic() - 10.0)]

        world.script.append((1.0, inject_old_pause))
        world.exit_at = 2.5
        runner.run()
        self.assertIn("COMMAND_REJECTED:vieja:STALE", events_of(runner))
        self.assertNotIn("PAUSED:vieja", events_of(runner))
        self.assertFalse(world.bus.latest()["paused"])

    def test_pause_when_idle_is_rejected(self):
        world = World()
        runner = build(world, drive_s=5.0)
        command_at(world, 0.1, "PAUSA", "p1")
        world.exit_at = 0.5
        runner.run()
        self.assertIn("COMMAND_REJECTED:p1:NOT_RUNNING", events_of(runner))

    def test_second_pause_while_paused_is_rejected(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        command_at(world, 1.0, "PAUSA", "p1")
        command_at(world, 2.0, "PAUSA", "p2")
        world.exit_at = 3.0
        runner.run()
        self.assertIn("COMMAND_REJECTED:p2:ALREADY_PAUSED", events_of(runner))


class ExamTests(unittest.TestCase):
    @staticmethod
    def _api(runner, send):
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=object(), reason=None)
        runner._hooks.send_report = send

    def test_manual_exam_is_rejected_while_driving(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        command_at(world, 1.0, "EXAMINAR", "e1")
        world.exit_at = 2.0
        runner.run()
        self.assertIn("COMMAND_REJECTED:e1:MUST_BE_STOPPED", events_of(runner))
        self.assertEqual(runner.exams_snapshot(), [])

    def test_manual_exam_when_idle_takes_photo_with_motors_stopped(self):
        world = World()
        runner = build(world, drive_s=5.0, capture=lambda: Path("/fotos/mision-x.jpg"))
        command_at(world, 0.1, "EXAMINAR", "e1")
        world.exit_at = 0.6
        runner.run()
        exams = runner.snapshot()["exams"]
        self.assertEqual(len(exams), 1)
        self.assertEqual((exams[0]["origin"], exams[0]["id"], exams[0]["photo"]), ("MANUAL", "e1", "mision-x.jpg"))
        self.assertEqual(exams[0]["local"]["decision"], "OK")
        self.assertEqual(exams[0]["api"]["state"], "DISABLED")
        self.assertEqual(forward_count(world), 0)
        self.assertIn("EXAM_STARTED:MANUAL:e1", events_of(runner))

    def test_manual_exam_while_paused_is_accepted(self):
        world = World()
        runner = build(world, drive_s=10.0)
        start_at(world, 0.2)
        command_at(world, 1.0, "PAUSA", "p1")
        command_at(world, 2.0, "EXAMINAR", "e1")
        world.script.append((2.5, lambda: runner.join_exams(3.0)))
        world.exit_at = 3.0
        runner.run()
        self.assertEqual([e["origin"] for e in runner.exams_snapshot()], ["MANUAL"])

    def test_api_runs_in_background_and_loop_keeps_ticking(self):
        world = World()
        runner = build(world, drive_s=5.0)
        gate = threading.Event()
        self._api(runner, lambda request: gate.wait(5.0) and ApiRetryTests._ok())
        seen = {}
        command_at(world, 0.1, "EXAMINAR", "e1")

        def while_pending():
            deadline = threading.Event()
            for _ in range(300):
                if runner.exams_snapshot():
                    break
                deadline.wait(0.01)
            seen["pending"] = runner.exams_snapshot()[0]["api"]["state"]
            seen["time"] = world.t
            gate.set()
            runner.join_exams(3.0)
            seen["final"] = runner.exams_snapshot()[0]["api"]["state"]

        world.script.append((0.5, while_pending))
        world.exit_at = 1.5
        runner.run()
        self.assertEqual(seen["pending"], "PENDING")
        self.assertEqual(seen["final"], "AVAILABLE")
        self.assertGreaterEqual(seen["time"], 0.5)

    def _obstacle_runner(self, world, distances, *, capture=None, **config):
        world.distances = distances
        runner = build(world, drive_s=20.0, obstacle_exam=True, capture=capture or (lambda: Path("obs.jpg")),
                       **config)
        start_at(world, 0.2)
        return runner

    def test_obstacle_exam_runs_once_per_wait_with_motors_stopped_and_asks(self):
        world = World()
        release = threading.Event()

        def capture():
            release.wait(3.0)
            return Path("obs.jpg")

        runner = self._obstacle_runner(world, lambda t: 15.0 if 1.0 <= t < 5.0 else 150.0, capture=capture)
        marks = {}
        world.script.append((1.2, lambda: marks.update(start=forward_count(world))))
        world.script.append((2.0, lambda: (marks.update(during=forward_count(world),
                                                          prompt=runner.prompt_snapshot()["state"]),
                                           release.set(), runner.join_exams(3.0))))
        world.script.append((3.0, lambda: marks.update(asked=runner.prompt_snapshot())))
        world.exit_at = 9.0
        runner.run()
        self.assertEqual(marks["prompt"], "EXAMINING")
        self.assertEqual(marks["during"], marks["start"])  # sin avance mientras se examina
        self.assertEqual(marks["asked"]["state"], "ASK")
        self.assertEqual([e["origin"] for e in runner.exams_snapshot()], ["OBSTACULO"])
        self.assertEqual(sum(1 for e in events_of(runner) if e.startswith("EXAM_STARTED:OBSTACULO")), 1)
        self.assertEqual(runner.prompt_snapshot()["state"], "NONE")  # el obstáculo se retiró

    def test_without_obstacle_photo_asks_without_taking_a_photo(self):
        world = World()
        shots = []
        runner = self._obstacle_runner(world, lambda t: 15.0 if 1.0 <= t < 5.0 else 150.0,
                                       capture=lambda: shots.append(1) or Path("obs.jpg"), obstacle_photo=False)
        marks = {}
        world.script.append((2.0, lambda: marks.update(asked=runner.prompt_snapshot()["state"])))
        world.exit_at = 9.0
        runner.run()
        self.assertEqual(marks["asked"], "ASK")
        self.assertEqual(shots, [])
        self.assertFalse(any(e.startswith("EXAM_STARTED") for e in events_of(runner)))

    def test_hung_exam_times_out_stops_mission_and_never_releases_the_gate(self):
        world = World()
        release = threading.Event()

        def capture():
            release.wait(3.0)
            return Path("obs.jpg")

        runner = self._obstacle_runner(world, lambda t: 15.0 if t >= 1.0 else 150.0, capture=capture)
        world.exit_at = 40.0
        try:
            with mock.patch("robotica.mission_exam.EXAM_TIMEOUT_S", 5.0):  # drive_s=20 acaba antes de 20 s
                outcome = runner.run()
        finally:
            release.set()
            runner.join_exams(3.0)
        self.assertEqual(outcome, "STOPPED:MISSION")
        self.assertTrue(any("EXAM_TIMEOUT" in event for event in events_of(runner)))
        exams = runner.exams_snapshot()
        self.assertEqual([e["local"]["reason"] for e in exams], ["EXAM_TIMEOUT"])
        self.assertEqual(exams[0]["local"]["decision"], "INCIDENCIA")

    def test_exam_thread_start_failure_releases_running_flag(self):
        world = World()
        runner = build(world, drive_s=5.0)
        original = threading.Thread.start

        def boom(self_thread):
            if self_thread.name == "examen":
                raise RuntimeError("can't start new thread")
            return original(self_thread)

        threading.Thread.start = boom
        try:
            self.assertFalse(runner._start_exam("MANUAL", "e-x"))
        finally:
            threading.Thread.start = original
        self.assertFalse(runner._exam_busy())

    def test_robot_never_moves_while_exam_runs_even_if_path_clears(self):
        world = World()
        release = threading.Event()

        def capture():
            release.wait(3.0)
            return Path("obs.jpg")

        runner = self._obstacle_runner(world, lambda t: 15.0 if 1.0 <= t < 1.3 else 150.0, capture=capture)
        marks = {}
        world.script.append((1.1, lambda: marks.update(start=forward_count(world))))
        world.script.append((4.0, lambda: (marks.update(before_release=forward_count(world)), release.set(),
                                           runner.join_exams(3.0))))
        world.exit_at = 6.0
        runner.run()
        self.assertEqual(marks["before_release"], marks["start"])
        self.assertGreater(forward_count(world), marks["before_release"])  # después sí sigue

    def test_follow_only_clears_prompt_and_robot_waits_for_clear_path(self):
        world = World()
        runner = self._obstacle_runner(world, lambda t: 15.0 if 1.0 <= t < 6.0 else 150.0)
        marks = {}
        world.script.append((2.0, lambda: runner.join_exams(3.0)))
        command_at(world, 2.5, "SEGUIR", "s1")
        world.script.append((4.0, lambda: marks.update(prompt=runner.prompt_snapshot()["state"],
                                                       count=forward_count(world))))
        world.script.append((5.9, lambda: marks.update(before_clear=forward_count(world))))
        world.exit_at = 9.0
        runner.run()
        self.assertEqual(marks["prompt"], "NONE")
        self.assertEqual(marks["before_clear"], marks["count"])  # SEGUIR no mueve: la política espera
        self.assertIn("COMMAND_ACCEPTED:SEGUIR:s1", events_of(runner))
        self.assertGreater(forward_count(world), marks["count"])

    def test_avoid_without_option_is_rejected(self):
        world = World()
        runner = self._obstacle_runner(world, lambda t: 15.0 if t >= 1.0 else 150.0)
        world.script.append((2.0, lambda: runner.join_exams(3.0)))
        command_at(world, 2.5, "SORTEAR", "o1")
        world.exit_at = 4.0
        runner.run()
        self.assertIn("COMMAND_REJECTED:o1:AVOID_DISABLED", events_of(runner))
        self.assertEqual(runner.prompt_snapshot()["state"], "ASK")

    def test_avoid_enabled_but_not_implemented_is_rejected_and_asks_again(self):
        world = World()
        runner = self._obstacle_runner(world, lambda t: 15.0 if t >= 1.0 else 150.0, avoid_enabled=True)
        world.script.append((2.0, lambda: runner.join_exams(3.0)))
        command_at(world, 2.5, "SORTEAR", "sortear-obs-1-o1")
        world.exit_at = 4.0
        runner.run()
        self.assertIn("COMMAND_REJECTED:sortear-obs-1-o1:AVOID_NOT_IMPLEMENTED", events_of(runner))
        self.assertEqual(runner.prompt_snapshot(), {"state": "ASK", "exam_id": "obs-1", "avoid_enabled": True})

    def test_follow_or_avoid_without_prompt_are_rejected(self):
        world = World()
        runner = build(world, drive_s=5.0)
        command_at(world, 0.1, "SEGUIR", "s1")
        command_at(world, 0.2, "SORTEAR", "o1")
        world.exit_at = 0.5
        runner.run()
        log = events_of(runner)
        self.assertIn("COMMAND_REJECTED:s1:NO_OBSTACLE_PROMPT", log)
        self.assertIn("COMMAND_REJECTED:o1:AVOID_DISABLED", log)

    def test_no_obstacle_exam_without_the_option(self):
        world = World(lambda t: 15.0 if t >= 1.0 else 150.0)
        runner = build(world, drive_s=20.0)
        start_at(world, 0.2)
        world.exit_at = 3.0
        runner.run()
        self.assertEqual(runner.exams_snapshot(), [])
        self.assertEqual(runner.prompt_snapshot()["state"], "NONE")


class OfflineTests(unittest.TestCase):
    def test_without_api_state_is_sin_api_and_stays(self):
        tracker = OfflineTracker(api_configured=False)
        tracker.note_api_result(False, "TIMEOUT", 1)
        self.assertEqual(tracker.snapshot()["internet"], "SIN_API")

    def test_timeout_means_sin_internet_and_available_recovers(self):
        changes = []
        tracker = OfflineTracker(api_configured=True, on_change=changes.append)
        tracker.note_api_result(False, "NETWORK_ERROR", 1)
        lost = tracker.snapshot()
        tracker.note_api_result(True, "OK", 2)
        self.assertEqual(lost["internet"], "SIN_INTERNET")
        self.assertIsNotNone(lost["since"])
        self.assertEqual(tracker.snapshot()["internet"], "OK")
        self.assertEqual(changes, ["INTERNET_LOST", "INTERNET_RECOVERED"])
        kinds = [e["kind"] for e in tracker.snapshot()["events"]]
        self.assertEqual(kinds[:2], ["INTERNET_RECUPERADO", "API_OK"])  # el más reciente primero

    def test_http_error_does_not_change_internet_state(self):
        tracker = OfflineTracker(api_configured=True)
        tracker.note_api_result(False, "HTTP_500", 1)
        self.assertEqual(tracker.snapshot()["internet"], "DESCONOCIDO")

    def test_last_photo_before_loss_is_the_last_photo_taken_with_internet(self):
        tracker = OfflineTracker(api_configured=True)
        tracker.note_photo("a.jpg")
        tracker.note_api_result(False, "TIMEOUT", 1)
        tracker.note_photo("b-sin-internet.jpg")
        self.assertEqual(tracker.snapshot()["last_photo_before_loss"]["photo"], "a.jpg")

    def test_probe_needs_two_failures_to_lose_and_one_success_to_recover(self):
        results = iter([True, False, True, False, False, True])
        tracker = OfflineTracker(api_configured=True, probe=lambda: next(results))
        states = []
        for _ in range(6):
            tracker.poll_probe_once()
            states.append(tracker.state)
        self.assertEqual(states, ["OK", "OK", "OK", "OK", "SIN_INTERNET", "OK"])

    def test_probe_is_ignored_without_api(self):
        tracker = OfflineTracker(api_configured=False, probe=lambda: False)
        tracker.poll_probe_once()
        tracker.poll_probe_once()
        self.assertEqual(tracker.state, "SIN_API")

    def test_events_are_bounded_to_30(self):
        tracker = OfflineTracker(api_configured=True)
        for index in range(50):
            tracker.add_event("API_INTENTO", str(index))
        events = tracker.snapshot()["events"]
        self.assertEqual((len(events), events[0]["detail"]), (30, "49"))

    def test_link_events_mapping(self):
        self.assertEqual([k for k, _ in link_events_for("LINK_LOST_PAUSED")], ["ENLACE_PERDIDO", "ENLACE_PAUSA"])
        self.assertEqual(link_events_for("LINK_RESUMED:reanudar-1")[0][0], "ENLACE_REANUDADO")
        self.assertEqual(link_events_for("OBSTACLE_HOLD"), ())

    def test_runner_goes_offline_on_api_timeout_and_keeps_photo_before_loss(self):
        world = World()
        runner = build(world, drive_s=5.0, api_retry_window_s=0.0)
        photos = iter(["uno.jpg", "dos.jpg"])
        runner._hooks.capture_photo = lambda: Path(next(photos))
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=object(), reason=None)
        results = iter([ApiRetryTests._ok(), ApiRetryTests._timeout()])
        runner._hooks.send_report = lambda request: next(results)
        voice = []
        runner._hooks.on_event = voice.append
        command_at(world, 0.1, "EXAMINAR", "e1")
        world.script.append((0.4, lambda: runner.join_exams(3.0)))
        command_at(world, 0.6, "EXAMINAR", "e2")
        world.script.append((0.9, lambda: runner.join_exams(3.0)))
        world.exit_at = 1.2
        runner.run()
        offline = runner.snapshot()["offline"]
        self.assertEqual(offline["internet"], "SIN_INTERNET")
        self.assertEqual(offline["last_photo_before_loss"]["photo"], "dos.jpg")
        self.assertIn("INTERNET_LOST", voice)
        kinds = {e["kind"] for e in offline["events"]}
        self.assertTrue({"INTERNET_PERDIDO", "API_FALLO", "API_OK", "API_INTENTO"} <= kinds)
        exams = runner.snapshot()["exams"]
        self.assertEqual(exams[0]["api"]["state"], "UNAVAILABLE")
        self.assertEqual(exams[0]["internet_at_capture"], "OK")


class SnapshotTests(unittest.TestCase):
    def test_snapshot_has_all_contract_keys(self):
        world = World()
        runner = build(world, drive_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 3.0
        runner.run()
        snap = world.bus.latest()
        for key in ("paused", "resume_ready", "sensors", "exams", "obstacle_prompt", "offline", "progress",
                    "supervisor"):
            self.assertIn(key, snap)
        self.assertEqual(set(snap["sensors"]), {"distance_cm", "gray", "gray_class", "battery_v", "obstacle",
                                                "speed", "speed_reason"})
        self.assertEqual(set(snap["offline"]), {"internet", "since", "last_photo_before_loss", "events"})
        self.assertEqual(set(snap["obstacle_prompt"]), {"state", "exam_id", "avoid_enabled"})
        self.assertEqual(set(snap["supervisor"]), {"armed", "latched", "latch_reason", "rearm_pending", "panel_rearm_allowed"})
        self.assertEqual(set(snap["progress"]), {"phase", "phases", "elapsed_s"})
        self.assertEqual(snap["offline"]["internet"], "SIN_API")

    def test_bay_inspection_appears_as_bahia_exam_and_progress_reaches_fin(self):
        world = World()
        runner = build(world, drive_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 3.0
        runner.run()
        snap = world.bus.latest()
        self.assertEqual([e["origin"] for e in snap["exams"]], ["BAHIA"])
        self.assertEqual(set(snap["exams"][0]), {"id", "origin", "at", "photo", "local", "api",
                                                  "internet_at_capture", "views"})
        names = [p["name"] for p in snap["progress"]["phases"]]
        self.assertEqual(names, ["ESPERANDO", "EN_RUTA", "BAHIA", "INSPECCION", "FIN"])
        self.assertEqual(snap["progress"]["phase"], "FIN")

    def test_sensors_report_distance_speed_and_obstacle(self):
        world = World(lambda t: 15.0 if t >= 1.5 else 150.0)
        runner = build(world, drive_s=20.0)
        start_at(world, 0.2)
        marks = {}
        world.script.append((1.2, lambda: marks.update(moving=runner.snapshot()["sensors"])))
        world.script.append((2.5, lambda: marks.update(held=runner.snapshot()["sensors"])))
        world.exit_at = 3.0
        runner.run()
        self.assertEqual((marks["moving"]["obstacle"], marks["moving"]["speed_reason"]), (False, "CRUCERO"))
        self.assertGreater(marks["moving"]["speed"], 0)
        self.assertEqual((marks["held"]["obstacle"], marks["held"]["speed"], marks["held"]["speed_reason"]),
                         (True, 0.0, "PARADO"))
        self.assertEqual(marks["held"]["distance_cm"], 15.0)

    def test_idle_sensors_are_published_only_when_enabled(self):
        world = World(lambda t: 77.0)
        runner = build(world, drive_s=5.0, idle_sensors_s=0.2)
        world.exit_at = 1.0
        runner.run()
        self.assertEqual(world.bus.latest()["sensors"]["distance_cm"], 77.0)
        quiet_world = World(lambda t: 77.0)
        quiet = build(quiet_world, drive_s=5.0)
        quiet_world.exit_at = 1.0
        quiet.run()
        self.assertIsNone(quiet_world.bus.latest()["sensors"]["distance_cm"])

    def test_waiting_announcement_once_and_rearm_hint_when_supervisor_not_ready(self):
        world = World()
        runner = build(world, drive_s=5.0, supervisor=(False, "NOT_ARMED"))
        world.exit_at = 0.5
        runner.run()
        log = events_of(runner)
        self.assertEqual(log.count("AWAITING_START"), 1)
        self.assertTrue(any(e.startswith("REARM_NEEDED") for e in log))

    def test_supervisor_state_comes_from_hook_with_cache(self):
        world = World()
        runner = build(world, drive_s=5.0)
        calls = []
        runner._hooks.supervisor_state = lambda: calls.append(1) or {
            "armed": False, "latched": True, "latch_reason": "BOOT", "rearm_pending": True}
        world.exit_at = 0.5
        runner.run()
        view = world.bus.latest()["supervisor"]
        self.assertEqual((view["armed"], view["latched"], view["latch_reason"], view["rearm_pending"]),
                         (False, True, "BOOT", True))
        self.assertLessEqual(len(calls), 2)  # caché de ~1 s

    def test_panel_rearm_allowed_reaches_panel(self):
        """Sin esta clave en la instantánea el panel nunca enseña el botón REARMAR."""
        world = World()
        runner = build(world, drive_s=5.0)
        runner._hooks.supervisor_state = lambda: {
            "armed": False, "latched": True, "latch_reason": "PARADA_CONFIRMADA:PANEL",
            "rearm_pending": False, "panel_rearm_allowed": True}
        world.exit_at = 0.5
        runner.run()
        self.assertIs(world.bus.latest()["supervisor"]["panel_rearm_allowed"], True)

    def test_failing_supervisor_state_gives_empty_values(self):
        world = World()
        runner = build(world, drive_s=5.0)

        def boom():
            raise OSError("sin disco")

        runner._hooks.supervisor_state = boom
        world.exit_at = 0.3
        runner.run()
        self.assertEqual(world.bus.latest()["supervisor"],
                         {"armed": None, "latched": None, "latch_reason": None, "rearm_pending": False,
                          "panel_rearm_allowed": False})


class IdleHeartbeatTests(unittest.TestCase):
    def test_control_heartbeat_keeps_beating_while_waiting_for_start(self):
        world = World()
        runner = build(world, drive_s=5.0, supervisor=(False, "LATCHED"))
        world.exit_at = 1.0
        runner.run()
        self.assertGreaterEqual(world.beats, 8)  # un latido por ciclo de espera, sin armar nada
        self.assertEqual(world.armed_calls, [])


class ProgressTrackerTests(unittest.TestCase):
    def test_phases_close_in_order_and_repeats_are_ignored(self):
        clock = [0.0]
        tracker = ProgressTracker(lambda: clock[0])
        clock[0] = 2.0
        tracker.enter("EN_RUTA")
        tracker.enter("EN_RUTA")
        clock[0] = 5.0
        tracker.enter("OBSTACULO")
        snap = tracker.snapshot()
        self.assertEqual([(p["name"], p["start_s"], p["end_s"]) for p in snap["phases"]],
                         [("ESPERANDO", 0.0, 2.0), ("EN_RUTA", 2.0, 5.0), ("OBSTACULO", 5.0, None)])
        self.assertEqual((snap["phase"], snap["elapsed_s"]), ("OBSTACULO", 5.0))

    def test_unknown_phase_is_rejected(self):
        with self.assertRaises(ValueError):
            ProgressTracker(lambda: 0.0).enter("VOLANDO")


class VoiceWiringTests(unittest.TestCase):
    def test_runner_events_reach_on_event_for_pause_and_exam(self):
        world = World()
        runner = build(world, drive_s=10.0)
        heard = []
        runner._hooks.on_event = heard.append
        start_at(world, 0.2)
        command_at(world, 1.0, "PAUSA", "p1")
        command_at(world, 2.0, "EXAMINAR", "e1")
        world.script.append((2.5, lambda: runner.join_exams(3.0)))
        world.exit_at = 3.0
        runner.run()
        self.assertIn("AWAITING_START", heard)
        self.assertIn("PAUSED:p1", heard)
        self.assertIn("EXAM_STARTED:MANUAL:e1", heard)
        self.assertIn("EXAM_RESULT:MANUAL:e1:OK", heard)


if __name__ == "__main__":
    unittest.main()
