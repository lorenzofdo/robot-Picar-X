"""Casuísticas H4 de la misión (agente A): TERMINAR, MISSION_ENDED, hook de fin, API pendiente,
arranque sin línea, reenvío de dirección y reintento de foto."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
import threading
import time
import unittest

from robotica.control_bus import COMMAND_KINDS
from robotica.mission_runner import MissionHooks, MissionRunner
from robotica.mission_voice import voice_event_for
from robotica.station_inspection import inspect_station
from test_mission_runner import World, _events, build, start_at


def _ok():
    return SimpleNamespace(state="AVAILABLE", reason="OK", latency_ms=5.0, report=SimpleNamespace(
        observacion="o", riesgo="BAJO", recomendacion="r"))


def _join_hook(runner):
    thread = runner._finished_thread
    if thread is not None:
        thread.join(timeout=5.0)


def _history(runner):
    return [e["event"] for e in runner.events_log()]


class FakePolicy:
    """Solo clasifica grises: LINE si el valor es < 500."""

    def classify_gray(self, gray):
        return tuple("LINE" if v is not None and v < 500 else "FLOOR" for v in gray)


def _with_gray(runner, gray):
    runner._hooks.read_grayscale = lambda: gray
    runner._policy_factory = lambda: FakePolicy()


class TerminarTests(unittest.TestCase):
    def test_kind_registered(self):
        self.assertIn("TERMINAR", COMMAND_KINDS)

    def test_rejected_before_the_mission_ends(self):
        world = World()
        runner = build(world, drive_s=1.5)
        world.script.append((0.5, lambda: world.bus.submit_command("TERMINAR", "t-1")))
        seen = []
        world.script.append((0.6, lambda: seen.append(runner.snapshot()["can_finish"])))
        world.exit_at = 1.0
        runner.run()
        self.assertIn("COMMAND_REJECTED:t-1:MISSION_NOT_FINISHED", _history(runner))
        self.assertEqual(seen, [False])

    def test_accepted_at_final_rest_exits_without_latching_a_stop(self):
        world = World()
        runner = build(world, drive_s=1.5)
        start_at(world, 0.3)
        seen = {}

        def probe():
            seen["can_finish"] = runner.snapshot()["can_finish"]
            world.bus.submit_command("TERMINAR", "t-2")

        world.script.append((6.0, probe))
        world.exit_at = 60.0  # red de seguridad: sin TERMINAR no saldría antes
        outcome = runner.run()
        self.assertTrue(seen["can_finish"])
        self.assertEqual(outcome, "ROUTE_COMPLETED")
        self.assertLess(world.t, 20.0)
        self.assertIn("COMMAND_ACCEPTED:TERMINAR:t-2", _history(runner))
        self.assertIsNone(world.arbiter.latched)
        self.assertFalse(runner.snapshot()["can_finish"])

    def test_rest_stop_before_start_is_also_a_final_rest(self):
        world = World()
        runner = build(world, drive_s=1.5)
        world.script.append((0.5, lambda: world.bus.submit_stop("reposo")))
        world.script.append((2.0, lambda: world.bus.submit_command("TERMINAR", "t-3")))
        world.exit_at = 30.0
        runner.run()
        self.assertIn("COMMAND_ACCEPTED:TERMINAR:t-3", _history(runner))
        self.assertLess(world.t, 10.0)

    def test_voice_phrase(self):
        self.assertEqual(voice_event_for("COMMAND_ACCEPTED:TERMINAR:x"), "MISION_TERMINADA")


class MissionEndedTests(unittest.TestCase):
    def test_start_after_the_end_is_rejected_not_queued(self):
        world = World()
        runner = build(world, drive_s=1.5)
        start_at(world, 0.3)
        world.script.append((6.0, lambda: world.bus.submit_start("inicio-2")))
        world.exit_at = 8.0
        runner.run()
        self.assertIn("START_REJECTED:inicio-2:MISSION_ENDED", _history(runner))
        self.assertEqual(world.bus.take_start_requests(), ())

    def test_on_mission_finished_called_once_with_outcome(self):
        world, calls = World(), []
        runner = build(world, drive_s=1.5)
        runner._hooks.on_mission_finished = calls.append
        start_at(world, 0.3)
        world.exit_at = 8.0
        runner.run()
        _join_hook(runner)
        self.assertEqual(calls, ["ROUTE_COMPLETED"])

    def test_on_mission_finished_failure_is_ignored(self):
        world = World()
        runner = build(world, drive_s=1.5)

        def boom(outcome):
            raise RuntimeError("disco")

        runner._hooks.on_mission_finished = boom
        start_at(world, 0.3)
        world.exit_at = 8.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")

    def test_internal_error_notifies_hook(self):
        world, calls = World(), []
        runner = build(world, drive_s=1.5)
        runner._hooks.on_mission_finished = calls.append

        def broken():
            raise ValueError("fallo")

        runner._run_rounds = broken
        with self.assertRaises(ValueError):
            runner.run()
        _join_hook(runner)
        self.assertEqual(calls, ["INTERNAL_ERROR"])
        self.assertIn(("stop",), world.events)  # motores a 0 antes del aviso


class SafetyAfterEndTests(unittest.TestCase):
    def test_hook_runs_in_a_thread_without_blocking_the_rest(self):
        world, gate, seen = World(), threading.Event(), []
        runner = build(world, drive_s=1.5)
        runner._hooks.on_mission_finished = lambda outcome: (seen.append(outcome), gate.wait(5.0))
        start_at(world, 0.3)
        beats = {}
        world.script.append((5.0, lambda: beats.setdefault("a", world.beats)))
        world.exit_at = 8.0
        try:
            runner.run()  # no se queda esperando al hook bloqueado
        finally:
            gate.set()
        self.assertGreater(world.beats, beats["a"])  # sigue latiendo en reposo

    def _failing_stop_runner(self, latch_first=False):
        world, external = World(), []
        runner = build(world, drive_s=1.5)
        runner._hooks.request_external_stop = lambda reason, confirmada=False: external.append((reason, confirmada)) or True
        world.script.append((1.0, lambda: setattr(world, "fail_stop", True)))  # falla solo al cerrar el tramo
        start_at(world, 0.3)
        return world, runner, external

    def test_stop_failed_calls_external_stop_and_stops_beating_and_blocks_terminar(self):
        world, runner, external = self._failing_stop_runner()
        marks = {}

        def after():
            marks["beats"] = world.beats
            world.bus.submit_command("TERMINAR", "t-x")

        world.script.append((6.0, after))
        world.exit_at = 9.0
        runner.run()
        self.assertIn(("STOP_FAILED", False), external)
        self.assertEqual(world.beats, marks["beats"])  # sin latido en reposo con el stop sin confirmar
        self.assertIn("COMMAND_REJECTED:t-x:MOTORS_NOT_CONFIRMED_STOPPED", _history(runner))
        self.assertFalse(runner.snapshot()["can_finish"])

    def test_normal_rest_keeps_beating_for_rearm(self):
        world = World()
        runner = build(world, drive_s=1.5)
        start_at(world, 0.3)
        marks = {}
        world.script.append((5.0, lambda: marks.setdefault("b", world.beats)))
        world.exit_at = 7.0
        runner.run()
        self.assertGreater(world.beats, marks["b"])

    def test_terminar_with_rest_stop_asks_supervisor_to_latch(self):
        world, external = World(), []
        runner = build(world, drive_s=1.5)
        runner._hooks.request_external_stop = lambda reason, confirmada=False: external.append((reason, confirmada)) or True
        world.script.append((0.5, lambda: world.bus.submit_stop("reposo")))
        world.script.append((2.0, lambda: world.bus.submit_command("TERMINAR", "t-9")))
        world.exit_at = 30.0
        runner.run()
        self.assertTrue(any(c is True for _, c in external), external)


class FinalApiIdsTests(unittest.TestCase):
    def _entry(self, state, reason, attempts=1):
        return {"state": state, "reason": reason, "attempts": attempts}

    def test_only_final_states(self):
        runner = build(World(), drive_s=1.0)
        cases = {"ok": ("AVAILABLE", "OK", 1), "h401": ("UNAVAILABLE", "HTTP_401", 1),
                 "inv_open": ("UNAVAILABLE", "INVALID_RESPONSE", 1), "inv_done": ("UNAVAILABLE", "INVALID_RESPONSE", 3),
                 "cancel": ("UNAVAILABLE", "CANCELLED", 0), "exit": ("UNAVAILABLE", "CANCELLED_AT_EXIT", 2),
                 "timeout": ("UNAVAILABLE", "TIMEOUT", 2), "net": ("UNAVAILABLE", "NETWORK_ERROR", 2),
                 "h429": ("UNAVAILABLE", "HTTP_429", 2), "h503": ("UNAVAILABLE", "HTTP_503", 2),
                 "pend": ("PENDING", None, 0), "retry": ("RETRYING", "TIMEOUT", 1)}
        runner._api_sent = [(k, self._entry(*v), None) for k, v in cases.items()]
        self.assertEqual(runner.final_api_ids(), {"ok", "h401", "inv_done"})
        pending = {i for i, _ in runner.pending_api_requests()}
        self.assertEqual(pending, set(cases) - {"ok", "h401", "inv_done"})


class PendingApiTests(unittest.TestCase):
    def _runner(self, world, send, **config):
        runner = build(world, drive_s=1.0, **config)
        runner._mission_id = "m1"
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request="REQ", reason=None)
        runner._hooks.send_report = send
        start_at(world, 0.2)
        return runner

    def test_pending_while_in_flight_and_empty_when_answered(self):
        world, gate, snaps = World(), threading.Event(), []
        runner = self._runner(world, lambda request: (gate.wait(5.0), _ok())[1])
        original = runner._wait

        def wait(seconds):
            time.sleep(0.005)
            original(seconds)
            if world.t >= 3.0 and not snaps:
                snaps.append(runner.pending_api_requests())
                gate.set()

        runner._wait = wait
        world.exit_at = 6.0
        runner.run()
        self.assertEqual(len(snaps[0]), 1)
        ident, request = snaps[0][0]
        self.assertEqual((ident, request), ("m1-r1-f0", "REQ"))
        deadline = time.monotonic() + 5.0
        while runner.pending_api_requests() and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(runner.pending_api_requests(), [])

    def test_invalid_response_retried_at_most_twice_more(self):
        world, calls = World(), []
        invalid = SimpleNamespace(state="UNAVAILABLE", reason="INVALID_RESPONSE", latency_ms=1.0, report=None)
        runner = self._runner(world, lambda request: calls.append(1) or invalid,
                              api_retry_s=0.02, api_retry_window_s=30.0)
        original = runner._wait
        runner._wait = lambda s: (time.sleep(0.01), original(s))[1]
        world.exit_at = 4.0
        runner.run()
        time.sleep(0.3)
        self.assertEqual(len(calls), 3)  # 1 + 2 reintentos


class CancelAtExitTests(unittest.TestCase):
    def test_retry_cancelled_at_exit_is_distinguishable(self):
        world = World()
        runner = build(world, drive_s=1.0, api_retry_s=5.0, api_retry_window_s=60.0)
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request="REQ", reason=None)
        runner._hooks.send_report = lambda request: SimpleNamespace(
            state="UNAVAILABLE", reason="TIMEOUT", latency_ms=1.0, report=None)
        start_at(world, 0.2)
        original = runner._wait
        runner._wait = lambda s: (time.sleep(0.01), original(s))[1]
        world.exit_at = 3.0
        runner.run()  # al salir cancela los reintentos
        deadline = time.monotonic() + 5.0
        while runner.api_reports_by_round().get(1, [{}])[0].get("state") != "UNAVAILABLE" \
                and time.monotonic() < deadline:
            time.sleep(0.02)
        entry = runner.api_reports_by_round()[1][0]
        self.assertEqual(entry["reason"], "CANCELLED_AT_EXIT")
        # cancelada al cerrar = no final: sigue siendo pendiente (B la guarda)
        self.assertEqual([i for i, _ in runner.pending_api_requests()], ["mision-r1-f0"])
        self.assertEqual(runner.final_api_ids(), set())


class LineAtStartTests(unittest.TestCase):
    def _run(self, gray, **config):
        world = World()
        runner = build(world, drive_s=1.5, **config)
        _with_gray(runner, gray)
        start_at(world, 0.3)
        world.exit_at = 1.0
        runner.run()
        return runner

    def test_start_rejected_without_line(self):
        runner = self._run((900, 900, 900))
        self.assertIn("START_REJECTED:inicio-1:NO_LINE_UNDER_ROBOT", _history(runner))
        self.assertNotIn("START_ACCEPTED:inicio-1", _history(runner))

    def test_start_accepted_with_line_in_any_channel(self):
        runner = self._run((900, 100, 900))
        self.assertIn("START_ACCEPTED:inicio-1", _history(runner))

    def test_option_disables_the_check(self):
        runner = self._run((900, 900, 900), require_line_at_start=False)
        self.assertIn("START_ACCEPTED:inicio-1", _history(runner))

    def test_no_grayscale_hook_no_check(self):
        world = World()
        runner = build(world, drive_s=1.5)
        start_at(world, 0.3)
        world.exit_at = 1.0
        runner.run()
        self.assertIn("START_ACCEPTED:inicio-1", _history(runner))

    def test_voice_phrase(self):
        self.assertEqual(voice_event_for("START_REJECTED:x:NO_LINE_UNDER_ROBOT"), "NO_ARRANCO_LINEA")

    def test_resume_checks_the_line_before_releasing_the_pause(self):
        world = World()
        runner = build(world, drive_s=3.0, link_resume_max=2)
        _with_gray(runner, (900, 900, 900))
        runner._release_pause = lambda source, intent_id: self.fail("no debe liberar la pausa sin línea")
        request = SimpleNamespace(intent_id="reanudar-1", received_monotonic=1.0)
        self.assertFalse(runner._try_link_resume(request, 0.0, True))
        self.assertIn("START_REJECTED:reanudar-1:NO_LINE_UNDER_ROBOT", _history(runner))


class LineMarkAndResumeTests(unittest.TestCase):
    def test_mark_counts_as_on_the_tape(self):
        runner = build(World(), drive_s=1.5)
        runner._hooks.read_grayscale = lambda: (1, 2, 3)

        class P:
            def classify_gray(self, gray):
                return ("FLOOR", "MARK", "FLOOR")

        runner._policy_factory = lambda: P()
        self.assertTrue(runner._line_under_robot())

    def test_unclassifiable_is_allowed(self):
        runner = build(World(), drive_s=1.5)
        runner._hooks.read_grayscale = lambda: (1, 2, 3)

        class P:
            def classify_gray(self, gray):
                return None

        runner._policy_factory = lambda: P()
        self.assertTrue(runner._line_under_robot())

    def test_resume_accepts_if_last_driving_reading_saw_line_but_start_does_not(self):
        runner = build(World(), drive_s=1.5)
        _with_gray(runner, (900, 900, 900))
        runner._last_gray_seen_line = True
        self.assertTrue(runner._line_under_robot(resume=True))
        self.assertFalse(runner._line_under_robot())

    def test_note_gray_seen_tracks_classification(self):
        runner = build(World(), drive_s=1.5)
        runner._note_gray_seen(FakePolicy(), (900, 900, 900))
        self.assertFalse(runner._last_gray_seen_line)
        runner._note_gray_seen(FakePolicy(), (100, 900, 900))
        self.assertTrue(runner._last_gray_seen_line)


class SteeringResendTests(unittest.TestCase):
    def test_steering_is_resent_while_driving_even_if_unchanged(self):
        world = World()
        runner = build(world, drive_s=2.0)
        start_at(world, 0.3)
        world.exit_at = 4.0
        runner.run()
        steers = [e for e in world.events if e[0] == "steer"]
        self.assertGreater(len(steers), 3)


class PhotoRetryTests(unittest.TestCase):
    @staticmethod
    def _classify(path):
        return SimpleNamespace(decision="OK", confidence=0.95, latency_ms=1.0, reason="CONFIDENT",
                               category="sin_residuo", can_report_ok=True)

    def test_capture_retried_once(self):
        calls = []

        def capture():
            calls.append(1)
            return None if len(calls) == 1 else Path("foto.jpg")

        result = inspect_station(capture=capture, classify=self._classify, photos=1, station_id="B1", wait=lambda s: None)
        self.assertEqual(len(calls), 2)
        self.assertEqual(result.decision, "OK")

    def test_capture_failing_twice_is_a_failure_not_a_third_try(self):
        calls = []

        def capture():
            calls.append(1)
            raise OSError("camara")

        result = inspect_station(capture=capture, classify=self._classify, photos=1, station_id="B1", wait=lambda s: None)
        self.assertEqual(len(calls), 2)
        self.assertNotEqual(result.decision, "OK")


if __name__ == "__main__":
    unittest.main()
