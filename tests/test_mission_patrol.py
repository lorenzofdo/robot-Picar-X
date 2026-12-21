"""Patrulla de varias bahías en MissionRunner; sin robot, red ni cámara."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace
import unittest

from robotica.autonomy import DriveCommand, MotionState
from robotica.patrol import PatrolConfig
from robotica.mission_runner import MissionConfig
from robotica.stop_arbiter import StopSource
from robotica.telemetry import ApiReportState

from test_mission_runner import INCIDENT, FakeResult, World, build, confirm_at, start_at

CRUISE = DriveCommand(0.3, 0.0, MotionState.CRUISE, "FOLLOWING")
STATION = DriveCommand(0.0, 0.0, MotionState.STATION, "STATION_MARK")
BLOCKED = DriveCommand(0.0, 0.0, MotionState.BLOCKED, "LINE_LOST")
CLEAN = lambda path: FakeResult("OK", 0.93, 41.0, "CONFIDENT")  # noqa: E731


class StationPolicy:
    """Avanza ``steps`` ciclos y devuelve STATION; registra la compuerta de salida."""

    def __init__(self, steps: int, gap: list, on_step=None, end=STATION) -> None:
        self.steps, self.gap, self.on_step, self.end = steps, gap, on_step, end
        self.count = 0

    def leave_station(self, min_gap_s: float, clear_s: float = 0.3) -> None:
        self.gap.append(min_gap_s)

    def step(self, distance, elapsed, gray=None) -> DriveCommand:
        self.count += 1
        if self.on_step is not None:
            self.on_step(self)
        return self.end if self.count >= self.steps else CRUISE


class Rig:
    """Runner de patrulla con política escrita y registro de lo ocurrido."""

    def __init__(self, *, bays=3, steps=4, incident_at=(), drive_s=5.0, on_step=None, hooks=None,
                 world=None, rounds=1, end=STATION, **patrol_kw) -> None:
        self.world = world or World()
        self.policies: list[StationPolicy] = []
        self.created_at: list[float] = []
        self.gaps: list = []
        self.ids: list[str] = []
        self.captures = 0
        patrol_kw.setdefault("resume_delay_s", 0.0)  # las pruebas antiguas no esperan la pausa
        self.incident_ids = {f"BAHIA-{n}" for n in incident_at}
        self.on_step = on_step
        self.steps, self.end = steps, end
        self.runner = build(
            self.world, drive_s=drive_s, require_station=True, rounds=rounds, classify=self._classify,
            capture=self._capture, patrol=PatrolConfig(bays, **patrol_kw))
        self.runner._policy_factory = self._factory
        self.runner._hooks.station_photos = 3
        self.runner._hooks.prepare_report = self._prepare
        for name, value in (hooks or {}).items():
            setattr(self.runner._hooks, name, value)

    def _factory(self) -> StationPolicy:
        self.created_at.append(self.world.t)
        gap: list = []
        self.gaps.append(gap)
        policy = StationPolicy(self.steps, gap, self.on_step, self.end)
        self.policies.append(policy)
        return policy

    def _capture(self):
        self.captures += 1
        return "foto.jpg"

    def _classify(self, path):
        return INCIDENT(path) if self.runner._station_id_override in self.incident_ids else CLEAN(path)

    def _prepare(self, photo, **kwargs):
        if "photo_index" not in kwargs:
            self.ids.append(kwargs["station_id"])
        return None

    def run(self, exit_at=60.0, start=0.2) -> str:
        start_at(self.world, start)
        self.world.exit_at = exit_at
        return self.runner.run()

    def forwards(self) -> int:
        return sum(1 for e in self.world.events if e[0] == "forward")


class PatrolRunTests(unittest.TestCase):
    def test_three_bays_are_inspected_in_order_and_patrol_completes(self):
        rig = Rig(bays=3)
        self.assertEqual(rig.run(), "ROUTE_COMPLETED")
        self.assertEqual(rig.ids, ["BAHIA-1", "BAHIA-2", "BAHIA-3"])
        snap = rig.world.bus.latest()
        self.assertEqual(snap["patrulla"]["estado"], "COMPLETA")
        self.assertEqual(snap["patrulla"]["bahias_revisadas"], 3)
        self.assertEqual(snap["final_state"], "BAHIA_LIMPIA")
        self.assertEqual(rig.world.armed_calls, [True, False] * 3)
        self.assertEqual(rig.gaps, [[], [2.0], [2.0]])  # compuerta solo tras una bahía
        self.assertEqual(rig.captures, 9)
        self.assertIsNone(snap["patrulla"]["bahia_actual"])

    def test_state_between_bays_stays_running_without_final_state(self):
        seen = []

        def probe(policy):
            if policy.count == 1:
                snap = rig.runner.snapshot()
                seen.append((snap["mission_phase"], snap["final_state"], snap["patrulla"]["bahia_actual"],
                             snap["patrulla"]["bahias_revisadas"], rig.runner._live.drive_ended))

        rig = Rig(bays=3, on_step=probe)
        rig.run()
        self.assertEqual(seen, [("ACTIVE", None, 1, 0, None), ("ACTIVE", None, 2, 1, None),
                                ("ACTIVE", None, 3, 2, None)])

    def test_arbiter_stop_in_leg_two_ends_without_more_driving(self):
        forwards_at_stop = []

        def stop_in_leg_two(policy):
            if len(rig.policies) == 2 and policy.count == 2:
                forwards_at_stop.append(rig.forwards())
                rig.world.bus.submit_stop("p1")

        rig = Rig(bays=3, on_step=stop_in_leg_two)
        outcome = rig.run(exit_at=30.0)
        snap = rig.world.bus.latest()
        self.assertEqual(outcome, "STOPPED:PANEL")
        self.assertEqual(len(rig.policies), 2)
        self.assertEqual(rig.forwards(), forwards_at_stop[0])
        self.assertEqual((snap["patrulla"]["estado"], snap["patrulla"]["motivo"]),
                         ("INTERRUMPIDA", "STOPPED:PANEL"))
        self.assertEqual(snap["patrulla"]["bahias_revisadas"], 1)
        self.assertEqual(rig.world.armed_calls, [True, False, True, False])
        self.assertEqual(snap["mission_phase"], "SAFE_STOPPED")

    def test_stop_during_inspection_keeps_bay_and_never_rearms(self):
        def classify(path):
            if rig.runner._station_id_override == "BAHIA-2" and not rig.world.arbiter():
                rig.world.bus.submit_stop("p1")
            return CLEAN(path)

        rig = Rig(bays=3)
        rig.runner._hooks.classify = classify
        outcome = rig.run(exit_at=30.0)
        snap = rig.world.bus.latest()
        self.assertEqual(outcome, "STOPPED:PANEL")
        self.assertEqual(len(rig.policies), 2)
        self.assertEqual(snap["patrulla"]["bahias_revisadas"], 2)
        self.assertEqual(snap["patrulla"]["estado"], "INTERRUMPIDA")
        self.assertEqual(rig.world.armed_calls, [True, False] * 2)

    def test_latched_arbiter_blocks_the_leg_before_arming(self):
        rig = Rig(bays=2)
        rig.world.bus.heartbeat()
        rig.world.arbiter.request(StopSource.PANEL, "TEST")
        outcome = rig.runner._patrol_leg(rig.runner._config.patrol, first=False)
        self.assertEqual(outcome, "STOPPED:PANEL")
        self.assertEqual(rig.world.armed_calls, [])
        self.assertEqual(rig.world.events, [])
        self.assertEqual(rig.policies, [])

    def test_line_lost_is_mission_stop_and_interrupts(self):
        rig = Rig(bays=2, end=BLOCKED)
        self.assertEqual(rig.run(exit_at=20.0), "STOPPED:MISSION")
        patrol = rig.world.bus.latest()["patrulla"]
        self.assertEqual((patrol["estado"], patrol["bahias_revisadas"]), ("INTERRUMPIDA", 0))

    def test_leg_limit_is_station_not_reached(self):
        rig = Rig(bays=2, steps=10_000, drive_s=1.0)
        self.assertEqual(rig.run(exit_at=20.0), "STOPPED:MISSION")
        snap = rig.world.bus.latest()
        self.assertEqual(snap["stop_reason"], "STATION_NOT_REACHED")
        self.assertEqual(snap["patrulla"]["bahias_revisadas"], 0)

    def test_total_time_limit_requests_mission_stop(self):
        rig = Rig(bays=2, steps=10_000, drive_s=60.0, max_total_s=30.0)
        self.assertEqual(rig.run(exit_at=100.0), "STOPPED:MISSION")
        snap = rig.world.bus.latest()
        self.assertEqual(snap["stop_reason"], "PATROL_TIME_EXCEEDED")
        self.assertEqual(snap["patrulla"]["estado"], "INTERRUMPIDA")
        self.assertGreaterEqual(rig.world.t, 30.0)


class PatrolIncidentTests(unittest.TestCase):
    def test_incident_in_bay_two_continues_and_final_state_only_at_end(self):
        finals = []
        rig = Rig(bays=3, incident_at=(2,), on_step=lambda p: finals.append(rig.runner.snapshot()["final_state"]))
        rig.world.script.append((30.0, lambda: rig.world.replies.append(rig.world.bus.post_ack(rig.world.t))))
        rig.world.replies = []
        self.assertEqual(rig.run(exit_at=40.0), "ROUTE_COMPLETED")
        self.assertEqual(rig.ids, ["BAHIA-1", "BAHIA-2", "BAHIA-3"])
        self.assertEqual(set(finals), {None})
        snap = rig.world.bus.latest()
        self.assertEqual(snap["patrulla"]["incidencias"], 1)
        self.assertEqual(snap["patrulla"]["bahias"][1]["decision"], "INCIDENCIA")
        self.assertEqual(snap["final_state"], "INCIDENCIA_REVISADA")  # tras la A del panel
        self.assertEqual([(r.accepted, r.reason) for r in rig.world.replies], [(True, "ACK_QUEUED")])
        self.assertIsNotNone(snap["incident_ack_at"])

    def test_open_incident_is_published_when_patrol_ends(self):
        rig = Rig(bays=2, incident_at=(1,))
        rig.run(exit_at=20.0)
        snap = rig.world.bus.latest()
        self.assertEqual((snap["final_state"], snap["waiting_incident_ack"]), ("INCIDENCIA_ABIERTA", True))

    def test_wait_ack_blocks_next_leg_until_ack(self):
        rig = Rig(bays=2, incident_at=(1,), wait_ack_on_incident=True)
        rig.world.script.append((12.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        rig.world.script.append((13.0, lambda: rig.world.bus.submit_start("inicio-2")))
        self.assertEqual(rig.run(exit_at=40.0), "ROUTE_COMPLETED")
        self.assertGreaterEqual(rig.created_at[1], 13.0)
        self.assertEqual(rig.world.bus.latest()["final_state"], "INCIDENCIA_REVISADA")

    def test_wait_ack_stop_interrupts_the_wait(self):
        rig = Rig(bays=2, incident_at=(1,), wait_ack_on_incident=True)
        rig.world.script.append((12.0, lambda: rig.world.bus.submit_stop("p1")))
        self.assertEqual(rig.run(exit_at=40.0), "STOPPED:PANEL")
        self.assertEqual(len(rig.policies), 1)
        self.assertEqual(rig.world.bus.latest()["patrulla"]["estado"], "INTERRUMPIDA")


class PatrolResumeConsentTests(unittest.TestCase):
    """ALTO-1: tras el ack no se reanuda sin un INICIO nuevo del panel."""

    def _rig(self, **kw):
        return Rig(bays=2, incident_at=(1,), wait_ack_on_incident=True, **kw)

    def test_ack_alone_does_not_resume(self):
        rig = self._rig()
        rig.world.script.append((12.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        outcome = rig.run(exit_at=30.0)
        self.assertEqual(len(rig.policies), 1)
        self.assertEqual(rig.world.armed_calls, [True, False])
        self.assertNotEqual(outcome, "ROUTE_COMPLETED")
        self.assertEqual(rig.world.bus.latest()["patrulla"]["estado"], "INTERRUMPIDA")

    def test_label_is_visible_while_waiting_for_start(self):
        rig = self._rig()
        seen = []
        rig.world.script.append((12.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        rig.world.script.append((20.0, lambda: seen.append(rig.runner.snapshot()["phase_label"])))
        rig.run(exit_at=25.0)
        self.assertEqual(seen, ["ESPERANDO INICIO PARA SEGUIR"])

    def test_start_after_ack_resumes_but_start_before_ack_is_stale(self):
        rig = self._rig()
        rig.world.script.append((11.0, lambda: rig.world.bus.submit_start("viejo-1")))
        rig.world.script.append((12.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        rig.world.script.append((18.0, lambda: rig.world.bus.submit_start("nuevo-1")))
        self.assertEqual(rig.run(exit_at=45.0), "ROUTE_COMPLETED")
        self.assertGreaterEqual(rig.created_at[1], 18.0)
        self.assertEqual(rig.world.bus.latest()["final_state"], "INCIDENCIA_REVISADA")

    def test_start_is_not_accepted_when_supervisor_is_not_ready(self):
        ready = [True]
        rig = self._rig(hooks={"supervisor_ready": lambda: (ready[0], "OK")})
        rig.world.script.append((12.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        rig.world.script.append((13.0, lambda: ready.__setitem__(0, False)))
        rig.world.script.append((14.0, lambda: rig.world.bus.submit_start("nuevo-1")))
        self.assertEqual(rig.run(exit_at=30.0), "STOPPED:SUPERVISOR")
        self.assertEqual(len(rig.policies), 1)

    def test_stop_while_waiting_for_start_interrupts(self):
        rig = self._rig()
        rig.world.script.append((12.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        rig.world.script.append((15.0, lambda: rig.world.bus.submit_stop("p1")))
        self.assertEqual(rig.run(exit_at=30.0), "STOPPED:PANEL")
        self.assertEqual(len(rig.policies), 1)


class PatrolLinkWatchTests(unittest.TestCase):
    """ALTO-2: enlace y supervisor vigilados también con el robot parado entre bahías."""

    def _assert_interrupted(self, rig, outcome, source):
        snap = rig.world.bus.latest()
        self.assertEqual(outcome, f"STOPPED:{source}")
        self.assertEqual(len(rig.policies), 1)
        self.assertEqual(rig.world.armed_calls, [True, False])
        self.assertEqual((snap["patrulla"]["estado"], snap["mission_phase"]), ("INTERRUMPIDA", "SAFE_STOPPED"))
        self.assertEqual(snap["stop_source"], source)

    def test_link_lost_during_ack_wait_that_recovers_still_stops(self):
        rig = Rig(bays=2, incident_at=(1,), wait_ack_on_incident=True)
        script = rig.world.script
        script.append((12.0, lambda: setattr(rig.world, "heartbeat", False)))
        script.append((14.0, lambda: setattr(rig.world, "heartbeat", True)))
        script.append((15.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        script.append((16.0, lambda: rig.world.bus.submit_start("nuevo-1")))
        self._assert_interrupted(rig, rig.run(exit_at=40.0), "LINK_LOST")

    def test_link_lost_during_inspection_that_recovers_still_stops(self):
        rig = Rig(bays=2)

        def classify(path):
            if rig.runner._station_id_override == "BAHIA-1" and rig.world.heartbeat:
                rig.world.heartbeat = False
                rig.world.t += 2.0  # inspección larga sin latidos
                rig.world.script.append((rig.world.t + 0.5, lambda: setattr(rig.world, "heartbeat", True)))
            return CLEAN(path)

        rig.runner._hooks.classify = classify
        self._assert_interrupted(rig, rig.run(exit_at=40.0), "LINK_LOST")

    def test_link_lost_during_api_wait_that_recovers_still_stops(self):
        rig = Rig(bays=2)
        report = SimpleNamespace(observacion="x", riesgo="bajo", recomendacion="y")

        def send(request):
            rig.world.t += 2.0  # sin latidos durante el envío
            time.sleep(0.5)  # el bucle de espera sondea al menos una vez
            return SimpleNamespace(state="AVAILABLE", reason="OK", latency_ms=5.0, report=report)

        rig.runner._hooks.send_report = send
        rig.runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request="r", reason=None)
        self._assert_interrupted(rig, rig.run(exit_at=40.0), "LINK_LOST")

    def test_supervisor_lost_during_countdown_stops_even_if_it_returns(self):
        ready = [True]
        rig = Rig(bays=2, resume_delay_s=3.0, hooks={"supervisor_ready": lambda: (ready[0], "OK")})
        original = rig.runner._hooks.log

        def log(text):
            original(text)
            if text == "REANUDA EN 3 s":
                ready[0] = False
                rig.world.script.append((rig.world.t + 0.15, lambda: ready.__setitem__(0, True)))

        rig.runner._hooks.log = log
        self._assert_interrupted(rig, rig.run(exit_at=40.0), "SUPERVISOR")


class PatrolPauseTests(unittest.TestCase):
    """MEDIO-2: pausa configurable con cuenta atrás antes de reanudar."""

    def test_countdown_delays_next_leg_and_labels_it(self):
        rig = Rig(bays=2, resume_delay_s=3.0)
        marks = []
        original = rig.runner._hooks.log

        def log(text):
            original(text)
            if text.startswith("REANUDA EN"):
                marks.append((rig.world.t, text, rig.runner.snapshot()["phase_label"]))

        rig.runner._hooks.log = log
        self.assertEqual(rig.run(exit_at=60.0), "ROUTE_COMPLETED")
        self.assertEqual([m[1] for m in marks], ["REANUDA EN 3 s", "REANUDA EN 2 s", "REANUDA EN 1 s"])
        self.assertTrue(all(m[1] == m[2] for m in marks))
        self.assertGreaterEqual(rig.created_at[1] - marks[0][0], 2.9)

    def test_stop_cancels_the_countdown(self):
        rig = Rig(bays=3, resume_delay_s=3.0)
        original = rig.runner._hooks.log

        def log(text):
            original(text)
            if text == "REANUDA EN 2 s":
                rig.world.bus.submit_stop("p1")

        rig.runner._hooks.log = log
        self.assertEqual(rig.run(exit_at=60.0), "STOPPED:PANEL")
        self.assertEqual(len(rig.policies), 1)
        self.assertEqual(rig.world.armed_calls, [True, False])
        self.assertEqual(rig.world.bus.latest()["patrulla"]["estado"], "INTERRUMPIDA")

    def test_no_countdown_after_the_last_bay_or_with_zero_delay(self):
        for bays, delay in ((1, 3.0), (2, 0.0)):
            rig = Rig(bays=bays, resume_delay_s=delay)
            rig.run(exit_at=30.0)
            self.assertFalse([m for m in rig.runner.logs if m.startswith("REANUDA")])

    def test_resume_delay_is_validated_and_has_default(self):
        self.assertEqual(PatrolConfig(2).resume_delay_s, 3.0)
        for bad in (-0.1, 30.1, float("nan"), "3", True, None):
            with self.assertRaises(ValueError):
                PatrolConfig(2, resume_delay_s=bad)
        PatrolConfig(2, resume_delay_s=0)
        PatrolConfig(2, resume_delay_s=30)


class PatrolAckPerBayTests(unittest.TestCase):
    """MEDIO-1: REVISADA solo si todas las bahías con incidencia están reconocidas."""

    def test_ack_bay_one_then_stop_waiting_bay_two_leaves_open(self):
        rig = Rig(bays=2, incident_at=(1, 2), wait_ack_on_incident=True)
        script = rig.world.script
        script.append((12.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        script.append((14.0, lambda: rig.world.bus.submit_start("nuevo-1")))
        script.append((40.0, lambda: rig.world.bus.submit_stop("p1")))
        self.assertEqual(rig.run(exit_at=60.0), "STOPPED:PANEL")
        snap = rig.world.bus.latest()
        self.assertEqual(snap["patrulla"]["bahias_revisadas"], 2)
        self.assertEqual(snap["final_state"], "INCIDENCIA_ABIERTA")

    def test_all_incident_bays_acked_ends_reviewed(self):
        rig = Rig(bays=2, incident_at=(1, 2), wait_ack_on_incident=True)
        script = rig.world.script
        script.append((12.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        script.append((14.0, lambda: rig.world.bus.submit_start("nuevo-1")))
        script.append((30.0, lambda: rig.world.bus.post_ack(rig.world.t)))
        self.assertEqual(rig.run(exit_at=60.0), "ROUTE_COMPLETED")
        self.assertEqual(rig.world.bus.latest()["final_state"], "INCIDENCIA_REVISADA")


class PatrolApiIdTests(unittest.TestCase):
    """BAJO: un informe tardío de una bahía no pisa el estado de la siguiente."""

    def test_late_report_of_previous_bay_does_not_overwrite_current(self):
        runner = Rig(bays=2).runner
        gate = threading.Event()
        runner._hooks.send_report = lambda request: gate.wait(2.0) and None
        runner._start_api_report("req1", None)
        first = runner._api_gen
        runner._start_api_report("req2", None)
        runner._set_api(ApiReportState.AVAILABLE, {"observacion": "viejo"}, first)
        self.assertEqual(runner.snapshot()["api_state"], "PENDING")
        gate.set()
        runner._api_cancel.set()
        for thread in runner._api_threads:
            thread.join(timeout=3.0)

    def test_await_api_report_keeps_publishing(self):
        runner = Rig(bays=2).runner
        published = []
        runner._bus.publish = published.append
        release = threading.Event()
        runner._api_thread = threading.Thread(target=lambda: release.wait(2.0), daemon=True)
        runner._api_thread.start()
        threading.Timer(0.5, release.set).start()
        runner._await_api_report()
        self.assertGreaterEqual(len(published), 1)


class PatrolStageTests(unittest.TestCase):
    def test_snapshot_exposes_stage_for_the_panel(self):
        rig = Rig(bays=2)
        stages = []
        rig.on_step = lambda p: stages.append(rig.runner.snapshot()["patrulla"]["tramo"]) if p.count == 1 else None
        rig.run()
        self.assertEqual(stages, ["TRAYECTO", "TRAYECTO"])


class PatrolExitAndRoundsTests(unittest.TestCase):
    def test_return_to_exit_adds_leg_without_inspection(self):
        rig = Rig(bays=2, return_to_exit=True)
        self.assertEqual(rig.run(), "ROUTE_COMPLETED")
        self.assertEqual(len(rig.policies), 3)
        self.assertEqual(rig.captures, 6)
        self.assertEqual(rig.ids, ["BAHIA-1", "BAHIA-2"])
        patrol = rig.world.bus.latest()["patrulla"]
        self.assertTrue(patrol["salida_alcanzada"])
        self.assertEqual(patrol["estado"], "COMPLETA")

    def test_exit_leg_failure_interrupts(self):
        rig = Rig(bays=1, return_to_exit=True, drive_s=1.0)
        rig.steps = 4

        def slow_exit(policy):
            if len(rig.policies) == 2:
                policy.steps = 10_000

        rig.on_step = slow_exit
        self.assertEqual(rig.run(exit_at=30.0), "STOPPED:MISSION")
        patrol = rig.world.bus.latest()["patrulla"]
        self.assertEqual((patrol["estado"], patrol["salida_alcanzada"]), ("INTERRUMPIDA", False))

    def test_two_rounds_with_patrol(self):
        reports = []
        rig = Rig(bays=2, rounds=2)
        rig.runner._on_round_end = lambda k, o, snap: reports.append((k, o, snap))
        start_at(rig.world, 20.0, "inicio-2")
        confirm_at(rig.world, rig.runner, 19.0)
        self.assertEqual(rig.run(exit_at=45.0), "ROUTE_COMPLETED")
        self.assertEqual(rig.world.armed_calls, [True, False] * 4)
        self.assertEqual(rig.ids, ["BAHIA-1", "BAHIA-2"] * 2)
        self.assertEqual(reports[0][2]["patrulla"]["bahias_revisadas"], 2)
        self.assertEqual(rig.world.bus.latest()["patrulla"]["bahias_revisadas"], 2)


class PatrolApiAndConfigTests(unittest.TestCase):
    def test_api_report_is_awaited_between_bays(self):
        sends: list = []
        before_leg: list[int] = []
        report = SimpleNamespace(observacion="x", riesgo="bajo", recomendacion="y")

        def send(request):
            sends.append(request)
            return SimpleNamespace(state="AVAILABLE", reason="OK", latency_ms=5.0, report=report)

        rig = Rig(bays=3, hooks={"send_report": send})
        rig.runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request="req", reason=None)
        rig.on_step = lambda p: before_leg.append(len(sends)) if p.count == 1 else None
        self.assertEqual(rig.run(), "ROUTE_COMPLETED")
        self.assertEqual(before_leg, [0, 3, 6])
        self.assertEqual(len(sends), 9)

    def test_snapshot_has_no_patrol_without_patrol(self):
        world = World()
        runner = build(world, drive_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 4.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        self.assertIsNone(world.bus.latest()["patrulla"])
        self.assertEqual(world.armed_calls, [True, False])

    def test_config_requires_station_and_no_obstacle_station(self):
        patrol = PatrolConfig(2)
        with self.assertRaises(ValueError):
            MissionConfig(drive_s=5, patrol=patrol)
        with self.assertRaises(ValueError):
            MissionConfig(drive_s=5, patrol=patrol, require_station=True, station_by_obstacle_s=5.0)
        with self.assertRaises(ValueError):
            MissionConfig(drive_s=5, patrol="2", require_station=True)
        self.assertIs(MissionConfig(drive_s=5, patrol=patrol, require_station=True).patrol, patrol)


if __name__ == "__main__":
    unittest.main()
