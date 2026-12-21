"""Examen con varias vistas: poses, seguridad (vuelta a la base, parada, compuerta, plazo), API y bahía."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
import threading
import time
import unittest
from unittest import mock

from robotica import mission_exam, mission_views
from robotica.stop_arbiter import StopSource
from test_mission_h4plus import command_at, events_of, forward_count
from test_mission_runner import ApiRetryTests, FakeResult, World, build, start_at

BASE = (0.0, -30.0)
POSES = ["FRENTE", "IZQUIERDA", "DERECHA", "ARRIBA", "ABAJO"]


class FakeServo:
    """Servo de cámara de prueba: anota cada orden con el nº de avances que llevaba el robot."""

    def __init__(self, world=None, on_move=None, fail_after_base=False):
        self.pan, self.tilt = BASE
        self.last_pan_deg, self.last_tilt_deg = self.pan, self.tilt
        self.world, self.on_move, self.moves = world, on_move, []
        self.fail_after_base = fail_after_base
        self.moved_away = False

    def _record(self, axis, deg):
        if self.fail_after_base and self.moved_away:
            raise OSError("i2c")
        self.moves.append((axis, deg, forward_count(self.world) if self.world else None))
        if self.on_move:
            self.on_move(axis, deg)

    def set_pan(self, deg):
        self._record("pan", deg)
        self.pan = self.last_pan_deg = deg
        self.moved_away = self.moved_away or deg != BASE[0]

    def set_tilt(self, deg):
        self._record("tilt", deg)
        self.tilt = self.last_tilt_deg = deg
        self.moved_away = self.moved_away or deg != BASE[1]


@dataclass
class Result(FakeResult):
    floor_reference: dict | None = None


def pose_of(path):
    return Path(path).stem


def make(world, *, servo=None, classify=None, classify_model=None, mode="VARIAS", capture=None, **config):
    servo = servo or FakeServo(world)
    config.setdefault("drive_s", 5.0)
    runner = build(world, capture=capture or (lambda: Path(f"/f/{servo.pan:g}_{servo.tilt:g}.jpg")),
                   classify=classify, **config)
    hooks = runner._hooks
    hooks.camera_servo, hooks.camera_base, hooks.classify_model = servo, BASE, classify_model
    if mode == "VARIAS":
        command_at(world, 0.05, "VISTAS_VARIAS", "modo-1")
    return runner, servo


def run_manual(world, runner, at=0.3, exit_at=3.0, driving=False):
    if driving:  # el examen empieza con un tramo en marcha (los cortes por parada/pausa/enlace solo valen así)
        runner._live.drive_started, runner._live.drive_ended = 0.5, None
    command_at(world, at, "EXAMINAR", "e1")
    world.exit_at = exit_at
    runner.run()


class ViewsTestCase(unittest.TestCase):
    def setUp(self):
        patcher = mock.patch.object(mission_views, "VIEW_SETTLE_S", 0.0)
        patcher.start()
        self.addCleanup(patcher.stop)


class ModeAndCommandTests(ViewsTestCase):
    def test_default_mode_is_frente_and_snapshot_shape(self):
        world = World()
        runner, _ = make(world, mode="FRENTE")
        self.assertEqual(runner.views_mode_snapshot(),
                         {"available": True, "mode": "FRENTE", "poses": POSES})
        self.assertEqual(runner.snapshot()["views_mode"], runner.views_mode_snapshot())

    def test_not_available_without_servo_and_commands_are_rejected(self):
        world = World()
        runner = build(world, drive_s=5.0)
        command_at(world, 0.1, "VISTAS_VARIAS", "v1")
        world.exit_at = 0.5
        runner.run()
        self.assertEqual(runner.snapshot()["views_mode"],
                         {"available": False, "mode": "FRENTE", "poses": POSES})
        self.assertIn("COMMAND_REJECTED:v1:VIEWS_UNAVAILABLE", events_of(runner))

    def test_commands_switch_mode_in_idle_and_emit_event(self):
        world = World()
        runner, _ = make(world, mode="FRENTE")
        command_at(world, 0.1, "VISTAS_VARIAS", "v1")
        command_at(world, 0.3, "VISTAS_FRENTE", "v2")
        seen = {}
        world.script.append((0.2, lambda: seen.update(mid=runner.views_mode_snapshot()["mode"])))
        world.exit_at = 0.6
        runner.run()
        self.assertEqual(seen["mid"], "VARIAS")
        self.assertEqual(runner.views_mode_snapshot()["mode"], "FRENTE")
        self.assertIn("COMMAND_ACCEPTED:VISTAS_VARIAS:v1", events_of(runner))
        self.assertIn("COMMAND_ACCEPTED:VISTAS_FRENTE:v2", events_of(runner))

    def test_stale_mode_command_is_rejected(self):
        world = World()
        runner, _ = make(world, mode="FRENTE")
        world.bus.submit_command("VISTAS_VARIAS", "vieja")
        world.t = 10.0  # la orden queda con más de 3 s
        world.exit_at = 10.5
        runner.run()
        self.assertIn("COMMAND_REJECTED:vieja:STALE", events_of(runner))
        self.assertEqual(runner.views_mode_snapshot()["mode"], "FRENTE")

    def test_mode_in_frente_makes_single_photo_exam_with_empty_views_and_no_servo_move(self):
        world = World()
        runner, servo = make(world, mode="FRENTE")
        run_manual(world, runner)
        exams = runner.exams_snapshot()
        self.assertEqual(len(exams), 1)
        self.assertEqual(exams[0]["views"], [])
        self.assertEqual(servo.moves, [])


class SweepTests(ViewsTestCase):
    def test_five_views_in_order_with_left_negative_pan_and_camera_back_at_base(self):
        world = World()
        runner, servo = make(world)
        run_manual(world, runner)
        exam = runner.exams_snapshot()[0]
        self.assertEqual([v["pose"] for v in exam["views"]], POSES)
        by_pose = {v["pose"]: (v["pan_deg"], v["tilt_deg"]) for v in exam["views"]}
        self.assertEqual(by_pose, {"FRENTE": (0.0, -30.0), "IZQUIERDA": (-30.0, -30.0), "DERECHA": (30.0, -30.0),
                                   "ARRIBA": (0.0, -5.0), "ABAJO": (0.0, -35.0)})
        self.assertEqual((servo.pan, servo.tilt), BASE)
        self.assertEqual(servo.moves[-2:][0][:2], ("pan", BASE[0]))
        self.assertEqual(exam["photo"], exam["views"][0]["photo"])
        self.assertEqual(exam["photo"], "0_-30.jpg")
        self.assertEqual(exam["views"][1]["photo"], "-30_-30.jpg")
        self.assertEqual(set(exam["views"][0]), {"pose", "pan_deg", "tilt_deg", "photo", "local", "api", "floor_reference",
                                                   "internet_at_capture"})
        self.assertIn(exam["views"][0]["internet_at_capture"], ("OK", "SIN_INTERNET", "SIN_API", "DESCONOCIDO"))
        self.assertEqual(exam["api"]["state"], "DISABLED")

    def test_aggregate_is_incidencia_with_most_suspicious_view(self):
        def classify(path):
            name = pose_of(path)
            if name == "-30_-30":
                return Result("INCIDENCIA", 0.7, 5.0, "R1", "plastico")
            if name == "0_-5":
                return Result("INCIDENCIA", 0.9, 5.0, "R2", "metal")
            return Result("OK", 0.95, 5.0, "CONFIDENT", "sin_residuo")

        world = World()
        runner, _ = make(world, classify=classify)
        run_manual(world, runner)
        local = runner.exams_snapshot()[0]["local"]
        self.assertEqual((local["decision"], local["category"], local["confidence"]), ("INCIDENCIA", "metal", 0.9))
        self.assertTrue(local["reason"].startswith("VISTA:ARRIBA:"))

    def test_all_ok_aggregates_ok(self):
        world = World()
        runner, _ = make(world)
        run_manual(world, runner)
        local = runner.exams_snapshot()[0]["local"]
        self.assertEqual(local["decision"], "OK")
        self.assertTrue(local["reason"].startswith("VISTA:FRENTE:"))

    def test_failing_view_becomes_view_error_and_the_rest_continue(self):
        def classify(path):
            if pose_of(path) == "30_-30":
                raise RuntimeError("modelo roto")
            return Result("OK", 0.95, 5.0, "CONFIDENT", "sin_residuo")

        world = World()
        runner, _ = make(world, classify=classify)
        run_manual(world, runner)
        views = {v["pose"]: v for v in runner.exams_snapshot()[0]["views"]}
        self.assertEqual(len(views), 5)
        self.assertEqual(views["DERECHA"]["local"]["decision"], "INCIDENCIA")
        self.assertEqual(views["DERECHA"]["local"]["reason"], "VIEW_ERROR:RuntimeError")
        self.assertEqual(views["ABAJO"]["local"]["decision"], "OK")

    def test_servo_failure_aborts_the_sweep_and_goes_straight_back_to_base(self):
        servo = FakeServo()

        def on_move(axis, deg):
            if axis == "pan" and deg == 30.0:
                raise OSError("i2c")

        servo.on_move = on_move
        world = World()
        runner, _ = make(world, servo=servo)
        run_manual(world, runner)
        views = {v["pose"]: v for v in runner.exams_snapshot()[0]["views"]}
        self.assertEqual(list(views), ["FRENTE", "IZQUIERDA", "DERECHA"])  # no se siguen moviendo ARRIBA/ABAJO
        self.assertEqual(views["DERECHA"]["local"]["reason"], "VIEW_ERROR:OSError")
        self.assertIsNone(views["DERECHA"]["photo"])
        self.assertEqual((servo.pan, servo.tilt), BASE)
        self.assertNotIn(("tilt", -5.0), [(a, d) for a, d, _ in servo.moves])  # ARRIBA nunca se pidió

    def test_settle_wait_happens_before_each_moved_photo(self):
        sleeps = []
        world = World()
        runner, _ = make(world)
        with mock.patch.object(mission_views.time, "sleep", sleeps.append), \
                mock.patch.object(mission_views, "VIEW_SETTLE_S", 0.3):
            run_manual(world, runner)
        self.assertEqual(sleeps, [0.3] * 4)

    def test_constants_match_contract(self):
        self.assertEqual(mission_exam.EXAM_VIEWS_TIMEOUT_S, 45.0)
        self.assertEqual(mission_exam.EXAM_TIMEOUT_S, 20.0)
        self.assertEqual(mission_views.VIEW_PAN_OFFSET_DEG, 30.0)
        self.assertEqual((mission_views.VIEW_TILT_UP_DEG, mission_views.VIEW_TILT_DOWN_DEG), (25.0, -5.0))


class ReferenceTests(ViewsTestCase):
    def test_floor_reference_only_applies_to_frente(self):
        calls = {"ref": [], "model": []}

        def with_reference(path):
            calls["ref"].append(pose_of(path))
            return Result("OK", 0.9, 5.0, "FLOOR_MATCH", "sin_residuo", floor_reference={"score": 0.1})

        def model_only(path):
            calls["model"].append(pose_of(path))
            return Result("OK", 0.9, 5.0, "CONFIDENT", "sin_residuo")

        world = World()
        runner, _ = make(world, classify=with_reference, classify_model=model_only)
        run_manual(world, runner)
        views = {v["pose"]: v for v in runner.exams_snapshot()[0]["views"]}
        self.assertEqual(calls["ref"], ["0_-30"])
        self.assertEqual(len(calls["model"]), 4)
        self.assertEqual([p for p, v in views.items() if v["floor_reference"]], ["FRENTE"])

    def test_without_model_only_hook_all_views_use_the_normal_classifier(self):
        world = World()
        runner, _ = make(world)
        run_manual(world, runner)
        self.assertFalse(any(v["floor_reference"] for v in runner.exams_snapshot()[0]["views"]))


class SafetyTests(ViewsTestCase):
    def test_return_failure_requests_mission_stop_before_releasing_the_gate(self):
        servo = FakeServo(fail_after_base=False)
        world = World()
        runner, _ = make(world, servo=servo)
        state = {"back": False}

        def on_move(axis, deg):  # tras la última pose (ABAJO) la vuelta a la base falla
            if state["back"]:
                raise OSError("i2c")
            if axis == "tilt" and deg == -35.0:
                state["back"] = True

        servo.on_move = on_move
        seen = []
        original = world.arbiter.request

        def spy(source, reason):
            seen.append((source, reason, runner._exam_busy()))
            return original(source, reason)

        world.arbiter.request = spy
        run_manual(world, runner)
        self.assertIn((StopSource.MISSION, "CAMERA_RETURN_FAILED", True), seen)  # compuerta aún puesta
        self.assertTrue(world.arbiter())
        self.assertFalse(runner._exam_busy())
        self.assertTrue(any(e.startswith("CAMERA_RETURN_FAILED") for e in events_of(runner)))

    def test_stop_in_the_middle_stops_taking_photos_and_returns_to_base(self):
        shots = []
        world = World()
        servo = FakeServo(world)
        runner, _ = make(world, servo=servo, capture=lambda: shots.append(1) or Path(f"/f/{servo.pan:g}_{servo.tilt:g}.jpg"))

        def on_move(axis, deg):
            if axis == "pan" and deg == -30.0:  # parada al ir a IZQUIERDA
                world.arbiter.request(StopSource.PANEL, "PANEL_STOP:t")

        servo.on_move = on_move
        run_manual(world, runner, driving=True)
        self.assertEqual(len(shots), 2)  # FRENTE e IZQUIERDA (ya movida); DERECHA/ARRIBA/ABAJO no se hacen
        self.assertEqual((servo.pan, servo.tilt), BASE)
        self.assertEqual([v["pose"] for v in runner.exams_snapshot()[0]["views"]], ["FRENTE", "IZQUIERDA"])
        self.assertTrue(any(e.startswith("VIEWS_ABORTED") for e in events_of(runner)))

    def test_pause_in_the_middle_stops_taking_photos(self):
        world = World()
        servo = FakeServo(world)
        runner, _ = make(world, servo=servo)
        servo.on_move = lambda axis, deg: setattr(runner._live, "paused", True) if deg == -30.0 and axis == "pan" else None
        run_manual(world, runner, driving=True)
        self.assertLess(len(runner.exams_snapshot()[0]["views"]), 5)
        self.assertEqual((servo.pan, servo.tilt), BASE)

    def test_motors_stay_at_zero_during_the_whole_sweep_even_if_the_path_clears(self):
        world = World()
        servo = FakeServo(world)
        # Obstáculo hasta que empieza el barrido; después la vía queda libre (la política querría avanzar).
        world.distances = lambda t: 15.0 if t < 1.0 or not servo.moves else 150.0
        real_wait = world.wait

        def slow_wait(seconds):
            real_wait(seconds)
            time.sleep(0.003)  # el bucle de la misión sigue latiendo (y queriendo avanzar) durante el barrido

        world.wait = slow_wait  # antes de construir el runner: toma ``world.wait`` al crearse
        runner, _ = make(world, servo=servo, obstacle_exam=True, drive_s=60.0)

        def on_move(axis, deg):
            time.sleep(0.02)
            if axis == "tilt" and len(servo.moves) >= 10:  # 4 poses x 2 ejes + vuelta a la base: acaba la prueba
                world.exit_at = world.t

        servo.on_move = on_move
        start_at(world, 0.2)
        world.exit_at = 60.0  # tope de seguridad de la prueba
        with mock.patch.object(mission_exam, "EXAM_VIEWS_TIMEOUT_S", 1e6):  # el reloj simulado corre más que el real
            runner.run()
        exams = [e for e in runner.exams_snapshot() if e["origin"] == "OBSTACULO"]
        self.assertEqual(len(exams), 1)
        self.assertEqual(len(exams[0]["views"]), 5, events_of(runner)[-8:])
        counts = {count for _axis, _deg, count in servo.moves}
        self.assertEqual(len(counts), 1, servo.moves)  # ningún avance entre una orden de servo y la siguiente
        self.assertEqual((servo.pan, servo.tilt), BASE)

    def test_link_loss_stops_the_sweep_while_driving_but_not_when_idle(self):
        world = World(heartbeat=False)
        runner, _ = make(world)
        world.t = 5.0  # sin latidos: enlace caído
        self.assertFalse(runner._views_must_stop("x"))  # en reposo los motores ya están a 0
        runner._live.drive_started = 1.0
        runner._views_driving = True  # el examen empezó con el tramo en marcha
        self.assertTrue(runner._views_must_stop("x"))
        runner._views_driving = False
        self.assertFalse(runner._views_must_stop("x"))

    def test_idle_pause_or_latched_stop_still_takes_all_views_but_closing_cuts_them(self):
        for label, setup in (("pausa", lambda r, w: setattr(r._live, "paused", True)),
                             ("parada", lambda r, w: w.arbiter.request(StopSource.PANEL, "PANEL_STOP:x"))):
            with self.subTest(label):
                world = World()
                runner, servo = make(world, mode="FRENTE")
                runner._views_mode = "VARIAS"
                setup(runner, world)
                runner._start_exam("MANUAL", "e1")
                runner.join_exams(5.0)
                exam = runner.exams_snapshot()[0]
                self.assertEqual([v["pose"] for v in exam["views"]], POSES)
                self.assertEqual((servo.pan, servo.tilt), BASE)

    def test_frente_is_always_taken_even_if_already_closing(self):
        world = World()
        runner, servo = make(world, mode="FRENTE")
        runner._views_mode = "VARIAS"
        runner._views_closing.set()
        runner._start_exam("MANUAL", "e1")
        runner.join_exams(5.0)
        self.assertEqual([v["pose"] for v in runner.exams_snapshot()[0]["views"]], ["FRENTE"])
        self.assertEqual(servo.moves[-2:][0][:2], ("pan", BASE[0]))  # vuelta a la base
        self.assertEqual((servo.pan, servo.tilt), BASE)

    def test_closing_pumps_the_watchdog_and_waits_for_the_camera_to_return(self):
        world = World()
        servo = FakeServo(world)
        beats = []
        runner, _ = make(world, servo=servo)
        runner._views_mode = "VARIAS"
        runner._hooks.notify_watchdog = lambda: beats.append(1)
        world.arbiter.request(StopSource.PANEL, "PANEL_STOP:x")
        entered = threading.Event()
        gate = threading.Event()
        servo.on_move = lambda axis, deg: (entered.set(), gate.wait(2.0)) if len(servo.moves) == 1 else None
        runner._start_exam("MANUAL", "e1")
        self.assertTrue(entered.wait(2.0))
        threading.Timer(0.5, gate.set).start()
        runner._views_close_wait()
        self.assertFalse(runner._exam_busy())
        self.assertGreaterEqual(len(beats), 2)  # latidos en trozos de <= 0,2 s mientras espera
        self.assertEqual((servo.pan, servo.tilt), BASE)
        self.assertLess(len(runner.exams_snapshot()[0]["views"]), 5)  # el cierre cortó el barrido

    def test_light_check_is_not_started_while_an_exam_runs(self):
        world = World()
        runner, _ = make(world)
        launched = []
        runner._hooks.check_light = lambda: launched.append(1)
        runner._exam_running = {"id": "x", "origin": "MANUAL"}
        runner._start_light_check()
        self.assertEqual((launched, runner._light_thread), ([], None))

    def test_gate_also_blocks_reverse_motion_during_an_exam(self):
        from robotica.autonomy import DriveCommand, MotionState

        world = World()
        runner, _ = make(world)
        runner._exam_running = {"id": "x", "origin": "MANUAL"}
        gated = runner._exam_gate(DriveCommand(-0.3, 0.0, MotionState.CRUISE, "X"))
        self.assertEqual(gated.speed, 0.0)

    def test_views_timeout_is_45s_not_20s(self):
        world = World()
        runner, _ = make(world)
        runner._exam_multi_id = "x"
        self.assertEqual(runner._exam_timeout_s(), 45.0)
        runner._exam_multi_id = None
        self.assertEqual(runner._exam_timeout_s(), 20.0)

    def test_hung_views_exam_times_out_stops_mission_and_camera_returns(self):
        release = threading.Event()
        world = World()
        servo = FakeServo(world)
        runner, _ = make(world, servo=servo, obstacle_exam=True, capture=lambda: release.wait(3.0) and Path("/f/a.jpg"))
        world.distances = lambda t: 15.0 if t >= 1.0 else 150.0
        start_at(world, 0.2)
        world.exit_at = 40.0
        try:
            with mock.patch("robotica.mission_exam.EXAM_VIEWS_TIMEOUT_S", 3.0):
                outcome = runner.run()
        finally:
            release.set()
            runner.join_exams(5.0)
        self.assertEqual(outcome, "STOPPED:MISSION")
        exams = runner.exams_snapshot()
        self.assertEqual([e["local"]["reason"] for e in exams], ["EXAM_TIMEOUT"])
        self.assertEqual((servo.pan, servo.tilt), BASE)

    def test_servo_is_never_moved_outside_an_exam(self):
        world = World()
        runner, servo = make(world)
        with self.assertRaises(RuntimeError):
            runner._views_move(10.0, 0.0)
        self.assertEqual(servo.moves, [])

    def test_capture_unavailable_does_not_move_the_camera(self):
        world = World()
        runner, servo = make(world)
        runner._hooks.capture_photo = None
        run_manual(world, runner)
        self.assertEqual(servo.moves, [])
        self.assertEqual(runner.exams_snapshot()[0]["local"]["reason"], "LOCAL_AI_NOT_CONFIGURED")


class ApiTests(ViewsTestCase):
    @staticmethod
    def _wire(runner, sent):
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=SimpleNamespace(photo=str(photo)), reason=None)

        def send(request):
            sent.append(Path(request.photo).stem)
            return ApiRetryTests._ok()

        runner._hooks.send_report = send

    def _run(self, views_api, classify=None):
        sent = []
        world = World()
        runner, _ = make(world, classify=classify)
        runner._hooks.views_api = views_api
        self._wire(runner, sent)
        run_manual(world, runner)
        runner.join_exams(5.0)
        return runner, sent

    def test_frente_y_sospechosa_sends_front_and_the_suspicious_one_only(self):
        def classify(path):
            if pose_of(path) == "30_-30":
                return Result("INCIDENCIA", 0.9, 5.0, "R", "plastico")
            return Result("OK", 0.95, 5.0, "CONFIDENT", "sin_residuo")

        runner, sent = self._run("frente_y_sospechosa", classify)
        self.assertEqual(sorted(sent), ["0_-30", "30_-30"])
        exam = runner.exams_snapshot()[0]
        states = {v["pose"]: (v["api"]["state"], v["api"]["reason"]) for v in exam["views"]}
        self.assertEqual(states["FRENTE"][0], "AVAILABLE")
        self.assertEqual(states["DERECHA"][0], "AVAILABLE")
        for pose in ("IZQUIERDA", "ARRIBA", "ABAJO"):
            self.assertEqual(states[pose], ("DISABLED", "VIEW_NOT_SENT"))
        self.assertEqual(exam["api"]["state"], "AVAILABLE")  # la de nivel superior es la de FRENTE

    def test_frente_y_sospechosa_with_everything_ok_sends_only_front(self):
        runner, sent = self._run("frente_y_sospechosa")
        self.assertEqual(sent, ["0_-30"])

    def test_todas_sends_five(self):
        runner, sent = self._run("todas")
        self.assertEqual(len(sent), 5)
        self.assertTrue(all(v["api"]["state"] == "AVAILABLE" for v in runner.exams_snapshot()[0]["views"]))

    def test_todas_uses_one_common_retry_window_and_drops_cancels(self):
        world = World()
        runner, _ = make(world, api_retry_s=0.01, api_retry_window_s=0.3)
        runner._hooks.views_api = "todas"
        deadlines = []
        original = runner._exam_api_loop
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=SimpleNamespace(photo=str(photo)), reason=None)
        runner._hooks.send_report = lambda request: ApiRetryTests._ok()
        runner._exam_api_loop = lambda entry, request, cancel, deadline=None: (deadlines.append(deadline),
                                                                               original(entry, request, cancel, deadline))
        run_manual(world, runner)
        runner.join_exams(5.0)
        self.assertEqual(len(deadlines), 5)
        self.assertEqual(len(set(deadlines)), 1)  # el mismo plazo para las cinco, no 5x la ventana
        self.assertEqual(runner._api_cancels, [])

    def test_api_runs_after_motors_are_released(self):
        world = World()
        runner, _ = make(world)
        busy_during_send = []
        runner._hooks.prepare_report = lambda photo, **kw: SimpleNamespace(ok=True, request=SimpleNamespace(photo=str(photo)), reason=None)
        runner._hooks.send_report = lambda request: busy_during_send.append(runner._exam_busy()) or ApiRetryTests._ok()
        run_manual(world, runner)
        runner.join_exams(5.0)
        self.assertEqual(busy_during_send, [False])


class BayTests(ViewsTestCase):
    def _bay(self, mode):
        world = World()
        runner, servo = make(world, mode=mode, drive_s=1.0)
        start_at(world, 0.2)
        world.exit_at = 3.0
        runner.run()
        return runner, servo

    def test_bay_extra_exam_in_varias_does_not_change_the_official_one(self):
        official, _ = self._bay("FRENTE")
        runner, servo = self._bay("VARIAS")
        exams = {e["origin"]: e for e in runner.exams_snapshot()}
        self.assertEqual(set(exams), {"BAHIA", "BAHIA_VISTAS"})
        base = official.exams_snapshot()[0]
        self.assertEqual(exams["BAHIA"]["views"], [])
        self.assertEqual((exams["BAHIA"]["photo"], exams["BAHIA"]["local"]), (base["photo"], base["local"]))
        self.assertEqual([v["pose"] for v in exams["BAHIA_VISTAS"]["views"]], POSES)
        self.assertEqual((servo.pan, servo.tilt), BASE)

    def test_bay_in_frente_mode_has_no_extra_exam(self):
        runner, servo = self._bay("FRENTE")
        self.assertEqual([e["origin"] for e in runner.exams_snapshot()], ["BAHIA"])
        self.assertEqual(servo.moves, [])


if __name__ == "__main__":
    unittest.main()
