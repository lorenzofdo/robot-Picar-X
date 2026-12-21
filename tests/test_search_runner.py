"""Pruebas unitarias del modo búsqueda con dobles (sin hardware, sin red, reloj falso)."""

from __future__ import annotations

import itertools
import json
import random
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

from robotica.camera_grabber import Frame
from robotica.doubt_judge import Verdict
from robotica.explore import ExploreConfig
from robotica.floor_hazard import HazardLevel, HazardVerdict
from robotica.incident_log import IncidentLog
from robotica.obstacle_fusion import QUALITY_OK, RangeEstimate, fuse
from robotica.odometry_tracker import OdometryTracker
from robotica.search_inspect import Inspector
from robotica.search_runner import MAX_BACK_SPEED, MAX_FORWARD_SPEED, SearchConfig, SearchHooks, SearchRunner
from robotica.search_state import RobotStateWriter, map_pose
from robotica.search_vision import SearchPerception
from robotica.stop_arbiter import StopArbiter, StopSource
from robotica.vision_obstacle import VisionAssessment
from robotica.zones import load_zones

ZONES = Path(__file__).resolve().parents[1] / "config" / "zonas.example.json"


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t

    def wait(self, dt: float) -> None:
        self.t += dt


class Drive:
    def __init__(self) -> None:
        self.calls: list[tuple[str, float]] = []

    def drive_forward(self, speed: float) -> None:
        self.calls.append(("F", speed))

    def drive_backward(self, speed: float) -> None:
        self.calls.append(("B", speed))

    def stop(self) -> None:
        self.calls.append(("S", 0.0))


class Steering:
    def __init__(self) -> None:
        self.angles: list[float] = []

    def set_steering(self, angle: float) -> None:
        self.angles.append(angle)

    def center(self) -> None:
        self.angles.append(0.0)


class Voice:
    def __init__(self) -> None:
        self.events: list[str] = []

    def say(self, event: str, **params: object) -> None:
        self.events.append(event)


class NoInspector:
    busy = False
    api_expected = False
    _suppress = None

    def poll(self) -> None:
        return None


def make_runner(distance=lambda: 200.0, *, max_s: float = 4.0, cruise: float = 0.5, on_cycle=None, drive=None,
                steering=None, **hook_overrides):
    clock, drive, steering, voice = Clock(), drive or Drive(), steering or Steering(), Voice()
    base = Path(tempfile.mkdtemp())
    hooks = SearchHooks(
        read_distance=distance, drive=drive, steering=steering,
        perception=hook_overrides.pop("perception", SearchPerception(lambda: None, None, monotonic=clock)),
        inspector=hook_overrides.pop("inspector", NoInspector()), voice=voice,
        odometry=OdometryTracker(monotonic=clock), state_writer=RobotStateWriter(base / "e.json", monotonic=clock),
        on_cycle=on_cycle, **hook_overrides)
    arbiter = StopArbiter()
    config = SearchConfig(explore=ExploreConfig(cruise=cruise, max_s=max_s))
    runner = SearchRunner(config, hooks, arbiter, clock=clock, wait=clock.wait, rng=random.Random(3))
    return runner, drive, steering, voice, arbiter, clock


class MapConventionTests(unittest.TestCase):
    def test_odometria_matematica_a_convencion_de_mapa(self) -> None:
        # Girar a la izquierda (theta +90, y +) = rumbo -90 (horario) e y negativa en el mapa de la app.
        self.assertEqual(map_pose(100.0, 20.0, 90.0), (100.0, -20.0, -90.0))
        self.assertEqual(map_pose(0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        self.assertEqual(map_pose(5.0, -7.5, -45.0), (5.0, 7.5, 45.0))  # a la derecha: rumbo + (horario)

    def test_rumbo_normalizado(self) -> None:
        self.assertEqual(map_pose(0, 0, 270.0)[2], 90.0)
        self.assertEqual(map_pose(0, 0, 540.0)[2], 180.0)
        self.assertEqual(map_pose(0, 0, -200.0)[2], -160.0)


class StateWriterTests(unittest.TestCase):
    def test_publica_json_atomico_con_los_campos_de_la_app(self) -> None:
        clock = Clock()
        path = Path(tempfile.mkdtemp()) / "datos" / "robot_estado.json"
        writer = RobotStateWriter(path, monotonic=clock, wall_clock=lambda: datetime(2026, 12, 3, tzinfo=timezone.utc))
        self.assertTrue(writer.publish((10.0, -5.0, 30.0), "AVANZAR", "INC-1"))
        data = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual((data["x_cm"], data["y_cm"], data["rumbo_deg"]), (10.0, -5.0, 30.0))
        self.assertEqual((data["estado"], data["incidencia_pendiente"]), ("AVANZAR", "INC-1"))
        self.assertTrue(data["hora"].startswith("2026-12-03"))
        self.assertLess(path.stat().st_size, 4096)
        self.assertEqual([p.name for p in path.parent.iterdir()], ["robot_estado.json"])  # sin temporales

    def test_como_mucho_una_vez_por_intervalo_y_nunca_no_finitos(self) -> None:
        clock = Clock()
        writer = RobotStateWriter(Path(tempfile.mkdtemp()) / "e.json", monotonic=clock)
        self.assertTrue(writer.publish((0.0, 0.0, 0.0), "A", None))
        self.assertFalse(writer.publish((1.0, 0.0, 0.0), "A", None))
        clock.t += 1.1
        self.assertFalse(writer.publish((float("nan"), 0.0, 0.0), "A", None))


class FusionVisionStopTests(unittest.TestCase):
    EST_FAR = RangeEstimate(250.0, QUALITY_OK, 0)

    def test_obstaculo_bajo_muy_cerca_bloquea_aunque_el_ultrasonido_no_lo_vea(self) -> None:
        vision = VisionAssessment(True, 0.9, None, "t")
        self.assertEqual(fuse(self.EST_FAR, vision, None, vision_stop_score=0.8).verdict, "BLOQUEADO")
        self.assertEqual(fuse(self.EST_FAR, vision, None).verdict, "LENTO")  # por defecto, como antes

    def test_la_vision_nunca_desbloquea(self) -> None:
        clear = VisionAssessment(False, 0.0, None, "t")
        near = RangeEstimate(10.0, QUALITY_OK, 0)
        self.assertEqual(fuse(near, clear, None, vision_stop_score=0.8).verdict, "BLOQUEADO")

    def test_el_runner_no_avanza_con_la_camara_viendo_un_obstaculo_muy_cerca(self) -> None:
        class Blocked:
            def calibrate(self) -> bool:
                return True

            def update(self, cycle: int) -> SimpleNamespace:
                return SimpleNamespace(vision=VisionAssessment(True, 0.95, None, "t"), candidate=False,
                                       category=None, frame=None)

            def fresh_frame(self) -> None:
                return None
        runner, drive, *_ = make_runner(lambda: 250.0, perception=Blocked(), max_s=3.0)
        runner.run()
        forward = [c for c in drive.calls if c[0] == "F" and c[1] > 0.2]
        self.assertFalse(forward, "con score 0,95 el ultrasonido libre no debe permitir avanzar a ritmo normal")


class SafetyTests(unittest.TestCase):
    def test_parada_del_arbitro_motores_a_cero_en_el_siguiente_ciclo(self) -> None:
        holder: dict = {}
        cycles = [0]

        def on_cycle() -> None:
            cycles[0] += 1
            if cycles[0] == 5:
                holder["arbiter"].request(StopSource.PANEL, "PANEL_STOP:test")
        runner, drive, _, voice, arbiter, _ = make_runner(on_cycle=on_cycle, max_s=60.0)
        holder["arbiter"] = arbiter
        outcome = runner.run()
        self.assertEqual(outcome, "STOPPED:PANEL")
        self.assertEqual(cycles[0], 5)  # ni un ciclo más
        moves = [c for c in drive.calls if c[0] in "FB"]
        self.assertTrue(moves)
        last_move = max(i for i, c in enumerate(drive.calls) if c[0] in "FB")
        self.assertIn(("S", 0.0), drive.calls[last_move + 1:])  # parada justo después
        self.assertEqual(drive.calls[-1], ("S", 0.0))
        self.assertIn("PARADA", voice.events)

    def test_bloqueado_o_precipicio_no_avanza_aunque_la_api_diga_suelo_seguro(self) -> None:
        # keep_moving=True (la API dice «suelo seguro») no está en el camino de parada: no puede desbloquear nada.
        for name, distance, cliff in (("bloqueado", lambda: 5.0, None),
                                      ("precipicio", lambda: 200.0, _StopCliff())):
            with self.subTest(name):
                runner, drive, *_ = make_runner(distance, cliff=cliff, read_grayscale=lambda: (0, 0, 0), max_s=3.0)
                runner._force_dodge = False  # noqa: SLF001
                runner._handle_outcome(_outcome(keep_moving=True), (0.0, 0.0, 0.0))  # noqa: SLF001
                runner.run()
                self.assertFalse([c for c in drive.calls if c[0] == "F"], drive.calls[:8])

    def test_fallo_de_actuador_enclava_parada_y_dice_parada(self) -> None:
        class Broken(Drive):
            def drive_forward(self, speed: float) -> None:
                raise OSError("bus roto")
        runner, drive, _, voice, arbiter, _ = make_runner(drive=Broken())
        outcome = runner.run()
        self.assertTrue(outcome.startswith("ERROR:"))
        self.assertTrue(arbiter())
        self.assertEqual(arbiter.latched.source, StopSource.INTERNAL_ERROR)
        self.assertIn("PARADA", voice.events)
        self.assertEqual(drive.calls[-1], ("S", 0.0))

    def test_supervisor_ausente_para(self) -> None:
        runner, drive, _, _, arbiter, _ = make_runner(supervisor_ready=lambda: (False, "supervisor ausente"))
        self.assertEqual(runner.run(), "STOPPED:SUPERVISOR")
        self.assertFalse([c for c in drive.calls if c[0] == "F"])

    def test_limites_de_velocidad(self) -> None:
        with self.assertRaises(ValueError):
            SearchConfig(explore=ExploreConfig(cruise=0.7))
        readings = itertools.cycle([200.0] * 30 + [5.0] * 8)  # obstáculos reales: fuerzan esquivas con marcha atrás
        runner, drive, *_ = make_runner(lambda: next(readings), cruise=0.6, max_s=30.0)
        runner.run()
        speeds = [s for kind, s in drive.calls if kind == "F"]
        backs = [s for kind, s in drive.calls if kind == "B"]
        self.assertTrue(speeds)
        self.assertTrue(backs, "la prueba debe forzar marcha atrás reales")
        self.assertLessEqual(max(speeds), MAX_FORWARD_SPEED)
        self.assertTrue(all(s <= MAX_BACK_SPEED for s in backs))

    def test_la_direccion_izquierda_es_negativa_en_el_servo(self) -> None:
        # La visión sugiere IZQUIERDA (más suelo libre a la izquierda): explorer y servo usan negativo = izquierda.
        class LeftVision:
            has_vision = True

            def calibrate(self) -> bool:
                return True

            def update(self, cycle: int) -> SimpleNamespace:
                return SimpleNamespace(vision=VisionAssessment(True, 0.5, "IZQUIERDA", "t", 0.0, 0.9),
                                       candidate=False, category=None, frame=None)

            def fresh_frame(self) -> None:
                return None
        runner, _, steering, *_ = make_runner(perception=LeftVision(), max_s=2.0)
        runner.run()
        self.assertTrue(any(a < 0 for a in steering.angles))
        self.assertFalse(any(a > 0 for a in steering.angles))


class _StopCliff:
    def update(self, readings):  # noqa: ANN001, ANN201
        return self, HazardVerdict(HazardLevel.STOP, "CLIFF_DETECTED")


def _outcome(keep_moving: bool):  # noqa: ANN202
    from robotica.search_inspect import InspectOutcome
    verdict = Verdict(mark=False, category=None, keep_moving=keep_moving, source="CONJUNTA", api_state="OK",
                      api_text="suelo_seguro=true", reason="API_NO_RESIDUO")
    return InspectOutcome(False, verdict, None, None, keep_moving, False, "")


class InspectorTests(unittest.TestCase):
    FRAME = Frame(4, 4, bytes(48))

    def make(self, judge_fn, *, suppress=None, classify=None, **kw):  # noqa: ANN001, ANN201
        base = Path(tempfile.mkdtemp())
        self.log_path = base / "inc.jsonl"
        local = SimpleNamespace(category="plastico", confidence=0.9, scores={"sin_residuo": 0.1, "plastico": 0.9},
                                model_sha256=None, decision="INCIDENCIA")

        def save(frame: Frame, path: Path) -> None:
            from robotica.simulation import build_sim_jpeg
            path.write_bytes(build_sim_jpeg(True))
        return Inspector(photo_dir=base / "fotos", save_photo=save, classify_photo=classify or (lambda p: local),
                         incident_log=IncidentLog(self.log_path), zones=load_zones(ZONES), station_id="BUSQUEDA",
                         monotonic=lambda: 0.0, judge_fn=judge_fn, inline=True, suppress=suppress, **kw)

    def test_anota_incidencia_con_ubicacion_zona_responsables_e_informe(self) -> None:
        verdict = Verdict(mark=True, category="plastico", keep_moving=True, source="CONJUNTA", api_state="OK",
                          api_text="hay un plástico", reason="ACUERDO_RESIDUO")
        inspector = self.make(lambda local, **kw: verdict)
        inspector.start(self.FRAME, (120.0, 30.0, 10.0), distance_cm=40.0)
        out = inspector.poll()
        self.assertTrue(out.marked)
        item = IncidentLog(self.log_path).load().incidents[0].to_dict()
        self.assertEqual(item["origin"], "busqueda")
        self.assertEqual(item["location"]["x_cm"], 120.0)
        self.assertEqual(item["zone"], "Z1")
        self.assertEqual(item["assignees"], ["R1"])
        self.assertEqual(item["api_report"]["texto"], "hay un plástico")
        self.assertEqual(item["verdict_source"], "CONJUNTA")
        self.assertTrue(Path(item["photo"]).is_file())

    def test_juez_que_lanza_cuenta_como_api_fallo_y_decide_el_local(self) -> None:
        calls = []

        def judge_fn(local, **kw):  # noqa: ANN001, ANN202
            calls.append(kw.get("api_config"))
            if kw.get("api_config") is not None:
                raise RuntimeError("boom")
            return Verdict(mark=True, category="plastico", keep_moving=True, source="LOCAL", api_state="SIN_CLAVE",
                           api_text=None, reason="LOCAL_SEGURO")
        inspector = self.make(judge_fn, api_config=object())
        inspector.start(self.FRAME, (10.0, 0.0, 0.0), distance_cm=None)
        out = inspector.poll()
        self.assertTrue(out.marked)
        self.assertTrue(out.api_failed)
        self.assertEqual(out.verdict.api_state, "FALLO")
        self.assertEqual(out.verdict.source, "LOCAL")
        self.assertEqual(len(calls), 2)

    def test_incidencia_suprimida_por_limite_no_se_anota(self) -> None:
        verdict = Verdict(mark=True, category="metal", keep_moving=True, source="LOCAL", api_state="SIN_CLAVE",
                          api_text=None, reason="LOCAL_SEGURO")
        inspector = self.make(lambda local, **kw: verdict, suppress=lambda pose: "demasiadas por minuto")
        inspector.start(self.FRAME, (10.0, 0.0, 0.0), distance_cm=None)
        out = inspector.poll()
        self.assertFalse(out.marked)
        self.assertIn("suprimida", out.note)
        self.assertEqual(IncidentLog(self.log_path).load().incidents, ())

    def test_fallo_total_anota_incidencia_dudosa_sin_foto(self) -> None:
        def broken(path: Path):  # noqa: ANN202
            raise RuntimeError("modelo roto")
        inspector = self.make(lambda local, **kw: None, classify=broken)
        inspector.start(None, (10.0, 0.0, 0.0), distance_cm=None)
        out = inspector.poll()
        self.assertTrue(out.marked)  # mejor un falso aviso que basura olvidada
        self.assertTrue(out.verdict.dubious)


class RunnerRateLimitTests(unittest.TestCase):
    def test_limite_por_minuto_y_distancia_a_otra_incidencia(self) -> None:
        runner, *_ = make_runner()
        pose = (100.0, 0.0, 0.0)
        self.assertIsNone(runner._suppress_incident(pose))  # noqa: SLF001
        runner._incident_xy.append((140.0, 0.0))  # noqa: SLF001 - residuo estimado a 40 cm delante
        self.assertIn("cm", runner._suppress_incident(pose))  # noqa: SLF001
        self.assertIsNone(runner._suppress_incident((300.0, 100.0, 0.0)))  # noqa: SLF001
        for _ in range(runner._cfg.max_incidents_per_min):  # noqa: SLF001
            runner._incident_times.append(runner._clock())  # noqa: SLF001
        self.assertIn("por minuto", runner._suppress_incident((300.0, 100.0, 0.0)))  # noqa: SLF001


if __name__ == "__main__":
    unittest.main()
