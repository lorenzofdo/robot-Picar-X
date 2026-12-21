"""Batería y vuelta a la salida en el SearchRunner (dobles, reloj falso, sin hardware)."""

from __future__ import annotations

import json
import math
import random
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from robotica.battery_watch import BatteryLevel
from robotica.explore import ExploreConfig
from robotica.odometry_tracker import OdometryTracker
from robotica.search_runner import SearchConfig, SearchHooks, SearchRunner
from robotica.search_sim import Rect, SearchWorld, SearchWorldConfig
from robotica.search_sim_ai import build_sim_runner
from robotica.search_state import RobotStateWriter, map_pose
from robotica.search_types import HomingConfig
from robotica.search_vision import SearchPerception
from robotica.stop_arbiter import StopArbiter
from robotica.zones import load_zones
from test_search_runner import Clock, Drive, NoInspector, Steering, Voice

ZONES = Path(__file__).resolve().parents[1] / "config" / "zonas.example.json"


def battery(level: BatteryLevel, volts: float | None = 7.5) -> SimpleNamespace:
    return SimpleNamespace(level=level, voltage_v=volts, average_v=volts)


def build(*, max_s: float = 6.0, homing: HomingConfig = HomingConfig(), distance=lambda: 200.0, battery_state=None,
          home_requested=None, publish=None, log=None, clock: Clock | None = None):
    clock = clock or Clock()
    drive, voice, logs = Drive(), Voice(), [] if log is None else log
    base = Path(tempfile.mkdtemp())
    hooks = SearchHooks(
        read_distance=distance, drive=drive, steering=Steering(),
        perception=SearchPerception(lambda: None, None, monotonic=clock), inspector=NoInspector(), voice=voice,
        odometry=OdometryTracker(monotonic=clock), state_writer=RobotStateWriter(base / "robot_estado.json",
                                                                                  monotonic=clock),
        battery_state=battery_state, home_requested=home_requested, publish=publish, log=logs.append)
    config = SearchConfig(explore=ExploreConfig(cruise=0.5, max_s=max_s), homing=homing)
    runner = SearchRunner(config, hooks, StopArbiter(), clock=clock, wait=clock.wait, rng=random.Random(3))
    return runner, drive, voice, clock, base, logs


def last_motion(drive: Drive) -> tuple[str, float]:
    return drive.calls[-1]


class BatteryTests(unittest.TestCase):
    def test_critica_para_en_el_acto_con_outcome_y_voz(self) -> None:
        runner, drive, voice, _, _, _ = build(max_s=60.0, battery_state=lambda: battery(BatteryLevel.CRITICA, 6.4))
        outcome = runner.run()
        self.assertEqual(outcome, "STOPPED:BATERIA_CRITICA")
        self.assertEqual(last_motion(drive), ("S", 0.0))
        self.assertIn("BATERIA_CRITICA", voice.events)
        self.assertEqual(voice.events.count("BATERIA_CRITICA"), 1)
        self.assertNotIn("VUELTA_SALIDA", voice.events)  # crítica: no se intenta volver
        self.assertTrue(runner._arbiter())  # noqa: SLF001 - parada enclavada como cualquier otra

    def test_critica_a_mitad_de_ejecucion_para_antes_del_fin_de_tiempo(self) -> None:
        states = iter([battery(BatteryLevel.OK)] * 3 + [battery(BatteryLevel.CRITICA)] * 100)
        runner, _, voice, clock, _, _ = build(max_s=600.0, battery_state=lambda: next(states))
        start = clock.t
        self.assertEqual(runner.run(), "STOPPED:BATERIA_CRITICA")
        self.assertLess(clock.t - start, 20.0)

    def test_baja_inicia_la_vuelta_y_avisa_una_sola_vez(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=600.0, battery_state=lambda: battery(BatteryLevel.BAJA, 6.9))
        outcome = runner.run()
        self.assertEqual(voice.events.count("BATERIA_BAJA"), 1)
        self.assertEqual(voice.events.count("VUELTA_SALIDA"), 1)
        self.assertEqual(runner.stats.home_reason, "BATERIA_BAJA")
        self.assertEqual(outcome, "DONE:EN_SALIDA")
        self.assertNotIn("FIN", voice.events)

    def test_bateria_baja_sin_vuelta_no_dice_que_vuelve_y_termina_con_su_propio_evento(self) -> None:
        runner, drive, voice, _, _, _ = build(max_s=600.0, battery_state=lambda: battery(BatteryLevel.BAJA, 6.9),
                                              homing=HomingConfig(enabled=False))
        self.assertEqual(runner.run(), "FIN:BATERIA_BAJA_SIN_VUELTA")
        self.assertIn("BATERIA_BAJA_PARO", voice.events)
        self.assertEqual(voice.events.count("BATERIA_BAJA_PARO"), 1)
        self.assertIn("BATERIA_SIN_VUELTA", voice.events)
        for engano in ("BATERIA_BAJA", "VUELTA_SALIDA", "SALIDA_NO_ENCONTRADA"):
            self.assertNotIn(engano, voice.events)
        self.assertEqual(last_motion(drive), ("S", 0.0))

    def test_sin_dato_prolongado_sin_vuelta_tampoco_promete_volver(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=600.0, battery_state=lambda: battery(BatteryLevel.SIN_DATO, None),
                                          homing=HomingConfig(enabled=False))
        self.assertEqual(runner.run(), "FIN:BATERIA_SIN_DATO_SIN_VUELTA")
        self.assertIn("BATERIA_SIN_DATO_PARO", voice.events)
        self.assertNotIn("BATERIA_SIN_DATO", voice.events)
        self.assertNotIn("SALIDA_NO_ENCONTRADA", voice.events)

    def test_bateria_baja_con_vuelta_posible_sigue_diciendo_que_vuelve(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=600.0, battery_state=lambda: battery(BatteryLevel.BAJA, 6.9))
        runner.run()
        self.assertIn("BATERIA_BAJA", voice.events)
        self.assertNotIn("BATERIA_BAJA_PARO", voice.events)
        self.assertNotIn("BATERIA_SIN_VUELTA", voice.events)

    def test_sin_dato_o_none_o_excepcion_sigue_buscando_y_el_log_es_limitado(self) -> None:
        # 50 s < battery_nodata_s (60 s): todavía no cuenta como «sin lectura prolongada»; sin vuelta el fin es el de siempre.
        for provider in (lambda: None, lambda: battery(BatteryLevel.SIN_DATO, None), mock.Mock(side_effect=OSError)):
            runner, _, voice, _, _, logs = build(max_s=50.0, battery_state=provider, homing=HomingConfig(enabled=False))
            outcome = runner.run()
            self.assertTrue(outcome.startswith("FIN:TIEMPO_AGOTADO"), outcome)
            self.assertNotIn("BATERIA_BAJA", voice.events)
            self.assertNotIn("BATERIA_CRITICA", voice.events)
            self.assertLessEqual(len([t for t in logs if "batería" in t]), 6, logs)  # 40 lecturas: pocas líneas

    def test_se_consulta_cada_dos_segundos_no_cada_ciclo(self) -> None:
        provider = mock.Mock(return_value=battery(BatteryLevel.OK))
        runner, _, _, clock, _, _ = build(max_s=20.0, battery_state=provider, homing=HomingConfig(enabled=False))
        start = clock.t
        runner.run()
        elapsed = clock.t - start
        self.assertLessEqual(provider.call_count, math.ceil(elapsed / 2.0) + 1)
        self.assertGreaterEqual(provider.call_count, int(elapsed / 2.0) - 1)
        self.assertLess(provider.call_count, runner.stats.cycles / 10)

    def test_el_estado_publica_voltios_numericos_y_nivel_aparte(self) -> None:
        runner, _, _, _, base, _ = build(max_s=3.0, battery_state=lambda: battery(BatteryLevel.OK, 7.62),
                                         homing=HomingConfig(enabled=False))
        runner.run()
        state = json.loads((base / "robot_estado.json").read_text(encoding="utf-8"))
        self.assertEqual(state["bateria"], 7.62)
        self.assertIsInstance(state["bateria"], float)
        self.assertEqual(state["bateria_nivel"], "OK")

    def test_sin_dato_publica_bateria_nula(self) -> None:
        runner, _, _, _, base, _ = build(max_s=3.0, battery_state=lambda: None, homing=HomingConfig(enabled=False))
        runner.run()
        state = json.loads((base / "robot_estado.json").read_text(encoding="utf-8"))
        self.assertIsNone(state["bateria"])
        self.assertEqual(state["bateria_nivel"], "SIN_DATO")

    def test_sin_hook_de_bateria_no_aparecen_los_campos(self) -> None:
        runner, _, _, _, base, _ = build(max_s=3.0, homing=HomingConfig(enabled=False))
        runner.run()
        self.assertNotIn("bateria", json.loads((base / "robot_estado.json").read_text(encoding="utf-8")))


class HomingFlowTests(unittest.TestCase):
    def test_fin_de_tiempo_inicia_la_vuelta_en_vez_de_fin(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=6.0)
        outcome = runner.run()
        self.assertEqual(runner.stats.home_reason, "TIEMPO_AGOTADO")
        self.assertIn("VUELTA_SALIDA", voice.events)
        self.assertNotIn("FIN", voice.events)
        self.assertTrue(outcome.startswith("DONE:EN_SALIDA"), outcome)

    def test_llegada_da_done_en_salida_con_pose_estimada_cerca_de_cero(self) -> None:
        runner, drive, voice, _, _, _ = build(max_s=8.0)
        self.assertEqual(runner.run(), "DONE:EN_SALIDA")
        snap = runner._h.odometry.snapshot()  # noqa: SLF001
        x, y, _ = map_pose(snap.x, snap.y, snap.theta_deg)
        self.assertLessEqual(math.hypot(x, y), HomingConfig().arrival_cm + 5.0)
        self.assertEqual(voice.events.count("EN_SALIDA"), 1)
        self.assertEqual(last_motion(drive), ("S", 0.0))
        self.assertGreater(runner.stats.home_cycles, 0)

    def test_la_vuelta_nunca_supera_el_crucero(self) -> None:
        runner, drive, _, _, _, _ = build(max_s=8.0)
        runner.run()
        self.assertLessEqual(max(s for kind, s in drive.calls if kind == "F"), 0.5)

    def test_con_la_vuelta_desactivada_el_fin_es_el_de_siempre(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=3.0, homing=HomingConfig(enabled=False))
        self.assertTrue(runner.run().startswith("FIN:TIEMPO_AGOTADO"))
        self.assertIn("FIN", voice.events)
        self.assertNotIn("VUELTA_SALIDA", voice.events)

    def test_peticion_externa_inicia_la_vuelta(self) -> None:
        asked = iter([False, False, True, True, True, True])
        runner, _, voice, _, _, _ = build(max_s=600.0, home_requested=lambda: next(asked, True))
        outcome = runner.run()
        self.assertEqual(runner.stats.home_reason, "PETICION_EXTERNA")
        self.assertIn("VUELTA_SALIDA", voice.events)
        self.assertEqual(outcome, "DONE:EN_SALIDA")

    def test_peticion_externa_que_lanza_no_rompe_el_ciclo(self) -> None:
        runner, _, _, _, _, logs = build(max_s=3.0, home_requested=mock.Mock(side_effect=RuntimeError("x")),
                                         homing=HomingConfig(enabled=False))
        self.assertTrue(runner.run().startswith("FIN:"))
        self.assertTrue(any("petición de vuelta" in t for t in logs))

    def test_sin_mapa_la_reserva_es_el_rumbo_directo_y_llega(self) -> None:
        runner, drive, voice, _, _, logs = build(max_s=6.0)
        with mock.patch.object(runner._nav, "occupied_points", return_value=None):  # noqa: SLF001
            outcome = runner.run()
        self.assertEqual(outcome, "DONE:EN_SALIDA")
        self.assertTrue(any("rumbo directo" in t for t in logs))

    def test_sin_plan_ni_reserva_dice_salida_no_encontrada_y_para(self) -> None:
        runner, drive, voice, _, _, _ = build(max_s=6.0, homing=HomingConfig(direct_fallback=False))
        with mock.patch.object(runner._nav, "occupied_points", return_value=None):  # noqa: SLF001
            outcome = runner.run()
        self.assertEqual(outcome, "FIN:SALIDA_NO_ENCONTRADA (SIN_RUTA)")
        self.assertIn("SALIDA_NO_ENCONTRADA", voice.events)
        self.assertNotIn("EN_SALIDA", voice.events)
        self.assertEqual(last_motion(drive), ("S", 0.0))

    def test_tiempo_de_vuelta_agotado_dice_salida_no_encontrada(self) -> None:
        # Tope de 0,3 s: no da tiempo a volver desde donde esté el robot al terminar la búsqueda.
        runner, drive, voice, _, _, _ = build(max_s=8.0, homing=HomingConfig(max_return_s=0.3, arrival_cm=1.0))
        outcome = runner.run()
        self.assertEqual(outcome, "FIN:SALIDA_NO_ENCONTRADA (TIEMPO_DE_VUELTA)")
        self.assertEqual(voice.events.count("SALIDA_NO_ENCONTRADA"), 1)
        self.assertEqual(last_motion(drive), ("S", 0.0))

    def test_excepciones_en_la_vuelta_no_rompen_el_ciclo(self) -> None:
        for patched in ("occupied_points", "map_extent_cm"):
            runner, drive, voice, _, _, logs = build(max_s=6.0)
            target = mock.patch.object(runner._nav, patched, side_effect=RuntimeError("roto")) if patched == "occupied_points" \
                else mock.patch.object(type(runner._nav), patched, new_callable=mock.PropertyMock,  # noqa: SLF001
                                       side_effect=RuntimeError("roto"))
            with target:
                outcome = runner.run()
            self.assertFalse(outcome.startswith("ERROR"), outcome)
            self.assertEqual(last_motion(drive), ("S", 0.0))

    def test_excepcion_dentro_del_navegador_degrada_a_sin_plan(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=6.0)
        with mock.patch("robotica.search_homing.HomeNavigator._step", side_effect=ValueError("boom")):
            outcome = runner.run()
        self.assertEqual(outcome, "FIN:SALIDA_NO_ENCONTRADA (FALLO_INTERNO)")
        self.assertIn("SALIDA_NO_ENCONTRADA", voice.events)

    def test_obstaculo_durante_la_vuelta_esquiva_y_sigue(self) -> None:
        clock, calls = Clock(), {"n": 0}
        state = {"home_at": None}

        def distance() -> float:
            if runner.stats.home_cycles > 0 and state["home_at"] is None:
                state["home_at"] = clock.t
            home_at = state["home_at"]
            if home_at is not None and home_at + 0.5 <= clock.t < home_at + 1.0:  # una pared a 10 cm un rato
                calls["n"] += 1
                return 10.0
            return 200.0
        runner, drive, voice, _, _, _ = build(max_s=8.0, distance=distance, clock=clock)
        outcome = runner.run()
        self.assertGreater(calls["n"], 0)
        self.assertIn("OBSTACULO", voice.events)
        self.assertGreater(runner.stats.states.get("ESQUIVAR", 0), 0)
        self.assertGreater(runner.stats.states.get("VOLVER_SALIDA", 0), 5)
        self.assertEqual(outcome, "DONE:EN_SALIDA")

    def test_durante_la_vuelta_no_se_inspecciona_basura_solo_se_cuenta(self) -> None:
        inspector = mock.Mock(busy=False)
        inspector.poll.return_value = None
        runner, _, _, _, _, _ = build(max_s=6.0)
        runner._h.inspector = inspector  # noqa: SLF001
        seen = SimpleNamespace(vision=None, candidate=True, category="plastico", frame=None)
        with mock.patch.object(runner._h.perception, "update", return_value=seen):  # noqa: SLF001
            runner.run()
        started_after_home = runner.stats.home_cycles > 0
        self.assertTrue(started_after_home)
        self.assertEqual(runner.stats.home_skipped_candidates, 1)  # una vez por avistamiento, sin parar
        self.assertLess(inspector.start.call_count, runner.stats.cycles)  # nunca una por ciclo de vuelta

    def test_la_voz_que_falla_no_rompe_la_vuelta(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=6.0)
        with mock.patch.object(voice, "say", side_effect=RuntimeError("sin voz")):
            self.assertEqual(runner.run(), "DONE:EN_SALIDA")

    def test_sensor_degradado_se_dice_una_vez_por_activacion(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=12.0, distance=lambda: None, homing=HomingConfig(enabled=False))
        runner.run()
        self.assertEqual(voice.events.count("SENSOR_DEGRADADO"), 1)

    def test_el_estado_publica_la_vuelta(self) -> None:
        published: list[dict] = []
        runner, _, _, _, _, _ = build(max_s=6.0, publish=published.append)
        runner.run()
        homing = [p for p in published if p["phase_label"] == "VOLVER_SALIDA"]
        self.assertTrue(homing)
        self.assertEqual(homing[-1]["navegacion"]["vuelta_salida"], "TIEMPO_AGOTADO")


class SimulatedReturnTests(unittest.TestCase):
    """E2E con el mundo simulado: tras explorar, la pose ESTIMADA termina cerca de (0, 0) (y el robot real, cerca de la salida)."""

    @staticmethod
    def run_sim(layout: SearchWorldConfig, *, max_s: float, seed: int = 1):
        clock = Clock()
        world = SearchWorld(layout, clock=clock)
        config = SearchConfig(explore=replace(ExploreConfig(cruise=0.5, max_s=max_s)), homing=HomingConfig(max_return_s=150.0))
        runner, kit = build_sim_runner(world, Path(tempfile.mkdtemp()), zones=load_zones(ZONES), config=config,
                                       voice=Voice(), arbiter=StopArbiter(), clock=clock, wait=clock.wait,
                                       inline=True, rng=random.Random(seed))
        return runner, world, kit["hooks"].voice

    def test_sala_despejada_vuelve_a_la_salida(self) -> None:
        layout = SearchWorldConfig(room=Rect(-500.0, -400.0, 500.0, 400.0), invalid_prob=0.1)
        for seed in (1, 2):
            with self.subTest(seed=seed):
                runner, world, voice = self.run_sim(replace(layout, seed=seed), max_s=25.0, seed=seed)
                outcome = runner.run()
                self.assertEqual(outcome, "DONE:EN_SALIDA", voice.events[-6:])
                snap = runner._h.odometry.snapshot()  # noqa: SLF001
                x, y, _ = map_pose(snap.x, snap.y, snap.theta_deg)
                self.assertLessEqual(math.hypot(x, y), HomingConfig().arrival_cm + 10.0)
                real_x, real_y, _ = world.pose()
                self.assertLess(math.hypot(real_x, real_y), 80.0)  # sin choques la odometría casi no deriva
                self.assertEqual(world.collisions, 0)
                self.assertIn("EN_SALIDA", voice.events)

    def test_con_obstaculo_alto_en_el_camino_rodea_y_llega(self) -> None:
        layout = SearchWorldConfig(room=Rect(-500.0, -400.0, 500.0, 400.0), tall=(Rect(120, -30, 140, 30),),
                                   invalid_prob=0.1)
        runner, world, voice = self.run_sim(layout, max_s=30.0)
        outcome = runner.run()
        self.assertEqual(world.collisions, 0)
        self.assertEqual(outcome, "DONE:EN_SALIDA")
        self.assertIn("EN_SALIDA", voice.events)


if __name__ == "__main__":
    unittest.main()
