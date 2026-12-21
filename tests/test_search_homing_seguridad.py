"""Vuelta a la salida: reintentos de plan (C1), coste de planificar (C2), esquiva ajena (C5), desconocido y velocidad (S8)."""

from __future__ import annotations

import math
import unittest

from robotica.explore import A_ADVANCE, A_STOP, S_ADVANCE, S_DODGE, ExploreCommand, ExploreConfig, Explorer
from robotica.homing import HomingDecision
from robotica.obstacle_fusion import VERDICT_BLOCKED, VERDICT_FREE, ObstacleView
from robotica.search_homing import (DONE_ARRIVED, FAIL_INTERNAL, FAIL_NO_PLAN, S_HOME, HomeNavigator, plan_route)
from robotica.search_types import HomingConfig

EXTENT = (1000.0, 1000.0)
FREE = ObstacleView(200.0, "OK", None, None, VERDICT_FREE, 1.0, "libre")
BLOCKED = ObstacleView(10.0, "OK", None, None, VERDICT_BLOCKED, 0.0, "pegado")
POSE = (300.0, 0.0, 180.0)


def navigator(*, occupied=None, planner=None, cfg: HomingConfig = HomingConfig(), cruise: float = 0.5,
              explorer: object | None = None, **kw: object) -> HomeNavigator:
    return HomeNavigator(cfg, now=0.0, reason="TIEMPO_AGOTADO", cruise=cruise, occupied=occupied or (lambda: []),
                         extent_cm=EXTENT, cell_cm=10, explorer=explorer or Explorer(ExploreConfig(max_s=1e9)),
                         **({"planner": planner} if planner else {}), **kw)  # type: ignore[arg-type]


def good_plan() -> HomingDecision:
    return plan_route((300.0, 0.0, 0.0), [], EXTENT, 10)


class FirstPlanFailureTests(unittest.TestCase):
    def test_el_primer_fallo_no_acaba_la_vuelta_y_se_reintenta_cada_replan_s(self) -> None:
        results = [HomingDecision(False, "NO_RUTA"), good_plan()]
        calls: list[float] = []

        def planner(pose, points, extent, cell, **kw):  # noqa: ANN001, ANN202
            calls.append(kw["robot_radius_cm"])
            return results.pop(0)
        nav = navigator(planner=planner, cfg=HomingConfig(replan_s=4.0))
        first = nav.step(0.0, POSE, FREE)
        self.assertIsNone(nav.finished)
        self.assertEqual((first.action, first.state), (A_ADVANCE, S_HOME))  # reserva: rumbo directo, no se queda parado
        nav.step(2.0, POSE, FREE)
        self.assertEqual(len(calls), 1)  # aún no toca reintentar
        nav.step(4.1, POSE, FREE)
        self.assertEqual(len(calls), 2)
        self.assertEqual(nav.plans, 1)
        self.assertIsNone(nav.finished)

    def test_antes_de_rendirse_prueba_con_radio_cero(self) -> None:
        radii: list[float] = []

        def planner(pose, points, extent, cell, **kw):  # noqa: ANN001, ANN202
            radii.append(kw["robot_radius_cm"])
            return good_plan() if kw["robot_radius_cm"] == 0.0 else HomingDecision(False, "NO_RUTA")
        nav = navigator(planner=planner, cfg=HomingConfig(replan_s=1.0, max_plan_failures=3))
        for i in range(8):
            nav.step(1.01 * i, POSE, FREE)
        self.assertEqual(radii[:3], [10.0, 10.0, 10.0])
        self.assertEqual(radii[3], 0.0)  # tras el último reintento normal, antes de rendirse
        self.assertGreaterEqual(nav.plans, 1)
        self.assertIsNone(nav.finished)

    def test_sin_ningun_plan_la_reserva_es_el_rumbo_directo_y_llega(self) -> None:
        nav = navigator(planner=lambda *a, **k: HomingDecision(False, "NO_RUTA"),
                        cfg=HomingConfig(replan_s=1.0, max_plan_failures=2))
        x, t, cmd = 300.0, 0.0, None
        for _ in range(4000):
            cmd = nav.step(t, (x, 0.0, 180.0), FREE)
            if nav.finished:
                break
            self.assertEqual(cmd.action, A_ADVANCE)
            x -= 0.5
            t += 0.05
        self.assertEqual(nav.finished, DONE_ARRIVED)

    def test_sin_reserva_se_rinde_tras_max_plan_failures_y_no_antes(self) -> None:
        nav = navigator(planner=lambda *a, **k: HomingDecision(False, "NO_RUTA"),
                        cfg=HomingConfig(replan_s=1.0, max_plan_failures=3, direct_fallback=False))
        nav.step(0.0, POSE, FREE)
        self.assertIsNone(nav.finished)
        nav.step(1.1, POSE, FREE)
        self.assertIsNone(nav.finished)
        cmd = nav.step(2.2, POSE, FREE)  # 3.er fallo: ya sin más intentos (el de radio 0 también falla)
        self.assertEqual(nav.finished, FAIL_NO_PLAN)
        self.assertEqual(cmd.action, A_STOP)

    def test_fallo_interno_tiene_su_propia_razon(self) -> None:
        nav = navigator(planner=lambda *a, **k: (_ for _ in ()).throw(RuntimeError("boom")))
        cmd = nav.step(0.0, POSE, FREE)
        self.assertEqual(nav.finished, FAIL_INTERNAL)
        self.assertNotEqual(FAIL_INTERNAL, FAIL_NO_PLAN)
        self.assertEqual(cmd.action, A_STOP)


class UnknownAndSpeedTests(unittest.TestCase):
    def test_el_desconocido_cuesta_mas_que_un_rodeo_por_terreno_conocido(self) -> None:
        corridor = ([(float(x), 60.0) for x in range(0, 310, 10)] + [(300.0, float(y)) for y in range(0, 70, 10)]
                    + [(0.0, float(y)) for y in range(0, 70, 10)])
        decision = plan_route((300.0, 0.0, 180.0), [], EXTENT, 10, free=corridor)
        self.assertTrue(decision.should_return)
        self.assertTrue(any(50 <= w.y_cm <= 70 for w in decision.waypoints), decision.waypoints)

    def test_sin_conocimiento_todo_es_conocido_como_antes(self) -> None:
        decision = plan_route((300.0, 0.0, 180.0), [], EXTENT, 10)
        self.assertEqual(len(decision.waypoints), 1)  # recto

    def test_lo_desconocido_no_se_prohibe_si_es_la_unica_ruta(self) -> None:
        decision = plan_route((300.0, 0.0, 180.0), [], EXTENT, 10, free=[(300.0, 0.0)], max_expansions=20000)
        self.assertTrue(decision.should_return)

    def test_velocidad_de_vuelta_nunca_pasa_de_0_3_aunque_el_crucero_sea_mayor(self) -> None:
        for cruise in (0.5, 0.6):
            nav = navigator(cruise=cruise, cfg=HomingConfig(speed_factor=1.0))
            for pose in (POSE, (300.0, 200.0, 90.0)):
                self.assertLessEqual(nav.step(1.0, pose, FREE).speed, 0.3 + 1e-9, cruise)

    def test_config_max_speed_valida(self) -> None:
        with self.assertRaises(ValueError):
            HomingConfig(max_speed=0.0)
        self.assertEqual(HomingConfig().max_speed, 0.3)


class DodgeFilterTests(unittest.TestCase):
    class StubExplorer:
        def __init__(self, cmd: ExploreCommand) -> None:
            self.cmd = cmd

        def step(self, inputs: object) -> ExploreCommand:
            return self.cmd

    def test_un_avance_normal_del_explorer_no_sustituye_a_la_vuelta(self) -> None:
        creeping = ExploreCommand(A_ADVANCE, 0.1, 0.0, None, S_ADVANCE, "posible obstáculo", slow=True)
        nav = navigator(explorer=self.StubExplorer(creeping))
        cmd = nav.step(1.0, POSE, BLOCKED)
        self.assertEqual(cmd.state, S_HOME)
        self.assertEqual((cmd.action, cmd.speed), (A_STOP, 0.0))  # BLOQUEADO: el seguidor no avanza

    def test_las_ordenes_que_no_son_avance_si_se_devuelven(self) -> None:
        stop = ExploreCommand(A_STOP, 0.0, 0.0, None, S_DODGE, "esquivando")
        nav = navigator(explorer=self.StubExplorer(stop))
        cmd = nav.step(1.0, POSE, BLOCKED)
        self.assertEqual((cmd.action, cmd.state), (A_STOP, S_DODGE))


class PlanningCostTests(unittest.TestCase):
    class Watch:
        def __init__(self) -> None:
            self.t = 0.0

        def __call__(self) -> float:
            return self.t

    def test_para_los_motores_y_avisa_al_watchdog_si_planificar_tarda(self) -> None:
        watch, events = self.Watch(), []

        def planner(pose, points, extent, cell, **kw):  # noqa: ANN001, ANN202
            events.append("plan")
            watch.t += 0.3  # un A* lento en la Pi
            return good_plan()
        nav = navigator(planner=planner, cfg=HomingConfig(replan_s=1.0), perf=watch,
                        stop=lambda: events.append("stop"), touch=lambda: events.append("touch"))
        nav.step(0.0, POSE, FREE)
        self.assertEqual(events[:3], ["stop", "plan", "touch"])
        events.clear()
        nav.step(2.0, POSE, FREE)  # el anterior tardó 0,3 s: se espera que este también
        self.assertEqual(events[:3], ["stop", "plan", "touch"])
        self.assertGreaterEqual(nav.last_plan_s, 0.3)

    def test_si_planificar_es_rapido_no_se_paran_los_motores(self) -> None:
        watch, events = self.Watch(), []

        def planner(pose, points, extent, cell, **kw):  # noqa: ANN001, ANN202
            watch.t += 0.002
            return good_plan()
        nav = navigator(planner=planner, cfg=HomingConfig(replan_s=1.0), perf=watch,
                        stop=lambda: events.append("stop"), touch=lambda: events.append("touch"))
        nav.step(0.0, POSE, FREE)
        events.clear()
        nav.step(2.0, POSE, FREE)
        self.assertEqual(events, ["touch"])

    def test_max_expansions_por_defecto_acotado(self) -> None:
        self.assertLessEqual(HomingConfig().max_expansions, 3000)
        self.assertTrue(math.isfinite(HomingConfig().max_expansions))


if __name__ == "__main__":
    unittest.main()
