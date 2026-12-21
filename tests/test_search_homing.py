"""Vuelta a la salida: planificador A*, convención de ángulos del seguidor y navegador (puros, sin hardware)."""

from __future__ import annotations

import math
import unittest

from robotica.coverage_planner import Waypoint
from robotica.explore import A_ADVANCE, A_STOP, S_DODGE, ExploreConfig, Explorer
from robotica.homing import HomingDecision
from robotica.obstacle_fusion import VERDICT_BLOCKED, VERDICT_FREE, ObstacleView
from robotica.occupancy_grid import Pose
from robotica.search_homing import (DONE_ARRIVED, FAIL_INTERNAL, FAIL_NO_PLAN, FAIL_TIMEOUT, S_HOME, HomeNavigator, HomeSignals,
                                    plan_route)
from robotica.search_types import HomingConfig
from robotica.vision_obstacle import VisionAssessment
from robotica.waypoint_follower import WaypointFollower

EXTENT = (1000.0, 1000.0)
FREE = ObstacleView(200.0, "OK", None, None, VERDICT_FREE, 1.0, "libre")
BLOCKED = ObstacleView(10.0, "OK", None, None, VERDICT_BLOCKED, 0.0, "pegado")


def wall(x: float, y_from: float, y_to: float, gap: tuple[float, float] | None = None) -> list[tuple[float, float]]:
    return [(x, float(y)) for y in range(int(y_from), int(y_to), 10) if gap is None or not gap[0] <= y <= gap[1]]


def navigator(*, occupied=None, planner=None, cfg: HomingConfig = HomingConfig(), now: float = 0.0, cruise: float = 0.5):
    return HomeNavigator(cfg, now=now, reason="TIEMPO_AGOTADO", cruise=cruise, occupied=occupied or (lambda: []),
                         extent_cm=EXTENT, cell_cm=10, explorer=Explorer(ExploreConfig(max_s=1e9)),
                         **({"planner": planner} if planner else {}))


class ConventionTests(unittest.TestCase):
    """Runner: x adelante, y a la derecha, rumbo horario (0 = +x). Dirección positiva = derecha."""

    def steer(self, pose: tuple[float, float, float], target: tuple[float, float]) -> float:
        return WaypointFollower().step(Pose(*pose), Waypoint(*target))[1]

    def test_objetivo_a_la_derecha_gira_a_la_derecha(self) -> None:
        self.assertGreater(self.steer((0, 0, 0), (100, 50)), 0)  # y positiva = derecha

    def test_objetivo_a_la_izquierda_gira_a_la_izquierda(self) -> None:
        self.assertLess(self.steer((0, 0, 0), (100, -50)), 0)

    def test_con_rumbo_horario_el_objetivo_al_sur_esta_a_la_derecha_si_miro_al_este(self) -> None:
        self.assertGreater(self.steer((0, 0, 0), (0, 100)), 0)        # mirando +x, el punto (0, +100) queda a la derecha
        self.assertAlmostEqual(self.steer((0, 0, 90), (0, 100)), 0.0, places=6)  # mirando +y (rumbo 90): justo delante
        self.assertGreater(self.steer((0, 0, 90), (-100, 100)), 0)    # mirando +y, girar en sentido horario lleva hacia -x: a la derecha

    def test_objetivo_justo_detras_gira_a_tope(self) -> None:
        self.assertEqual(abs(self.steer((100, 0, 0), (0, 0))), 30.0)

    def test_lazo_cerrado_con_la_cinematica_del_runner_llega(self) -> None:
        """Integra con la misma convención que ``OdometryTracker``/``map_pose``: steer + = derecha = rumbo horario."""
        x, y, heading = 200.0, 120.0, 40.0
        follower = WaypointFollower()
        for _ in range(4000):
            speed, steer, arrived = follower.step(Pose(x, y, heading), Waypoint(0.0, 0.0))
            if arrived:
                break
            speed = max(0.2, speed)
            v = speed * 25.0 * 0.05
            heading += math.degrees(v * math.tan(math.radians(max(-25.0, min(25.0, steer)))) / 9.5)  # horario
            x, y = x + v * math.cos(math.radians(heading)), y + v * math.sin(math.radians(heading))
        self.assertLess(math.hypot(x, y), 20.0)


class PlanRouteTests(unittest.TestCase):
    def test_camino_libre_es_un_unico_punto_en_la_salida(self) -> None:
        decision = plan_route((300.0, -200.0, 0.0), [], EXTENT, 10)
        self.assertTrue(decision.should_return)
        self.assertEqual((decision.waypoints[-1].x_cm, decision.waypoints[-1].y_cm), (0.0, 0.0))

    def test_rodea_un_muro_por_el_hueco(self) -> None:
        occupied = wall(150.0, -300, 300, gap=(100, 150))
        decision = plan_route((300.0, 0.0, 180.0), occupied, EXTENT, 10)
        self.assertEqual(decision.reason, "RUTA_ENCONTRADA")
        self.assertTrue(any(100 <= w.y_cm <= 150 and 100 <= w.x_cm <= 200 for w in decision.waypoints),
                        decision.waypoints)

    def test_cada_tramo_evita_las_celdas_ocupadas(self) -> None:
        occupied = wall(150.0, -300, 300, gap=(100, 150))
        points = plan_route((300.0, 0.0, 180.0), occupied, EXTENT, 10).waypoints
        path = [(300.0, 0.0), *[(w.x_cm, w.y_cm) for w in points]]
        self.assertGreaterEqual(len(path) - 1, 3)  # hay que rodear el muro: varios tramos, no una recta
        for (x0, y0), (x1, y1) in zip(path, path[1:]):
            samples = max(2, math.ceil(math.hypot(x1 - x0, y1 - y0) / 2.0))  # un punto cada ~2 cm del TRAMO entero
            for i in range(samples + 1):
                px, py = x0 + (x1 - x0) * i / samples, y0 + (y1 - y0) * i / samples
                self.assertTrue(all(math.hypot(px - ox, py - oy) > 4.0 for ox, oy in occupied), (px, py))

    def test_sin_hueco_no_hay_ruta(self) -> None:
        decision = plan_route((300.0, 0.0, 180.0), wall(150.0, -500, 500), EXTENT, 10, max_expansions=20000)
        self.assertFalse(decision.should_return)
        self.assertEqual(decision.reason, "NO_RUTA")

    def test_el_tope_de_expansiones_acota_el_calculo(self) -> None:
        decision = plan_route((300.0, 0.0, 180.0), wall(150.0, -500, 500), EXTENT, 10, max_expansions=50)
        self.assertEqual(decision.reason, "PLAN_DEMASIADO_LARGO")

    def test_fuera_del_mapa_y_robot_rodeado_no_lanzan(self) -> None:
        self.assertEqual(plan_route((9000.0, 0.0, 0.0), [], EXTENT, 10).reason, "FUERA_DEL_MAPA")
        ring = [(300 + dx * 10.0, dy * 10.0) for dx in range(-3, 4) for dy in range(-3, 4) if max(abs(dx), abs(dy)) == 3]
        self.assertEqual(plan_route((300.0, 0.0, 0.0), ring, EXTENT, 10, robot_radius_cm=0.0).reason, "NO_RUTA")

    def test_donde_esta_el_robot_y_la_salida_se_consideran_libres(self) -> None:
        occupied = [(300.0, 0.0), (0.0, 0.0), (10.0, 0.0)]  # ruido del mapa justo en la partida y en la meta
        self.assertTrue(plan_route((300.0, 0.0, 0.0), occupied, EXTENT, 10).should_return)


class NavigatorTests(unittest.TestCase):
    def test_llegada_a_menos_de_arrival_cm_de_la_salida(self) -> None:
        nav = navigator()
        cmd = nav.step(1.0, (20.0, 10.0, 0.0), FREE)
        self.assertEqual(nav.finished, DONE_ARRIVED)
        self.assertEqual(cmd.action, A_STOP)

    def test_lejos_avanza_hacia_la_salida_sin_pasar_del_crucero(self) -> None:
        nav = navigator(cruise=0.5)
        cmd = nav.step(1.0, (300.0, 0.0, 180.0), FREE)  # mirando a la salida
        self.assertEqual((cmd.action, cmd.state), (A_ADVANCE, S_HOME))
        self.assertLessEqual(cmd.speed, 0.5 * HomingConfig().speed_factor + 1e-9)
        self.assertIsNone(nav.finished)

    def test_nunca_supera_el_crucero_aunque_el_seguidor_pida_mas(self) -> None:
        nav = navigator(cruise=0.3)
        for pose in ((300, 0, 180.0), (300, 0, 0.0), (300, 200, 90.0)):
            self.assertLessEqual(nav.step(1.0, pose, FREE).speed, 0.3)

    def test_con_obstaculo_delante_va_mas_despacio(self) -> None:
        nav = navigator()
        slow = ObstacleView(40.0, "OK", None, None, "LENTO", 0.3, "lento")
        free = nav.step(1.0, (300.0, 0.0, 180.0), FREE).speed
        self.assertLess(nav.step(2.0, (300.0, 0.0, 180.0), slow).speed, free)

    def test_se_aparta_de_lo_que_ve_la_camara_a_un_lado(self) -> None:
        nav = navigator()
        side = ObstacleView(200.0, "OK", VisionAssessment(False, 0.1, None, "x", left=0.5, right=0.0), None, "LIBRE", 1.0, "")
        self.assertGreater(nav.step(1.0, (300.0, 0.0, 180.0), side).steer_deg, 0)  # estorba a la izquierda: gira a la derecha

    def test_tiempo_de_vuelta_agotado(self) -> None:
        nav = navigator(cfg=HomingConfig(max_return_s=10.0))
        nav.step(1.0, (300.0, 0.0, 180.0), FREE)
        self.assertEqual(nav.step(11.0, (290.0, 0.0, 180.0), FREE).action, A_STOP)
        self.assertEqual(nav.finished, FAIL_TIMEOUT)

    def test_sin_ruta_y_sin_reserva_para_y_lo_dice_tras_los_reintentos(self) -> None:
        cfg = HomingConfig(direct_fallback=False, max_expansions=20000)
        nav = navigator(occupied=lambda: wall(150.0, -500, 500), cfg=cfg)
        self.assertEqual(nav.step(0.0, (300.0, 0.0, 180.0), FREE).action, A_STOP)  # sin plan aún: parado, reintenta
        self.assertIsNone(nav.finished)
        for t in (4.1, 8.2):
            cmd = nav.step(t, (300.0, 0.0, 180.0), FREE)
        self.assertEqual(cmd.action, A_STOP)
        self.assertEqual(nav.finished, FAIL_NO_PLAN)

    def test_sin_mapa_va_con_rumbo_directo_y_con_planificador_que_lanza_no_rompe(self) -> None:
        nav = navigator(occupied=lambda: None)
        cmd = nav.step(1.0, (300.0, 0.0, 180.0), FREE)
        self.assertEqual((cmd.action, cmd.state), (A_ADVANCE, S_HOME))
        self.assertIsNone(nav.finished)
        nav = navigator(planner=lambda *a, **k: (_ for _ in ()).throw(RuntimeError("fallo")))
        self.assertEqual(nav.step(1.0, (300.0, 0.0, 180.0), FREE).action, A_STOP)
        self.assertEqual(nav.finished, FAIL_INTERNAL)

    def test_si_la_replanificacion_falla_se_conserva_el_plan_y_tras_varios_fallos_se_rinde(self) -> None:
        results = [HomingDecision(True, "RUTA_ENCONTRADA", plan_route((300.0, 0.0, 0.0), [], EXTENT, 10).waypoints)]
        nav = navigator(planner=lambda *a, **k: results.pop(0) if results else HomingDecision(False, "NO_RUTA"),
                        cfg=HomingConfig(replan_s=1.0, max_plan_failures=2, direct_fallback=False))
        self.assertEqual(nav.step(0.0, (300.0, 0.0, 180.0), FREE).action, A_ADVANCE)
        self.assertEqual(nav.step(1.5, (295.0, 0.0, 180.0), FREE).action, A_ADVANCE)  # 1.er fallo: sigue con el plan
        self.assertIsNone(nav.finished)
        nav.step(3.0, (290.0, 0.0, 180.0), FREE)  # 2.º fallo seguido: se rinde
        self.assertEqual(nav.finished, FAIL_NO_PLAN)

    def test_obstaculo_delega_en_la_esquiva_del_explorer_y_luego_sigue(self) -> None:
        nav = navigator()
        pose, states, t = (300.0, 0.0, 180.0), [], 1.0
        for _ in range(80):
            cmd = nav.step(t, pose, BLOCKED if t < 2.0 else FREE)
            states.append(cmd.state)
            t += 0.05
        self.assertIn(S_DODGE, states)
        self.assertEqual(states[-1], S_HOME)  # terminada la esquiva vuelve a seguir la ruta
        self.assertIsNone(nav.finished)

    def test_tras_una_esquiva_se_replanifica(self) -> None:
        calls: list[int] = []
        base = plan_route((300.0, 0.0, 0.0), [], EXTENT, 10)
        nav = navigator(planner=lambda *a, **k: (calls.append(1), base)[1])
        nav.step(0.0, (300.0, 0.0, 180.0), FREE)
        before = len(calls)
        t = 0.1
        for _ in range(80):
            nav.step(t, (300.0, 0.0, 180.0), BLOCKED if t < 0.5 else FREE)
            t += 0.05
        self.assertGreater(len(calls), before)

    def test_guardian_bloqueado_o_atasco_tambien_esquivan(self) -> None:
        nav = navigator()
        cmd = nav.step(1.0, (300.0, 0.0, 180.0), FREE, HomeSignals(guard_blocked=True))
        self.assertEqual(cmd.state, S_DODGE)

    def test_config_invalida(self) -> None:
        for bad in ({"max_return_s": 0}, {"arrival_cm": -1}, {"speed_factor": 1.5}, {"speed_factor": 0},
                    {"max_expansions": 0}, {"robot_radius_cm": -1}, {"replan_s": 0}):
            with self.assertRaises(ValueError, msg=str(bad)):
                HomingConfig(**bad)


if __name__ == "__main__":
    unittest.main()
