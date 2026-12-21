"""NavAssist: señales de navegación del modo búsqueda (puras, con reloj y cronómetro falsos)."""

from __future__ import annotations

import unittest
from types import SimpleNamespace
from unittest import mock

from robotica.camera_grabber import Frame
from robotica.search_nav import NavAssist, NavSignals
from robotica.search_types import NavConfig

POSE = (0.0, 0.0, 0.0)


class Perf:
    """Cronómetro falso: cada llamada avanza ``step`` segundos (coste simulado de lo medido)."""

    def __init__(self, step: float = 0.0) -> None:
        self.t, self.step = 0.0, step

    def __call__(self) -> float:
        self.t += self.step
        return self.t


def observe(nav: NavAssist, now: float, *, distance=100.0, quality="OK", streak=0, vision=None, frame=None,  # noqa: ANN001
            speed=50.0, points=()) -> NavSignals:
    return nav.observe(now, POSE, distance_cm=distance, quality=quality, invalid_streak=streak, vision=vision,
                       frame=frame, applied_speed_pct=speed, memory_points=lambda: list(points))


def frame(shade: int) -> Frame:
    return Frame(8, 8, bytes([shade]) * (8 * 8 * 3))


class DegradedTests(unittest.TestCase):
    def test_histeresis_se_activa_y_se_libera_con_umbrales_distintos(self) -> None:
        nav = NavAssist(NavConfig(degraded_on_cycles=3, degraded_off_cycles=4))
        flags = [observe(nav, i * 0.05, distance=None, quality="SIN_DATO", streak=i + 1).range_degraded
                 for i in range(3)]
        self.assertEqual(flags, [False, False, True])
        flags = [observe(nav, 1.0 + i * 0.05).range_degraded for i in range(4)]
        self.assertEqual(flags, [True, True, True, False])  # hacen falta 4 válidas seguidas

    def test_una_invalida_suelta_reinicia_la_racha_de_validas(self) -> None:
        nav = NavAssist(NavConfig(degraded_on_cycles=1, degraded_off_cycles=3))
        observe(nav, 0.0, distance=None, quality="SIN_DATO", streak=1)
        for i in range(2):
            observe(nav, 0.1 + i * 0.05)
        observe(nav, 0.3, distance=None, quality="SIN_DATO", streak=1)
        self.assertTrue(observe(nav, 0.4).range_degraded)
        self.assertTrue(nav.degraded)

    def test_degradado_apaga_el_stuck_hint(self) -> None:
        nav = NavAssist(NavConfig(degraded_on_cycles=1))
        out = observe(nav, 0.0, distance=None, quality="SIN_DATO", streak=5)
        self.assertTrue(out.range_degraded)
        self.assertIsNone(out.stuck_hint)


class DegradedStuckTests(unittest.TestCase):
    """Rueda bloqueada con el ultrasonido muerto: la única evidencia es visual y debe poder detectarse."""

    def run_blind(self, *, speed: float, seconds: float = 8.0, confirm: float = 1.0) -> list:
        nav = NavAssist(NavConfig(degraded_on_cycles=1, degraded_stuck_confirm_s=confirm))
        out = []
        for i in range(int(seconds / 0.1)):
            out.append(observe(nav, i * 0.1, distance=None, quality="SIN_DATO", streak=i + 1,
                               frame=frame(100), speed=speed))
        return out

    def test_degradado_con_fotogramas_inmoviles_acaba_dando_stuck_hint(self) -> None:
        signals = self.run_blind(speed=20.0)  # el avance con ultrasonido degradado es lento (min_drive = 20 %)
        self.assertTrue(all(s.range_degraded for s in signals))
        first = next(i for i, s in enumerate(signals) if s.stuck_hint is True)
        self.assertGreaterEqual(first * 0.1, 2.0)  # ventana de 2,5 s + confirmación: no es instantáneo

    def test_la_confirmacion_extra_retrasa_la_senal(self) -> None:
        fast = next(i for i, s in enumerate(self.run_blind(speed=20.0, confirm=0.0)) if s.stuck_hint is True)
        slow = next(i for i, s in enumerate(self.run_blind(speed=20.0, confirm=2.0)) if s.stuck_hint is True)
        self.assertGreater(slow, fast)

    def test_sin_degradar_a_esa_velocidad_el_monitor_sigue_sin_decidir(self) -> None:
        nav = NavAssist(NavConfig())
        hints = [observe(nav, i * 0.1, frame=frame(100), speed=20.0).stuck_hint for i in range(80)]
        self.assertNotIn(True, hints)  # la puerta de 25 % protege el avance lento cerca de obstáculos

    def test_con_movimiento_visual_no_hay_falso_atasco_degradado(self) -> None:
        nav = NavAssist(NavConfig(degraded_on_cycles=1))
        hints = [observe(nav, i * 0.1, distance=None, quality="SIN_DATO", streak=i + 1, speed=20.0,
                         frame=frame(40 if i % 2 else 200)).stuck_hint for i in range(80)]
        self.assertNotIn(True, hints)

    def test_el_voto_compara_con_un_fotograma_de_hace_stuck_vote_gap_s(self) -> None:
        nav = NavAssist(NavConfig(stuck_vote_gap_s=0.5))
        with mock.patch("robotica.search_nav.moving_from_frames", return_value=False) as votes:
            for i in range(11):
                observe(nav, i * 0.1, frame=frame(i), speed=50.0)
        self.assertLessEqual(votes.call_count, 2)  # ~1 s / 0,5 s


class OccupiedPointsTests(unittest.TestCase):
    def test_sin_obstaculos_no_hay_puntos_y_expone_la_geometria(self) -> None:
        nav = NavAssist(NavConfig(map_width_cm=400.0, map_height_cm=300.0, map_cell_cm=10))
        self.assertEqual(nav.occupied_points(), [])
        self.assertEqual(nav.map_extent_cm, (400.0, 300.0))
        self.assertEqual(nav.cell_cm, 10)

    def test_un_obstaculo_visto_aparece_en_coordenadas_del_runner(self) -> None:
        nav = NavAssist(NavConfig())
        for i in range(3):
            observe(nav, i * 0.2, distance=60.0)  # pared 60 cm delante de la salida (x = 60, y = 0)
        points = nav.occupied_points()
        self.assertTrue(points)
        self.assertTrue(any(abs(x - 60.0) <= 10.0 and abs(y) <= 10.0 for x, y in points), points)

    def test_si_el_mapa_falla_devuelve_none_sin_lanzar(self) -> None:
        nav = NavAssist(NavConfig())
        with mock.patch.object(nav._map, "occupied_points", side_effect=RuntimeError("x")):  # noqa: SLF001
            self.assertIsNone(nav.occupied_points())
        with mock.patch.object(nav._map, "free_points", side_effect=RuntimeError("x")):  # noqa: SLF001
            self.assertIsNone(nav.free_points())
        self.assertEqual(nav.errors, 2)

    def test_pedir_celdas_no_construye_el_json_del_mapa(self) -> None:
        nav = NavAssist(NavConfig())
        for i in range(3):
            observe(nav, i * 0.2, distance=60.0)
        with mock.patch.object(nav._map, "to_json", side_effect=AssertionError("coste inútil")):  # noqa: SLF001
            self.assertTrue(nav.occupied_points())
            self.assertTrue(nav.free_points())


class ProgressTests(unittest.TestCase):
    def run_progress(self, frames, *, speed=50.0, distance=lambda i: 100.0, seconds=4.0) -> list:  # noqa: ANN001
        nav = NavAssist(NavConfig())
        steps = int(seconds / 0.1)
        return [observe(nav, i * 0.1, frame=frames(i), speed=speed, distance=distance(i)).stuck_hint
                for i in range(steps)]

    def test_fotogramas_iguales_y_distancia_fija_a_buena_velocidad_es_atasco(self) -> None:
        self.assertTrue(any(self.run_progress(lambda i: frame(100))))

    def test_velocidad_baja_no_decide(self) -> None:
        self.assertNotIn(True, self.run_progress(lambda i: frame(100), speed=10.0))

    def test_sin_orden_de_avance_no_hay_senal(self) -> None:
        self.assertEqual(set(self.run_progress(lambda i: frame(100), speed=0.0)), {None})

    def test_el_mismo_fotograma_no_vota(self) -> None:
        nav = NavAssist(NavConfig())
        same = frame(100)
        with mock.patch("robotica.search_nav.moving_from_frames", return_value=False) as votes:
            for i in range(10):
                observe(nav, i * 0.1, frame=same)
        votes.assert_not_called()  # un único objeto: ni siquiera hay con qué comparar

    def test_reset_progress_descarta_el_fotograma_de_referencia(self) -> None:
        nav = NavAssist(NavConfig())
        with mock.patch("robotica.search_nav.moving_from_frames", return_value=True) as votes:
            observe(nav, 0.0, frame=frame(1))
            nav.reset_progress()
            observe(nav, 0.1, frame=frame(2))  # primer fotograma tras el reset: solo referencia
            observe(nav, 0.2, frame=frame(3))
        self.assertEqual(votes.call_count, 1)

    def test_fotograma_invalido_no_lanza(self) -> None:
        nav = NavAssist(NavConfig())
        bad = SimpleNamespace(width=2, height=2, rgb=b"")
        for i in range(5):
            observe(nav, i * 0.1, frame=bad if i % 2 else frame(1))


class FreeSideAndHeadingTests(unittest.TestCase):
    def test_sin_puntos_suficientes_no_hay_lado_libre(self) -> None:
        nav = NavAssist(NavConfig(free_side_min_points=5))
        self.assertIsNone(observe(nav, 0.0, points=[(30.0, 0.0)] * 4).free_side)

    def test_lado_libre_con_pared_a_la_izquierda_es_la_derecha(self) -> None:
        nav = NavAssist(NavConfig(free_side_min_points=3))
        wall = [(30.0, y) for y in (-30.0, -20.0, -10.0, 0.0)]  # y negativa = izquierda
        self.assertEqual(observe(nav, 0.0, points=wall).free_side, 1.0)

    def test_el_lado_libre_se_cachea_entre_recalculos(self) -> None:
        nav = NavAssist(NavConfig(free_side_min_points=1, free_side_refresh_s=1.0))
        with mock.patch("robotica.search_nav.free_side", return_value=1.0) as compute:
            for i in range(10):
                observe(nav, i * 0.05, points=[(30.0, 0.0)])
        self.assertEqual(compute.call_count, 1)

    def test_rumbo_preferido_se_cachea_y_se_reexpresa_con_la_pose_actual(self) -> None:
        nav = NavAssist(NavConfig(heading_refresh_s=10.0))
        with mock.patch.object(nav._map, "frontier_heading", return_value=40.0) as compute:  # noqa: SLF001
            first = nav.observe(0.0, (0.0, 0.0, 0.0), distance_cm=None, quality="SIN_DATO", invalid_streak=0,
                                vision=None, frame=None, applied_speed_pct=0.0, memory_points=list)
            turned = nav.observe(0.5, (0.0, 0.0, 30.0), distance_cm=None, quality="SIN_DATO", invalid_streak=0,
                                 vision=None, frame=None, applied_speed_pct=0.0, memory_points=list)
        self.assertEqual(compute.call_count, 1)
        self.assertEqual((first.preferred_heading_deg, turned.preferred_heading_deg), (40.0, 10.0))

    def test_sin_frontera_no_hay_rumbo(self) -> None:
        nav = NavAssist(NavConfig())
        self.assertIsNone(observe(nav, 0.0, distance=None, quality="SIN_DATO").preferred_heading_deg)  # mapa vacío


class RobustnessTests(unittest.TestCase):
    def test_un_modulo_que_lanza_degrada_a_sin_informacion_y_se_registra_poco(self) -> None:
        logs: list[str] = []
        nav = NavAssist(NavConfig(log_every=50), log=logs.append)
        boom = RuntimeError("fallo")
        with (mock.patch.object(nav._map, "update", side_effect=boom),  # noqa: SLF001
              mock.patch.object(nav._progress, "update", side_effect=boom),  # noqa: SLF001
              mock.patch("robotica.search_nav.free_side", side_effect=boom),
              mock.patch.object(nav._map, "frontier_heading", side_effect=boom)):  # noqa: SLF001
            outs = [observe(nav, i * 0.5, frame=frame(i), points=[(30.0, 0.0)] * 8) for i in range(30)]
        self.assertEqual({(o.stuck_hint, o.free_side, o.preferred_heading_deg) for o in outs}, {(None, None, None)})
        self.assertGreater(nav.errors, 0)
        self.assertLessEqual(len(logs), 8, logs)  # primera vez y 1 de cada 50, no una por ciclo

    def test_entradas_raras_no_lanzan(self) -> None:
        nav = NavAssist(NavConfig())
        for distance in (None, float("nan"), -5.0, "x"):
            observe(nav, 0.0, distance=distance, quality="OK")  # type: ignore[arg-type]
        observe(nav, 0.0, vision=object())

    def test_calculo_lento_se_espacia_solo(self) -> None:
        nav = NavAssist(NavConfig(map_update_s=0.1), perf=Perf(step=0.05))  # cada medida cuesta 50 ms
        with mock.patch.object(nav._map, "update") as update:  # noqa: SLF001
            for i in range(40):
                observe(nav, i * 0.05, distance=100.0)  # 2 s de reloj de control
        self.assertLessEqual(update.call_count, 3)  # 100 ms de coste -> espera de 2 s, no cada 0,1 s

    def test_el_coste_real_por_ciclo_queda_muy_por_debajo_del_periodo(self) -> None:
        nav = NavAssist(NavConfig())
        pts = [(40.0 + i, -20.0 + 2 * i) for i in range(20)]
        for i in range(200):
            observe(nav, i * 0.05, distance=60.0 + (i % 7), frame=frame(i % 200), points=pts)
        self.assertLess(nav.max_cost_s, 0.05)  # el periodo del bucle (la Pi es ~10x más lenta: margen holgado)
        self.assertGreaterEqual(nav.max_cost_s, nav.last_cost_s)


class MapSnapshotTests(unittest.TestCase):
    def test_el_mapa_va_acotado_y_a_baja_frecuencia(self) -> None:
        nav = NavAssist(NavConfig(map_max_cells=15, map_publish_s=1.0, map_update_s=0.0))
        for i in range(40):
            nav.observe(i * 0.05, (i * 2.0, 0.0, 0.0), distance_cm=80.0, quality="OK", invalid_streak=0,
                        vision=None, frame=None, applied_speed_pct=0.0, memory_points=list)
        first = nav.map_snapshot(2.0)
        self.assertIsNotNone(first)
        self.assertLessEqual(len(first["cells"]), 15)
        self.assertIsNone(nav.map_snapshot(2.5))  # aún no toca
        self.assertIsNotNone(nav.map_snapshot(3.1))
        self.assertGreaterEqual(nav.explored_fraction(), 0.0)

    def test_obstaculo_bajo_visto_por_la_camara_marca_el_mapa(self) -> None:
        nav = NavAssist(NavConfig(map_update_s=0.0))
        vision = SimpleNamespace(blocked=True)
        with mock.patch.object(nav._map, "mark_low_obstacle") as mark:  # noqa: SLF001
            observe(nav, 0.0, distance=None, quality="SIN_DATO", vision=vision)
        mark.assert_called_once_with(POSE, NavConfig().low_obstacle_cm)

    def test_el_json_del_mapa_que_falla_da_none(self) -> None:
        nav = NavAssist(NavConfig())
        with mock.patch.object(nav._map, "to_json", side_effect=ValueError("x")):  # noqa: SLF001
            self.assertIsNone(nav.map_snapshot(0.0))


class ConfigTests(unittest.TestCase):
    def test_cost_budget_s_ya_no_existe(self) -> None:
        self.assertFalse(hasattr(NavConfig(), "cost_budget_s"))  # estaba sin efecto: se eliminó en lugar de fingir control

    def test_umbrales_invalidos_se_rechazan(self) -> None:
        for bad in ({"guard_block_cycles": 0}, {"degraded_on_cycles": 0}, {"map_max_cells": -1}, {"log_every": 0}):
            with self.assertRaises(ValueError):
                NavConfig(**bad)


if __name__ == "__main__":
    unittest.main()
