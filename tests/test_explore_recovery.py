"""Recuperaciones en rueda y entradas nuevas del Explorer (stuck_hint, guard_blocked, free_side...)."""

from __future__ import annotations

import random
import unittest

from robotica.explore import ExploreConfig, ExploreInputs, Explorer
from robotica.obstacle_fusion import ObstacleView

FREE = ObstacleView(200.0, "OK", None, None, "LIBRE", 1.0, "test")
BLOCKED = ObstacleView(5.0, "OK", None, None, "BLOQUEADO", 0.0, "test")
FAR_BLOCKED = ObstacleView(40.0, "OK", None, None, "BLOQUEADO", 0.0, "test")


def inp(now: float, view: ObstacleView = FREE, **kw: object) -> ExploreInputs:
    return ExploreInputs(now=now, view=view, residue=None, ack_pending=False, **kw)  # type: ignore[arg-type]


def make(**kwargs: object) -> Explorer:
    return Explorer(ExploreConfig(**kwargs), rng=random.Random(7))  # type: ignore[arg-type]


def first_dodge_cmd(explorer: Explorer, t: float, **kw: object):  # noqa: ANN201
    explorer.step(inp(t - 1.0))
    return explorer.step(inp(t, **kw))


class RecoveryCycleTests(unittest.TestCase):
    def _drive(self, seconds: float):  # noqa: ANN202
        explorer = make(max_stuck=2, max_s=10000.0, stuck_window_s=60.0)
        explorer.step(inp(0.0))
        cmds, t = [], 0.0
        while t < seconds:
            t += 0.1
            cmds.append(explorer.step(inp(t, BLOCKED)))
        return cmds

    def test_nunca_fin_por_atasco(self) -> None:
        cmds = self._drive(600.0)
        self.assertFalse([c for c in cmds if c.action == "FIN"])
        self.assertGreater(cmds[-1].recoveries, 10)

    def test_el_ciclo_rota_y_vuelve_a_empezar(self) -> None:
        cmds = self._drive(600.0)
        labels = []
        for c in cmds:
            if c.action == "GIRAR":
                label = c.reason.split(" hacia")[0]
                if not labels or labels[-1] != label:
                    labels.append(label)
        for needed in ("giro largo antiatasco", "cambio de rumbo opuesto", "maniobra en 3 puntos"):
            self.assertGreaterEqual(labels.count(needed), 2, needed)

    def test_clear_memory_solo_en_su_paso(self) -> None:
        cmds = self._drive(600.0)
        cleared = [c for c in cmds if c.clear_memory]
        self.assertGreaterEqual(len(cleared), 2)
        self.assertTrue(all("olvido" in c.reason for c in cleared))
        self.assertTrue(all(c.action == "PARAR" for c in cleared))

    def test_la_voz_atascado_sigue_sonando(self) -> None:
        cmds = self._drive(120.0)
        self.assertIn("ATASCADO", [c.speech for c in cmds])

    def test_marcha_atras_limitada_por_tramo(self) -> None:
        cmds = self._drive(300.0)
        run = longest = 0
        for c in cmds:
            run = run + 1 if c.action == "RETROCEDER" else 0
            longest = max(longest, run)
            if c.action == "RETROCEDER":
                self.assertLessEqual(c.speed, 0.35)
        # Cada tramo <= MAX_BACK_S: los tramos nunca se encadenan (los separa una parada o un giro).
        self.assertLessEqual(longest * 0.1, 1.0 + 0.1)

    def test_espera_corta_no_mueve_el_coche(self) -> None:
        cmds = self._drive(300.0)
        waits = [c for c in cmds if c.action == "PARAR" and "espera" in c.reason]
        self.assertTrue(waits)
        self.assertTrue(all(c.speed == 0.0 for c in waits))

    def test_fin_por_tiempo_sigue_existiendo(self) -> None:
        explorer = make(max_s=10.0)
        explorer.step(inp(0.0))
        self.assertEqual(explorer.step(inp(11.0)).action, "FIN")


class StuckHintTests(unittest.TestCase):
    def test_true_inicia_recuperacion_inmediata(self) -> None:
        cmd = first_dodge_cmd(make(), 1.0, stuck_hint=True)
        self.assertEqual((cmd.state, cmd.action, cmd.speech), ("ESQUIVAR", "PARAR", "ATASCADO"))
        self.assertEqual(cmd.recoveries, 1)

    def test_none_y_false_no_deciden(self) -> None:
        for hint in (None, False):
            cmd = first_dodge_cmd(make(), 1.0, stuck_hint=hint)
            self.assertEqual(cmd.state, "AVANZAR")


class GuardBlockedTests(unittest.TestCase):
    def test_guardian_inicia_esquiva(self) -> None:
        cmd = first_dodge_cmd(make(), 1.0, guard_blocked=True)
        self.assertEqual((cmd.state, cmd.action), ("ESQUIVAR", "PARAR"))

    def test_por_defecto_sigue_avanzando(self) -> None:
        self.assertEqual(first_dodge_cmd(make(), 1.0).state, "AVANZAR")

    def test_guardian_no_se_queda_quieto_acaba_girando(self) -> None:
        explorer = make()
        explorer.step(inp(0.0))
        actions, t = set(), 1.0
        explorer.step(inp(t, guard_blocked=True))
        while t < 6.0:
            t += 0.1
            actions.add(explorer.step(inp(t)).action)
        self.assertIn("AVANZAR", actions)


class FreeSideTests(unittest.TestCase):
    def _turn_steer(self, free_side: float | None, view: ObstacleView = BLOCKED) -> float:
        explorer = make()
        explorer.step(inp(0.0))
        explorer.step(inp(1.0, view, free_side=free_side))
        t = 1.0
        while t < 10.0:
            t += 0.1
            cmd = explorer.step(inp(t, view, free_side=free_side))
            if cmd.action == "GIRAR":
                return cmd.steer_deg
        raise AssertionError("no giró")

    def test_izquierda_y_derecha_mandan_sobre_el_azar(self) -> None:
        self.assertLess(self._turn_steer(-1.0, FAR_BLOCKED), 0.0)
        self.assertGreater(self._turn_steer(1.0, FAR_BLOCKED), 0.0)

    def test_manda_sobre_side_hint_de_la_vision(self) -> None:
        from robotica.vision_obstacle import VisionAssessment

        view = ObstacleView(40.0, "OK", VisionAssessment(True, 1.0, "IZQUIERDA", "t"), None, "BLOQUEADO", 0.0, "t")
        self.assertGreater(self._turn_steer(1.0, view), 0.0)

    def test_cero_hace_maniobra_en_tres_puntos(self) -> None:
        explorer = make()
        explorer.step(inp(0.0))
        explorer.step(inp(1.0, BLOCKED, free_side=0.0))  # pegado y sin hueco: 3 puntos
        t, seen = 1.0, []
        while t < 6.0:
            t += 0.1
            cmd = explorer.step(inp(t, BLOCKED, free_side=0.0))
            seen.append(cmd.action)
            if cmd.action == "GIRAR":
                self.assertIn("3 puntos", cmd.reason)
                break
        self.assertIn("RETROCEDER", seen)


class PreferredHeadingTests(unittest.TestCase):
    def _first_curve(self, heading: float | None) -> float:
        explorer = make(straight_min_s=1.0, straight_max_s=1.0)
        explorer.step(inp(0.0, preferred_heading_deg=heading))
        t = 0.0
        while t < 10.0:
            t += 0.1
            cmd = explorer.step(inp(t, preferred_heading_deg=heading))
            if cmd.steer_deg != 0.0:
                return cmd.steer_deg
        raise AssertionError("sin curva")

    def test_curva_hacia_el_objetivo(self) -> None:
        self.assertLess(self._first_curve(-20.0), 0.0)
        self.assertGreater(self._first_curve(20.0), 0.0)

    def test_limitado_por_direccion_maxima(self) -> None:
        self.assertEqual(self._first_curve(170.0), 30.0)
        self.assertEqual(self._first_curve(-170.0), -30.0)

    def test_none_conserva_el_azar(self) -> None:
        self.assertEqual(abs(self._first_curve(None)), ExploreConfig().curve_steer_deg)


class RangeDegradedTests(unittest.TestCase):
    def test_velocidad_reducida_y_barrido_mas_amplio(self) -> None:
        normal, degraded = make(), make()
        normal.step(inp(0.0))
        degraded.step(inp(0.0, range_degraded=True))
        n = max(abs(normal.step(inp(i * 0.1)).camera[0]) for i in range(1, 60))  # type: ignore[index]
        d_cmds = [degraded.step(inp(i * 0.1, range_degraded=True)) for i in range(1, 60)]
        d = max(abs(c.camera[0]) for c in d_cmds)  # type: ignore[index]
        self.assertGreater(d, n)
        cfg = ExploreConfig()
        self.assertAlmostEqual(d_cmds[0].speed, cfg.cruise * cfg.degraded_speed_factor)
        self.assertTrue(all(c.action == "AVANZAR" for c in d_cmds))

    def test_default_no_cambia_la_velocidad(self) -> None:
        cmd = make().step(inp(0.0))
        self.assertAlmostEqual(cmd.speed, ExploreConfig().cruise)

    def test_config_invalida(self) -> None:
        with self.assertRaises(ValueError):
            ExploreConfig(degraded_speed_factor=0.0)
        with self.assertRaises(ValueError):
            ExploreConfig(degraded_pan_deg=90.0)


if __name__ == "__main__":
    unittest.main()


class NarrowCorridorTests(unittest.TestCase):
    """free_side == 0 constante (pasillo estrecho): la marcha atrás acumulada queda acotada."""

    CLOSE = ObstacleView(14.0, "OK", None, None, "BLOQUEADO", 0.0, "test")
    MID = ObstacleView(30.0, "OK", None, None, "BLOQUEADO", 0.0, "test")

    def _back_seconds(self, view: ObstacleView, seconds: float, dt: float = 0.1, **config: object) -> float:
        explorer = make(max_s=10000.0, **config)
        explorer.step(inp(0.0, FREE))
        back, t = 0.0, 0.0
        while t < seconds:
            t += dt
            cmd = explorer.step(inp(t, view, free_side=0.0))
            back += dt if cmd.action == "RETROCEDER" else 0.0
        return back

    def test_marcha_atras_acotada_por_ventana(self) -> None:
        windows = 120.0 / 30.0
        self.assertLessEqual(self._back_seconds(self.CLOSE, 120.0), 3.0 * (windows + 1) + 0.5)

    def test_obstaculo_corriente_sin_hueco_no_retrocede_a_ciegas(self) -> None:
        self.assertEqual(self._back_seconds(self.MID, 60.0, max_stuck=1000), 0.0)

    def test_stuck_hint_con_bloqueado_intermitente_llega_a_recuperacion(self) -> None:
        explorer = make(max_s=10000.0)
        explorer.step(inp(0.0, FREE))
        cmd = explorer.step(inp(1.0, FAR_BLOCKED, stuck_hint=True))
        self.assertIn("SIN_AVANCE_CONFIRMADO", cmd.reason)
