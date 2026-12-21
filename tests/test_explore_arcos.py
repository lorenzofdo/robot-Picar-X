"""El Explorer elige el lado de la esquiva con el recorrido libre de cada arco (calculado con el guardián)."""

from __future__ import annotations

import random
import unittest

from robotica.explore import ExploreConfig, ExploreInputs, Explorer
from robotica.explore_arcs import ARC_VETO_CM, ArcFeed, open_sign
from robotica.obstacle_fusion import ObstacleView

FAR_BLOCKED = ObstacleView(40.0, "OK", None, None, "BLOQUEADO", 0.0, "test")
OPEN, SHUT = 45.0, 0.0


def inp(now: float, view: ObstacleView, **kw: object) -> ExploreInputs:
    return ExploreInputs(now=now, view=view, residue=None, ack_pending=False, **kw)  # type: ignore[arg-type]


def dodge_actions(seed: int, **kw: object) -> list[tuple[str, float, str]]:
    explorer = Explorer(ExploreConfig(), rng=random.Random(seed))
    explorer.step(inp(0.0, ObstacleView(200.0, "OK", None, None, "LIBRE", 1.0, "t")))
    out, t = [], 1.0
    while t < 6.0:
        cmd = explorer.step(inp(t, FAR_BLOCKED, **kw))
        out.append((cmd.action, cmd.steer_deg, cmd.reason))
        t += 0.1
    return out


class OpenSignTests(unittest.TestCase):
    def test_sin_datos_no_cambia_nada(self) -> None:
        self.assertEqual(open_sign(1.0, None), (1.0, False))

    def test_lado_elegido_libre_se_respeta(self) -> None:
        self.assertEqual(open_sign(-1.0, (OPEN, SHUT)), (-1.0, False))

    def test_lado_elegido_vetado_con_el_otro_libre_cambia_de_lado(self) -> None:
        self.assertEqual(open_sign(-1.0, (SHUT, OPEN)), (1.0, False))
        self.assertEqual(open_sign(1.0, (OPEN, SHUT)), (-1.0, False))

    def test_ambos_vetados_lo_indica(self) -> None:
        sign, both = open_sign(1.0, (ARC_VETO_CM - 1.0, ARC_VETO_CM - 1.0))
        self.assertEqual((sign, both), (1.0, True))

    def test_valores_no_finitos_se_ignoran(self) -> None:
        self.assertEqual(open_sign(1.0, (float("nan"), 3.0)), (1.0, False))


class ExplorerArcTests(unittest.TestCase):
    def test_nunca_gira_hacia_el_lado_con_arco_vetado(self) -> None:
        for seed in range(8):
            turns = [a for a in dodge_actions(seed, arc_free_cm=(SHUT, OPEN)) if a[0] == "GIRAR"]
            self.assertTrue(turns)
            self.assertTrue(all(steer > 0 for _, steer, _ in turns), seed)
            turns = [a for a in dodge_actions(seed, arc_free_cm=(OPEN, SHUT)) if a[0] == "GIRAR"]
            self.assertTrue(all(steer < 0 for _, steer, _ in turns), seed)

    def test_el_arco_vetado_manda_sobre_el_histograma(self) -> None:
        turns = [a for a in dodge_actions(3, free_side=-1.0, arc_free_cm=(SHUT, OPEN)) if a[0] == "GIRAR"]
        self.assertTrue(all(steer > 0 for _, steer, _ in turns))

    def test_ambos_arcos_vetados_piden_retroceder_primero(self) -> None:
        actions = dodge_actions(3, free_side=1.0, arc_free_cm=(SHUT, SHUT))
        self.assertIn("RETROCEDER", [a for a, _, _ in actions])
        self.assertTrue(any("3 puntos" in reason for a, _, reason in actions if a == "GIRAR"))

    def test_sin_arcos_el_comportamiento_es_el_de_siempre(self) -> None:
        self.assertEqual(dodge_actions(5), dodge_actions(5, arc_free_cm=None))


class ArcFeedTests(unittest.TestCase):
    class Guard:
        def __init__(self) -> None:
            self.calls, self.fail = 0, False

        def arc_free_cm(self, now: float, pose: object) -> tuple[float, float]:
            self.calls += 1
            if self.fail:
                raise RuntimeError("x")
            return (1.0, 2.0)

    def test_cachea_y_refresca(self) -> None:
        guard = self.Guard()
        feed = ArcFeed(guard, True, 0.2)
        pose = (0.0, 0.0, 0.0)
        self.assertEqual(feed.get(0.0, pose), (1.0, 2.0))
        feed.get(0.1, pose)
        self.assertEqual(guard.calls, 1)
        feed.get(0.3, pose)
        self.assertEqual(guard.calls, 2)

    def test_apagado_o_con_fallo_da_none(self) -> None:
        self.assertIsNone(ArcFeed(self.Guard(), False).get(0.0, (0.0, 0.0, 0.0)))
        guard = self.Guard()
        guard.fail = True
        self.assertIsNone(ArcFeed(guard).get(0.0, (0.0, 0.0, 0.0)))


class DefaultsTests(unittest.TestCase):
    def test_desactivado_por_defecto_hasta_que_un_barrido_lo_avale(self) -> None:
        from robotica.search_memory import MemoryConfig
        from robotica.search_types import NavConfig

        self.assertFalse(NavConfig().arc_free_enabled)
        self.assertFalse(MemoryConfig().clear_enabled)


if __name__ == "__main__":
    unittest.main()
