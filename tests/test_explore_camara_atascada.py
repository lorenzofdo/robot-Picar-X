"""Rozando algo bajo que solo ve la cámara: separarse/evitar en avance lento no puede durar para siempre."""

from __future__ import annotations

import random
import unittest

from robotica.explore import ExploreConfig, ExploreInputs, Explorer
from robotica.obstacle_fusion import ObstacleView
from robotica.vision_obstacle import VisionAssessment

SIDE = ObstacleView(150.0, "OK", VisionAssessment(False, 0.0, None, "t", left=0.0, right=0.5), None, "LENTO", 0.5, "t")
AVOID = ObstacleView(150.0, "OK", VisionAssessment(True, 0.5, "IZQUIERDA", "t"), None, "LENTO", 0.5, "t")
CLEAR = ObstacleView(150.0, "OK", VisionAssessment(False, 0.0, None, "t"), None, "LIBRE", 1.0, "t")


def run(explorer: Explorer, views: list[tuple[float, ObstacleView]]):  # noqa: ANN201
    return [explorer.step(ExploreInputs(now=now, view=view, residue=None, ack_pending=False))
            for now, view in views]


def make() -> Explorer:
    return Explorer(ExploreConfig(), rng=random.Random(3))


class CameraSteerTimeoutTests(unittest.TestCase):
    def test_separandose_sin_salir_de_la_situacion_acaba_en_esquiva_con_causa_de_falta_de_avance(self) -> None:
        for name, view in (("separandome", SIDE), ("evitando", AVOID)):
            with self.subTest(name):
                cmds = run(make(), [(0.1 * i, view) for i in range(120)])
                first = next((i for i, c in enumerate(cmds) if c.state == "ESQUIVAR"), None)
                self.assertIsNotNone(first, "debe pasar a esquivar")
                self.assertGreaterEqual(first * 0.1, ExploreConfig().camera_steer_max_s - 0.2)
                self.assertLess(first * 0.1, ExploreConfig().camera_steer_max_s + 1.0)
                self.assertIn("SIN_PROGRESO", cmds[first].reason)

    def test_si_la_situacion_se_despeja_a_tiempo_no_esquiva(self) -> None:
        limit = ExploreConfig().camera_steer_max_s
        views = [(0.1 * i, SIDE if 0.1 * i < limit - 1.0 else CLEAR) for i in range(120)]
        self.assertTrue(all(c.state != "ESQUIVAR" for c in run(make(), views)))

    def test_una_interrupcion_breve_no_reinicia_la_cuenta(self) -> None:
        brief = [(0.1 * i, CLEAR if i % 50 == 25 else SIDE) for i in range(120)]  # 0,1 s libre cada 5 s
        self.assertTrue(any(c.state == "ESQUIVAR" for c in run(make(), brief)))

    def test_el_avance_normal_nunca_cuenta(self) -> None:
        cmds = run(make(), [(0.1 * i, CLEAR) for i in range(300)])
        self.assertTrue(all(c.state != "ESQUIVAR" for c in cmds))


if __name__ == "__main__":
    unittest.main()
