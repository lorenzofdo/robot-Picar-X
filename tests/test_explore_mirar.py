"""Regla «no avanzar hacia lo no observado»: mirar antes de girar y no esperar parado sin motivo."""

from __future__ import annotations

import random
import unittest

from robotica.explore import ExploreConfig, ExploreInputs, Explorer
from robotica.obstacle_fusion import ObstacleView
from robotica.vision_obstacle import VisionAssessment

BLIND = ObstacleView(None, "SIN_DATO", None, None, "BLOQUEADO", 0.0, "sin ultrasonido")
SEEN_BLOCKED = ObstacleView(None, "SIN_DATO", VisionAssessment(True, 0.8, None, "t"), None, "BLOQUEADO", 0.0, "t")
SEEN_FREE = ObstacleView(None, "SIN_DATO", VisionAssessment(False, 0.0, None, "t"), None, "LENTO", 0.5, "t")
FAR_BLOCKED = ObstacleView(40.0, "OK", None, None, "BLOQUEADO", 0.0, "t")


def make() -> Explorer:
    return Explorer(ExploreConfig(), rng=random.Random(3))


def step(explorer: Explorer, now: float, view: ObstacleView, degraded: bool = True):  # noqa: ANN201
    return explorer.step(ExploreInputs(now=now, view=view, residue=None, ack_pending=False,
                                       range_degraded=degraded, free_side=None))


def open_dodge(explorer: Explorer, view: ObstacleView = BLIND):  # noqa: ANN201
    first = step(explorer, 0.0, view)
    if first.state != "ESQUIVAR":
        first = step(explorer, 0.1, view)
    return first


class LookBeforeTurnTests(unittest.TestCase):
    def test_con_vista_degradada_la_camara_mira_al_lado_del_giro_antes_de_girar(self) -> None:
        explorer = make()
        open_dodge(explorer)
        cmd = step(explorer, 0.2, BLIND)
        self.assertEqual(cmd.action, "PARAR")
        self.assertIsNotNone(cmd.camera)
        self.assertGreater(abs(cmd.camera[0]), 10.0)  # type: ignore[index]

    def test_si_la_camara_ve_obstaculo_en_el_lado_del_giro_gira_al_contrario(self) -> None:
        explorer = make()
        open_dodge(explorer)
        planned = step(explorer, 0.2, BLIND).camera[0]  # type: ignore[index]
        turn = None
        for i in range(2, 30):
            turn = step(explorer, 0.1 * i, SEEN_BLOCKED)
            if turn.action == "GIRAR":
                break
        self.assertIsNotNone(turn)
        self.assertEqual(turn.action, "GIRAR")  # type: ignore[union-attr]
        self.assertLess(turn.steer_deg * planned, 0.0)  # type: ignore[union-attr]  # lado contrario al mirado

    def test_si_el_lado_esta_libre_mantiene_el_giro_y_la_camara_le_sigue(self) -> None:
        explorer = make()
        open_dodge(explorer)
        planned = step(explorer, 0.2, BLIND).camera[0]  # type: ignore[index]
        turn = next(c for c in (step(explorer, 0.1 * i, SEEN_FREE) for i in range(2, 30)) if c.action == "GIRAR")
        self.assertGreater(turn.steer_deg * planned, 0.0)
        self.assertGreater(turn.camera[0] * planned, 0.0)  # type: ignore[index]

    def test_sin_vista_concluyente_el_giro_hacia_delante_va_mas_despacio(self) -> None:
        explorer = make()
        open_dodge(explorer)
        blind_turn = next(c for c in (step(explorer, 0.1 * i, SEEN_FREE) for i in range(2, 30)) if c.action == "GIRAR")
        slow = make()
        open_dodge(slow)
        unknown = next(c for c in (step(slow, 0.1 * i, BLIND) for i in range(2, 30)) if c.action == "GIRAR")
        self.assertLess(unknown.speed, blind_turn.speed)

    def test_con_ultrasonido_bueno_no_mira_ni_para_si_el_obstaculo_esta_lejos(self) -> None:
        explorer = make()
        explorer.step(ExploreInputs(0.0, FAR_BLOCKED, None, False))
        cmd = explorer.step(ExploreInputs(0.1, FAR_BLOCKED, None, False))  # confirma el bloqueo
        self.assertEqual((cmd.state, cmd.action), ("ESQUIVAR", "PARAR"))
        nxt = explorer.step(ExploreInputs(0.2, FAR_BLOCKED, None, False))
        self.assertEqual(nxt.action, "GIRAR")  # sin espera inicial: giro enseguida
        self.assertIsNone(nxt.camera)


class BlindCloseTests(unittest.TestCase):
    def test_sin_ultrasonido_y_camara_llena_de_obstaculo_retrocede_en_vez_de_girar_hacia_delante(self) -> None:
        explorer = make()
        full = ObstacleView(None, "SIN_DATO", VisionAssessment(True, 0.95, None, "t"), None, "BLOQUEADO", 0.0, "t")
        cmds = [step(explorer, 0.1 * i, full) for i in range(12)]
        self.assertTrue(any(c.action == "RETROCEDER" for c in cmds))
        first_turn = next((i for i, c in enumerate(cmds) if c.action == "GIRAR"), len(cmds))
        self.assertTrue(all(c.speed == 0.0 for c in cmds[:first_turn] if c.action == "GIRAR"))


class NoStandingStillTests(unittest.TestCase):
    def test_pegado_y_sin_presupuesto_atras_repta_en_vez_de_esperar_parado(self) -> None:
        explorer = Explorer(ExploreConfig(max_back_budget_s=0.0), rng=random.Random(3))
        close = ObstacleView(12.0, "OK", None, None, "BLOQUEADO", 0.0, "cerca")
        cmds = [explorer.step(ExploreInputs(0.1 * i, close, None, False)) for i in range(0, 12)]
        turns = [c for c in cmds if c.action == "GIRAR"]
        self.assertTrue(turns)
        self.assertTrue(all(c.speed > 0.0 for c in turns))
        self.assertFalse(any(c.action == "RETROCEDER" for c in cmds))

    def test_con_precipicio_y_sin_atras_sigue_sin_avanzar(self) -> None:
        explorer = Explorer(ExploreConfig(max_back_budget_s=0.0), rng=random.Random(3))
        cliff = ObstacleView(80.0, "OK", None, "precipicio", "BLOQUEADO", 0.0, "precipicio")
        cmds = [explorer.step(ExploreInputs(0.1 * i, cliff, None, False)) for i in range(0, 12)]
        self.assertTrue(all(c.speed == 0.0 for c in cmds if c.action == "GIRAR"))


class UnstickBackTests(unittest.TestCase):
    def _back_runs(self, until: float = 40.0, **kwargs: object) -> list[float]:
        explorer = Explorer(ExploreConfig(**kwargs), rng=random.Random(3))  # type: ignore[arg-type]
        free = ObstacleView(200.0, "OK", None, None, "LIBRE", 1.0, "libre")
        runs, current, t = [], 0.0, 0.0
        while t < until:
            cmd = explorer.step(ExploreInputs(t, free, None, False, stuck_hint=(t % 5.0 < 0.1)))
            if cmd.action == "RETROCEDER":
                current += 0.1
            elif current:
                runs.append(round(current, 1))
                current = 0.0
            t += 0.1
        return runs

    def test_sin_avance_confirmado_suelta_con_tramos_de_1s_y_nunca_2s_seguidos(self) -> None:
        runs = self._back_runs()
        self.assertTrue(runs)
        self.assertLessEqual(max(runs), 1.1)  # MAX_BACK_S (+ un ciclo de 0,1 s)
        self.assertGreaterEqual(sum(runs[:2]), 2.0)  # dos tramos de 1 s (con parada) suman lo que pide una rueda trabada

    def test_el_presupuesto_de_soltarse_es_el_unico_y_esta_acotado_por_ventana(self) -> None:
        runs = self._back_runs(until=28.0, stuck_window_s=30.0, max_back_budget_s=2.0, unstick_budget_s=99.0)
        self.assertLessEqual(sum(runs), 2.3)  # manda max_back_budget_s: ya no hay presupuesto propio

    def test_forced_dodge_nunca_retrocede(self) -> None:
        explorer = make()
        free = ObstacleView(200.0, "OK", None, None, "LIBRE", 1.0, "libre")
        cmds = [explorer.step(ExploreInputs(0.1 * i, free, None, False, forced_dodge=True, stuck_hint=True))
                for i in range(30)]
        self.assertFalse(any(c.action == "RETROCEDER" for c in cmds))


if __name__ == "__main__":
    unittest.main()
