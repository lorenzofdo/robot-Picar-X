"""Seguridad física del Explorer: marcha atrás acotada (S2), AYUDA_NECESARIA (S6), parada breve (S6) y mirar (C6)."""

from __future__ import annotations

import math
import random
import unittest

from robotica.explore import MAX_BACK_S, ExploreConfig, ExploreInputs, Explorer
from robotica.obstacle_fusion import ObstacleView
from robotica.vision_obstacle import VisionAssessment

DT = 0.05
FREE = ObstacleView(200.0, "OK", None, None, "LIBRE", 1.0, "libre")
CLOSE = ObstacleView(12.0, "OK", None, None, "BLOQUEADO", 0.0, "pegado")
CLIFF = ObstacleView(80.0, "OK", None, "precipicio", "BLOQUEADO", 0.0, "precipicio")
BLIND = ObstacleView(None, "SIN_DATO", None, None, "BLOQUEADO", 0.0, "sin ultrasonido")
FULL = ObstacleView(None, "SIN_DATO", VisionAssessment(True, 0.95, None, "t"), None, "BLOQUEADO", 0.0, "t")
NEAR_25 = ObstacleView(25.0, "OK", None, None, "BLOQUEADO", 0.0, "a 25 cm")


def search_cfg(**kw: object) -> ExploreConfig:
    base = dict(max_s=100000.0, max_stuck=6, escalation_rounds=3, stuck_window_s=40.0, stop_cm=30.0, too_close_cm=22.0)
    base.update(kw)
    return ExploreConfig(**base)  # type: ignore[arg-type]


def run(explorer: Explorer, seconds: float, view_at, **extra: object) -> list[tuple[float, object]]:  # noqa: ANN001
    out, t = [], 0.0
    while t < seconds:
        out.append((t, explorer.step(ExploreInputs(t, view_at(t), None, False, **extra))))  # type: ignore[arg-type]
        t += DT
    return out


SCENARIOS = {
    "pegado": lambda t: CLOSE,
    "precipicio": lambda t: CLIFF,
    "ciego_lleno": lambda t: FULL,
    "intermitente": lambda t: CLOSE if (t % 7.0) < 3.0 else FREE,
    "libre_con_stuck": lambda t: FREE,
}


class BackwardInvariantTests(unittest.TestCase):
    def _back_runs(self, cmds: list[tuple[float, object]]) -> list[tuple[float, float]]:
        runs, start, last = [], None, 0.0
        for t, cmd in cmds:
            if cmd.action == "RETROCEDER":  # type: ignore[attr-defined]
                start = t if start is None else start
                last = t + DT
            elif start is not None:
                runs.append((start, last))
                start = None
        if start is not None:
            runs.append((start, last))
        return runs

    def _scenarios(self):  # noqa: ANN202
        for name, view_at in SCENARIOS.items():
            for seed in (1, 2, 3):
                for cfg in (ExploreConfig(max_s=100000.0), search_cfg()):
                    stuck = name == "libre_con_stuck"
                    explorer = Explorer(cfg, rng=random.Random(seed))
                    hint = (lambda t: True) if stuck else (lambda t: None)
                    cmds, t = [], 0.0
                    while t < 300.0:
                        cmds.append((t, explorer.step(ExploreInputs(t, view_at(t), None, False,
                                                                    stuck_hint=hint(t) if t % 6.0 < DT else None))))
                        t += DT
                    yield f"{name}/{seed}/{cfg.stuck_window_s}", cfg, cmds

    def test_marcha_atras_seguida_nunca_pasa_de_max_back_s(self) -> None:
        for label, _cfg, cmds in self._scenarios():
            runs = self._back_runs(cmds)
            for start, end in runs:
                self.assertLessEqual(end - start, MAX_BACK_S + DT + 1e-9, f"{label}: tramo de {end - start:.2f} s")

    def test_entre_dos_tramos_atras_hay_parada_o_giro_de_al_menos_0_25_s(self) -> None:
        for label, _cfg, cmds in self._scenarios():
            runs = self._back_runs(cmds)
            for (_, end), (start, _) in zip(runs, runs[1:]):
                self.assertGreaterEqual(start - end, 0.25 - 1e-9, f"{label}: tramos pegados")

    def test_total_de_marcha_atras_por_ventana_no_pasa_del_presupuesto(self) -> None:
        for label, cfg, cmds in self._scenarios():
            runs = self._back_runs(cmds)
            for start, _ in runs:
                total = sum(min(e, start + cfg.stuck_window_s) - max(s, start) for s, e in runs
                            if e > start and s < start + cfg.stuck_window_s)
                self.assertLessEqual(total, cfg.max_back_budget_s + DT + 1e-9, f"{label}: {total:.2f} s en la ventana")

    def test_rueda_bloqueada_puede_acumular_2_s_con_tramos_de_1_s_y_parada(self) -> None:
        explorer = Explorer(search_cfg(), rng=random.Random(3))
        cmds = run(explorer, 30.0, lambda t: FREE, stuck_hint=True)
        runs = self._back_runs(cmds)
        first = [r for r in runs if r[0] < 8.0]
        self.assertGreaterEqual(len(first), 2)
        self.assertGreaterEqual(sum(e - s for s, e in first), 1.9)

    def test_comando_atras_no_dice_que_retrocede_hasta_2_s(self) -> None:
        explorer = Explorer(search_cfg(), rng=random.Random(3))
        cmds = run(explorer, 10.0, lambda t: CLOSE)
        text = next(c.reason for _, c in cmds if c.action == "RETROCEDER")
        self.assertIn(f"{MAX_BACK_S}", text)


class HelpNeededTests(unittest.TestCase):
    def test_dos_rotaciones_sin_avanzar_terminan_con_ayuda_necesaria(self) -> None:
        explorer = Explorer(search_cfg(max_stuck=2, stuck_window_s=60.0), rng=random.Random(3))
        cmds = run(explorer, 600.0, lambda t: CLOSE, position_cm=(0.0, 0.0))
        end = next((t, c) for t, c in cmds if c.action == "FIN")
        self.assertTrue(end[1].reason.startswith("AYUDA_NECESARIA"), end[1].reason)  # type: ignore[attr-defined]
        self.assertLessEqual(end[0], 120.0)
        speeches = [c.speech for _, c in cmds if c.speech]  # type: ignore[attr-defined]
        self.assertIn("AYUDA_NECESARIA", speeches)
        self.assertNotIn("FIN", speeches)
        self.assertTrue(all(c.action == "FIN" for t, c in cmds if t >= end[0]))  # type: ignore[attr-defined]

    def test_con_progreso_real_nunca_pide_ayuda(self) -> None:
        # Bucle cerrado: bloqueado 6 s de cada 14, el resto avanza (10 cm/s según la orden) y la posición lo refleja.
        explorer = Explorer(search_cfg(max_stuck=2, stuck_window_s=60.0), rng=random.Random(3))
        x, t, cmds = 0.0, 0.0, []
        while t < 600.0:
            cmd = explorer.step(ExploreInputs(t, CLOSE if t % 14.0 < 6.0 else FREE, None, False, position_cm=(x, 0.0)))
            x += 10.0 * DT if cmd.action == "AVANZAR" and cmd.speed > 0 else 0.0
            cmds.append(cmd)
            t += DT
        self.assertFalse([c for c in cmds if c.action == "FIN"])
        self.assertGreater(cmds[-1].recoveries, 10)

    def test_sin_posicion_no_se_decide_ayuda(self) -> None:
        explorer = Explorer(search_cfg(max_stuck=2, stuck_window_s=60.0), rng=random.Random(3))
        cmds = run(explorer, 600.0, lambda t: CLOSE)
        self.assertFalse([c for _, c in cmds if c.action == "FIN"])


class SoftStopTests(unittest.TestCase):
    def test_obstaculo_a_25_cm_para_antes_de_girar(self) -> None:
        explorer = Explorer(search_cfg(), rng=random.Random(3))
        cmds = run(explorer, 3.0, lambda t: NEAR_25)
        dodge_start = next(t for t, c in cmds if c.state == "ESQUIVAR")
        first_turn = next(t for t, c in cmds if c.action == "GIRAR")
        self.assertGreaterEqual(first_turn - dodge_start, 0.2 - 1e-9)


class TurnSpeedTests(unittest.TestCase):
    """S7: un giro que mueve el coche nunca pide menos que ``min_move_speed`` (el runner no lo sube ni lo para);
    solo las fases lentas A PROPÓSITO (reptar, giro a ciegas pegado) quedan por debajo y marcadas ``slow``."""

    def turns(self, view: ObstacleView, **extra: object):  # noqa: ANN202
        explorer = Explorer(search_cfg(), rng=random.Random(3))
        return [c for _, c in run(explorer, 6.0, lambda t: view, **extra) if c.action == "GIRAR"]

    def test_giro_con_obstaculo_delante_va_a_la_velocidad_minima_que_mueve_el_coche(self) -> None:
        turns = [c for c in self.turns(NEAR_25) if c.speed > 0]
        self.assertTrue(turns)
        for c in turns:
            self.assertGreaterEqual(c.speed, ExploreConfig().min_move_speed - 1e-9)
            self.assertFalse(c.slow)

    def test_giro_con_vista_degradada_sin_obstaculo_no_es_lento(self) -> None:
        free_blind = ObstacleView(None, "SIN_DATO", None, None, "LIBRE", 1.0, "sin eco")
        explorer = Explorer(search_cfg(), rng=random.Random(3))
        cmds = run(explorer, 6.0, lambda t: BLIND if t < 0.2 else free_blind, range_degraded=True)
        turns = [c for _, c in cmds if c.action == "GIRAR" and c.speed > 0]
        self.assertTrue(turns)
        self.assertTrue(all(c.speed >= ExploreConfig().min_move_speed - 1e-9 and not c.slow for c in turns))

    def test_reptar_pegado_sin_marcha_atras_va_a_la_velocidad_minima_que_mueve(self) -> None:
        explorer = Explorer(search_cfg(max_back_budget_s=0.0), rng=random.Random(3))
        view = ObstacleView(18.0, "OK", None, None, "BLOQUEADO", 0.0, "a 18 cm")
        turns = [c for _, c in run(explorer, 6.0, lambda t: view) if c.action == "GIRAR" and c.speed > 0]
        self.assertTrue(turns)  # no se queda parado hasta que vuelva el presupuesto de marcha atrás
        self.assertTrue(all(abs(c.speed - ExploreConfig().min_move_speed) < 1e-9 and not c.slow for c in turns))

    def test_giro_a_ciegas_con_obstaculo_pegado_es_lento_y_esta_marcado(self) -> None:
        explorer = Explorer(search_cfg(), rng=random.Random(3))
        cmds = run(explorer, 6.0, lambda t: BLIND, range_degraded=True)
        turns = [c for _, c in cmds if c.action == "GIRAR" and c.speed > 0]
        self.assertTrue(turns)
        self.assertTrue(all(c.slow and c.speed < ExploreConfig().min_move_speed for c in turns))


class FootprintBackTests(unittest.TestCase):
    """B: marcha atrás POR LA HUELLA (corredor ya recorrido de frente, últimos 60 s) no gasta el presupuesto de 3 s."""

    SPEED = 10.0  # cm/s simulados hacia delante y hacia atrás

    def drive(self, seconds: float, view_at, *, cfg: ExploreConfig | None = None, moving=lambda t: True,
              **extra: object):  # noqa: ANN202
        """Bucle cerrado en línea recta por +x: la posición sigue a las órdenes (si ``moving``)."""
        explorer = Explorer(cfg or search_cfg(), rng=random.Random(3))
        x, t, out = 0.0, 0.0, []
        while t < seconds:
            cmd = explorer.step(ExploreInputs(t, view_at(t), None, False, position_cm=(x, 0.0), heading_deg=0.0,
                                              **extra))  # type: ignore[arg-type]
            if moving(t):
                if cmd.action == "AVANZAR" and cmd.speed > 0:
                    x += self.SPEED * DT
                elif cmd.action == "RETROCEDER":
                    x -= self.SPEED * DT
            out.append((t, cmd))
            t += DT
        return out

    @staticmethod
    def runs(cmds):  # noqa: ANN001, ANN205
        runs, start, last = [], None, 0.0
        for t, cmd in cmds:
            if cmd.action == "RETROCEDER":
                start = t if start is None else start
                last = t + DT
            elif start is not None:
                runs.append((start, last))
                start = None
        if start is not None:
            runs.append((start, last))
        return runs

    def test_la_huella_no_consume_el_presupuesto(self) -> None:
        cmds = self.drive(60.0, lambda t: FREE if t < 25.0 else CLOSE)
        runs = self.runs([c for c in cmds if c[0] >= 25.0])
        self.assertGreater(sum(e - s for s, e in runs), 3.0 + DT)  # más que el presupuesto: iba por donde ya pasó
        self.assertTrue(all(e - s <= MAX_BACK_S + DT + 1e-9 for s, e in runs))
        self.assertTrue(all(b - a >= 0.25 - 1e-9 for (_, a), (b, _) in zip(runs, runs[1:])))

    def test_funciona_con_presupuesto_cero_si_hay_huella(self) -> None:
        cmds = self.drive(40.0, lambda t: FREE if t < 25.0 else CLOSE, cfg=search_cfg(max_back_budget_s=0.0))
        self.assertTrue(self.runs([c for c in cmds if c[0] >= 25.0]))

    def test_fuera_de_la_huella_si_consume_presupuesto(self) -> None:
        # Sin historial (el robot no ha avanzado): solo vale el presupuesto de 3 s.
        cmds = self.drive(35.0, lambda t: CLOSE, moving=lambda t: False)  # dentro de una ventana de 40 s
        total = sum(e - s for s, e in self.runs(cmds))
        self.assertLessEqual(total, 3.0 + 2 * DT)
        none = self.drive(30.0, lambda t: CLOSE, cfg=search_cfg(max_back_budget_s=0.0), moving=lambda t: False)
        self.assertFalse(self.runs(none))

    def test_la_huella_caduca(self) -> None:
        def view_at(t: float) -> ObstacleView:
            return FREE if t < 20.0 or t > 100.0 else FREE  # sin obstáculo hasta 100 s
        explorer = Explorer(search_cfg(max_back_budget_s=0.0), rng=random.Random(3))
        x, t, cmds = 0.0, 0.0, []
        while t < 125.0:
            view = CLOSE if t >= 100.0 else FREE
            moving = t < 20.0  # avanza 20 s y luego se queda parado (la huella se queda sin renovar)
            cmd = explorer.step(ExploreInputs(t, view, None, False, position_cm=(x, 0.0), heading_deg=0.0))
            if moving and cmd.action == "AVANZAR" and cmd.speed > 0:
                x += self.SPEED * DT
            cmds.append((t, cmd))
            t += DT
        # a los 100 s la huella tiene >60 s: sin presupuesto no hay marcha atrás
        self.assertFalse(self.runs([c for c in cmds if c[0] >= 100.0]))
        # justo tras avanzar (huella reciente) sí la habría habido
        recent = self.drive(40.0, lambda t: FREE if t < 15.0 else CLOSE, cfg=search_cfg(max_back_budget_s=0.0))
        self.assertTrue(self.runs([c for c in recent if c[0] >= 15.0]))

    def test_con_precipicio_solo_se_retrocede_por_la_huella(self) -> None:
        none = self.drive(30.0, lambda t: CLIFF, moving=lambda t: False)  # sin huella: nada atrás ni con presupuesto
        self.assertFalse(self.runs(none))
        cmds = self.drive(60.0, lambda t: FREE if t < 20.0 else CLIFF)
        self.assertTrue(self.runs([c for c in cmds if c[0] >= 20.0]))  # con huella sí: por donde ya pasó

    def test_forced_dodge_nunca_retrocede_ni_por_la_huella(self) -> None:
        cmds = self.drive(40.0, lambda t: FREE if t < 20.0 else CLOSE, forced_dodge=True)
        self.assertFalse(self.runs(cmds))

    def test_la_marcha_atras_por_la_huella_va_recta_y_no_se_sale_del_corredor(self) -> None:
        cmds = self.drive(40.0, lambda t: FREE if t < 20.0 else CLOSE)
        backs = [c for t, c in cmds if c.action == "RETROCEDER" and t >= 20.0]
        self.assertTrue(backs)
        self.assertTrue(all(abs(c.steer_deg) < 1e-9 for c in backs))


class CurvedFootprintBackTests(unittest.TestCase):
    """Con el morro girado respecto al rastro, la marcha atrás por la huella también se recorre hacia atrás, sin gastar presupuesto, dirigiendo la marcha atrás."""

    WHEELBASE = 9.5

    def drive_arc(self, budget: float):  # noqa: ANN202
        explorer = Explorer(search_cfg(max_back_budget_s=budget), rng=random.Random(3))
        x = y = heading = 0.0
        steer_in, t, backs, turned = 0.0, 0.0, [], False
        while t < 40.0:
            if t >= 6.0 and not turned:
                heading, turned = 45.0, True  # una esquiva giró el morro: el rastro queda detrás, en diagonal
            view = FREE if t < 6.0 else CLOSE
            cmd = explorer.step(ExploreInputs(t, view, None, False, position_cm=(x, y), heading_deg=heading))
            ds = 0.0
            if cmd.action == "AVANZAR" and cmd.speed > 0 and t < 6.0:
                ds, steer = 10.0 * DT, steer_in
            elif cmd.action == "RETROCEDER":
                ds, steer = -10.0 * DT, cmd.steer_deg
                backs.append((t, cmd))
            if ds:
                dtheta = ds * math.tan(math.radians(steer)) / self.WHEELBASE
                mid = math.radians(heading) + dtheta / 2.0
                x, y, heading = x + ds * math.cos(mid), y + ds * math.sin(mid), heading + math.degrees(dtheta)
            t += DT
        return backs

    def test_marcha_atras_por_huella_con_morro_girado_sigue_recta_y_es_gratis(self) -> None:
        backs = self.drive_arc(budget=0.0)
        self.assertTrue(backs)
        self.assertTrue(all(c.back_free for _, c in backs))
        self.assertTrue(all(abs(c.steer_deg) < 1e-9 for _, c in backs))  # por ahora solo recta (ver FOOTPRINT_STEERS)


class BackFreeFlagTests(unittest.TestCase):
    """``ExploreCommand.back_free``: True solo en la marcha atrás por la huella (no consume presupuesto)."""

    def test_por_la_huella_marca_back_free_y_fuera_de_ella_no(self) -> None:
        helper = FootprintBackTests()
        cmds = helper.drive(40.0, lambda t: FREE if t < 20.0 else CLOSE)
        backs = [c for t, c in cmds if c.action == "RETROCEDER" and t >= 20.0]
        self.assertTrue(backs)
        self.assertTrue(all(c.back_free and "por la huella" in c.reason for c in backs))
        blind = helper.drive(10.0, lambda t: CLOSE, moving=lambda t: False)
        budget_backs = [c for _, c in blind if c.action == "RETROCEDER"]
        self.assertTrue(budget_backs)
        self.assertTrue(all(not c.back_free for c in budget_backs))

    def test_las_ordenes_que_no_son_marcha_atras_nunca_son_back_free(self) -> None:
        cmds = FootprintBackTests().drive(40.0, lambda t: FREE if t < 20.0 else CLOSE)
        self.assertTrue(all(not c.back_free for _, c in cmds if c.action != "RETROCEDER"))


class LookDwellTests(unittest.TestCase):
    def test_no_decide_el_lado_antes_de_que_la_camara_lleve_look_s_mirando(self) -> None:
        for view, budget in ((BLIND, 3.0), (FULL, 3.0), (CLOSE, 0.0)):
            cfg = ExploreConfig(max_s=100000.0, max_back_budget_s=budget)
            explorer = Explorer(cfg, rng=random.Random(3))
            cmds = run(explorer, 4.0, lambda t, v=view: v, range_degraded=True)
            look_start = next(t for t, c in cmds if c.camera is not None and abs(c.camera[0]) > 10.0)
            turn = next(t for t, c in cmds if c.action == "GIRAR")
            self.assertGreaterEqual(turn - look_start, cfg.look_s - 1e-9)


if __name__ == "__main__":
    unittest.main()
