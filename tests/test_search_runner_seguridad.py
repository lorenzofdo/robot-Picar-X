"""Seguridad física del SearchRunner: precipicio (S4), velocidades lentas (S7), batería sin dato (S9), árbitro (S10),
AYUDA_NECESARIA (S6), razones de la vuelta (C3) y montaje de la vuelta (C4)."""

from __future__ import annotations

import random
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from robotica.battery_watch import BatteryLevel
from robotica.explore import (A_ADVANCE, A_BACK, A_STOP, A_TURN, S_DODGE, S_END, ExploreCommand, ExploreConfig)
from robotica.search_homing import FAIL_INTERNAL, FAIL_NO_PLAN, FAIL_TIMEOUT
from robotica.search_runner import SearchConfig
from robotica.search_types import HomingConfig
from test_search_runner import Drive, make_runner
from test_search_runner_home import battery, build


def cmd(action: str, speed: float, *, slow: bool = False, state: str = "AVANZAR", steer: float = 0.0) -> ExploreCommand:
    return ExploreCommand(action, speed, steer, None, state, "test", slow=slow)


def moves(drive: Drive) -> list[tuple[str, float]]:
    return [c for c in drive.calls if c[0] in "FB"]


class CliffInterlockTests(unittest.TestCase):
    def test_con_precipicio_cualquier_orden_que_no_sea_parar_o_retroceder_es_parar(self) -> None:
        for action in (A_ADVANCE, A_TURN):
            for state in ("AVANZAR", S_DODGE, "VOLVER_SALIDA"):
                runner, drive, *_ = make_runner()
                runner._cliff_active = True  # noqa: SLF001
                runner._apply(cmd(action, 0.4, state=state))  # noqa: SLF001
                self.assertFalse(moves(drive), (action, state))
                self.assertEqual(drive.calls[-1], ("S", 0.0))

    def test_con_precipicio_la_marcha_atras_si_se_permite(self) -> None:
        runner, drive, *_ = make_runner()
        runner._cliff_active = True  # noqa: SLF001
        runner._apply(cmd(A_BACK, 0.3, state=S_DODGE))  # noqa: SLF001
        self.assertEqual(moves(drive), [("B", 0.3)])

    def test_sin_precipicio_se_mueve_normal(self) -> None:
        runner, drive, *_ = make_runner()
        runner._apply(cmd(A_ADVANCE, 0.4))  # noqa: SLF001
        self.assertEqual(moves(drive), [("F", 0.4)])

    def test_el_guardian_recibe_el_precipicio_del_ciclo(self) -> None:
        from test_search_runner import _StopCliff
        runner, drive, *_ = make_runner(lambda: 200.0, cliff=_StopCliff(), read_grayscale=lambda: (0, 0, 0), max_s=2.0)
        with mock.patch.object(runner._guard, "review", wraps=runner._guard.review) as review:  # noqa: SLF001
            runner.run()
        self.assertTrue(review.call_args_list)
        self.assertTrue(all(call.kwargs.get("cliff") is True for call in review.call_args_list))
        self.assertFalse([c for c in drive.calls if c[0] == "F"])


class SlowSpeedTests(unittest.TestCase):
    def test_fase_lenta_a_proposito_se_para_en_vez_de_subir_a_min_drive(self) -> None:
        for action, speed in ((A_ADVANCE, 0.1), (A_TURN, 0.15), (A_TURN, 0.18)):
            runner, drive, *_ = make_runner()
            runner._apply(cmd(action, speed, slow=True))  # noqa: SLF001
            self.assertFalse(moves(drive), (action, speed))

    def test_avance_de_crucero_lento_sube_a_min_drive(self) -> None:
        runner, drive, *_ = make_runner()
        runner._apply(cmd(A_ADVANCE, 0.12))  # noqa: SLF001
        self.assertEqual(moves(drive), [("F", runner._cfg.min_drive)])  # noqa: SLF001

    def test_giro_lento_sin_marcar_tambien_se_para(self) -> None:
        runner, drive, *_ = make_runner()
        runner._apply(cmd(A_TURN, 0.1))  # noqa: SLF001
        self.assertFalse(moves(drive))

    def test_giro_normal_y_velocidades_altas_no_cambian(self) -> None:
        runner, drive, *_ = make_runner()
        runner._apply(cmd(A_TURN, 0.3))  # noqa: SLF001
        runner._apply(cmd(A_ADVANCE, 0.5))  # noqa: SLF001
        self.assertEqual(moves(drive), [("F", 0.3), ("F", 0.5)])

    def test_la_odometria_y_el_monitor_ven_lo_mismo_que_los_motores(self) -> None:
        runner, *_ = make_runner()
        self.assertEqual(runner._applied_percent(cmd(A_ADVANCE, 0.1, slow=True)), 0.0)  # noqa: SLF001
        self.assertAlmostEqual(runner._applied_percent(cmd(A_ADVANCE, 0.12)), 20.0)  # noqa: SLF001


class ArbiterRecheckTests(unittest.TestCase):
    def test_se_vuelve_a_comprobar_el_arbitro_justo_antes_de_mover(self) -> None:
        for action in (A_ADVANCE, A_BACK, A_TURN):
            runner, drive, *_ = make_runner()
            answers = iter([False, True, True, True])
            runner._arbiter = lambda: next(answers, True)  # type: ignore[assignment]  # noqa: SLF001
            runner._apply(cmd(action, 0.3))  # noqa: SLF001
            self.assertFalse(moves(drive), action)
            self.assertEqual(drive.calls[-1], ("S", 0.0))


class BatteryNoDataTests(unittest.TestCase):
    def fast(self, runner, **kw):  # noqa: ANN001, ANN201
        runner._cfg = replace(runner._cfg, battery_nodata_s=10.0, **kw)  # noqa: SLF001

    def test_sin_dato_mas_de_n_segundos_tras_haber_tenido_dato_vuelve_a_la_salida(self) -> None:
        readings = iter([battery(BatteryLevel.OK)] * 3)
        runner, _, voice, _, _, logs = build(max_s=600.0, battery_state=lambda: next(readings, None))
        self.fast(runner)
        outcome = runner.run()
        self.assertEqual(runner.stats.home_reason, "BATERIA_SIN_DATO")
        self.assertEqual(voice.events.count("BATERIA_SIN_DATO"), 1)
        self.assertIn("VUELTA_SALIDA", voice.events)
        self.assertTrue(outcome.startswith(("DONE:EN_SALIDA", "FIN:SALIDA_NO_ENCONTRADA")), outcome)

    def test_sin_dato_desde_el_arranque_cuenta_si_el_preflight_no_la_omitio(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=600.0, battery_state=lambda: None)
        self.fast(runner)
        runner.run()
        self.assertEqual(runner.stats.home_reason, "BATERIA_SIN_DATO")

    def test_sin_dato_desde_el_arranque_no_cuenta_si_la_bateria_se_omitio(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=40.0, battery_state=lambda: None, homing=HomingConfig(enabled=False))
        self.fast(runner, battery_required=False)
        outcome = runner.run()
        self.assertTrue(outcome.startswith("FIN:TIEMPO_AGOTADO"), outcome)
        self.assertNotIn("BATERIA_SIN_DATO", voice.events)

    def test_un_dato_intermedio_reinicia_la_cuenta(self) -> None:
        pattern = iter(([None] * 3 + [battery(BatteryLevel.OK)]) * 100)
        runner, _, voice, _, _, _ = build(max_s=60.0, battery_state=lambda: next(pattern),
                                          homing=HomingConfig(enabled=False))
        self.fast(runner)  # 10 s: con un dato cada 4 lecturas (8 s) nunca se alcanza
        runner.run()
        self.assertNotIn("BATERIA_SIN_DATO", voice.events)

    def test_sin_lector_no_aplica(self) -> None:
        runner, _, voice, _, _, _ = build(max_s=40.0, homing=HomingConfig(enabled=False))
        self.fast(runner)
        self.assertTrue(runner.run().startswith("FIN:TIEMPO_AGOTADO"))

    def test_config_invalida(self) -> None:
        with self.assertRaises(ValueError):
            SearchConfig(battery_nodata_s=0.0)


class HelpNeededTests(unittest.TestCase):
    class Stub:
        def __init__(self) -> None:
            self.inputs: list[object] = []

        def step(self, inputs: object) -> ExploreCommand:
            self.inputs.append(inputs)
            if len(self.inputs) < 4:
                return cmd(A_ADVANCE, 0.3)
            return ExploreCommand(S_END, 0.0, 0.0, None, S_END, "AYUDA_NECESARIA: no consigo salir",
                                  speech="AYUDA_NECESARIA")

    def test_ayuda_necesaria_termina_sin_volver_y_habla_una_vez(self) -> None:
        runner, drive, _, voice, *_ = make_runner(max_s=600.0)
        stub = self.Stub()
        runner._explorer = stub  # noqa: SLF001
        runner._cfg = replace(runner._cfg, homing=HomingConfig(enabled=True))  # noqa: SLF001
        outcome = runner.run()
        self.assertTrue(outcome.startswith("FIN:AYUDA_NECESARIA"), outcome)
        self.assertEqual(voice.events.count("AYUDA_NECESARIA"), 1)
        self.assertNotIn("FIN", voice.events)
        self.assertNotIn("VUELTA_SALIDA", voice.events)
        self.assertEqual(drive.calls[-1], ("S", 0.0))

    def test_el_runner_da_al_explorer_la_posicion_estimada(self) -> None:
        runner, *_ = make_runner(max_s=600.0)
        stub = self.Stub()
        runner._explorer = stub  # noqa: SLF001
        runner.run()
        self.assertTrue(all(i.position_cm is not None and len(i.position_cm) == 2 for i in stub.inputs))  # type: ignore[attr-defined]


class ForgetKeepsBodyMarginTests(unittest.TestCase):
    def test_olvidar_memoria_no_borra_lo_que_esta_pegado_al_chasis(self) -> None:
        runner, *_ = make_runner()
        pose = (0.0, 0.0, 0.0)
        for x in (12.0, 20.0, 45.0):
            runner._guard.memory.add(0.0, x, 0.0, ttl_s=100.0)  # noqa: SLF001
        forget = ExploreCommand(A_STOP, 0.0, 0.0, None, S_DODGE, "olvido", clear_memory=True)
        runner._after_command(forget, SimpleNamespace(distance_cm=None, cliff=None), pose)  # noqa: SLF001
        kept = sorted(runner._guard.memory.points(0.0))  # noqa: SLF001
        self.assertEqual(kept, [(12.0, 0.0), (20.0, 0.0)])


class HomeReasonAndSetupTests(unittest.TestCase):
    def test_el_fallo_interno_no_se_etiqueta_sin_ruta(self) -> None:
        runner, *_ = make_runner()
        self.assertIn("FALLO_INTERNO", runner._finish_home(FAIL_INTERNAL))  # noqa: SLF001
        self.assertIn("SIN_RUTA", runner._finish_home(FAIL_NO_PLAN))  # noqa: SLF001
        self.assertIn("TIEMPO_DE_VUELTA", runner._finish_home(FAIL_TIMEOUT))  # noqa: SLF001

    def test_begin_home_para_los_motores_antes_de_montar_aunque_el_montaje_falle(self) -> None:
        runner, drive, *_ = build(max_s=600.0)[:3] + (None,)  # type: ignore[misc]
        stops: list[str] = []
        runner.emergency_stop = lambda: stops.append("stop") or True  # type: ignore[method-assign]
        with mock.patch("robotica.search_runner.HomeNavigator", side_effect=RuntimeError("roto")):
            self.assertFalse(runner._begin_home(0.0, "TIEMPO_AGOTADO", ""))  # noqa: SLF001
        self.assertEqual(stops, ["stop"])

    def test_si_el_montaje_falla_con_bateria_baja_no_reintenta_y_termina_ordenado(self) -> None:
        runner, drive, voice, _, _, _ = build(max_s=600.0, battery_state=lambda: battery(BatteryLevel.BAJA, 6.9))
        with mock.patch("robotica.search_runner.HomeNavigator", side_effect=RuntimeError("roto")) as nav:
            outcome = runner.run()
        self.assertEqual(nav.call_count, 1)  # un solo intento: «vuelta imposible»
        self.assertEqual(outcome, "FIN:BATERIA_BAJA_SIN_VUELTA")
        self.assertEqual(drive.calls[-1], ("S", 0.0))
        self.assertIn("BATERIA_SIN_VUELTA", voice.events)  # fin con su propio evento (antes SALIDA_NO_ENCONTRADA)
        self.assertNotIn("SALIDA_NO_ENCONTRADA", voice.events)

    def test_con_la_vuelta_desactivada_y_bateria_baja_se_termina_ordenado(self) -> None:
        runner, drive, voice, _, _, _ = build(max_s=600.0, battery_state=lambda: battery(BatteryLevel.BAJA, 6.9),
                                              homing=HomingConfig(enabled=False))
        self.assertEqual(runner.run(), "FIN:BATERIA_BAJA_SIN_VUELTA")
        self.assertEqual(drive.calls[-1], ("S", 0.0))

    def test_peticion_externa_con_montaje_roto_no_reintenta_cada_ciclo(self) -> None:
        runner, *_ = build(max_s=30.0, home_requested=lambda: True)
        with mock.patch("robotica.search_runner.HomeNavigator", side_effect=RuntimeError("roto")) as nav:
            outcome = runner.run()
        self.assertEqual(nav.call_count, 1)
        self.assertTrue(outcome.startswith("FIN:"), outcome)


if __name__ == "__main__":
    unittest.main()
