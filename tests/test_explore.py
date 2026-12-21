"""Pruebas de la máquina de estados del explorador."""

from __future__ import annotations

import random
import unittest
from dataclasses import replace

from robotica.explore import ExploreCommand, ExploreConfig, ExploreInputs, Explorer
from robotica.obstacle_fusion import ObstacleView
from robotica.vision_obstacle import VisionAssessment


def view(verdict: str = "LIBRE", factor: float = 1.0, side: str | None = None,
         cliff: str | None = None, distance: float | None = None) -> ObstacleView:
    if distance is None:
        distance = 5.0 if verdict == "BLOQUEADO" else 200.0  # 5 cm: bloqueo inmediato (< stop_cm/2)
    vision = VisionAssessment(verdict == "BLOQUEADO", 0.0, side, "t") if side else None
    return ObstacleView(distance, "OK", vision, cliff, verdict, factor, "test")


FREE = view()
BLOCKED = view("BLOQUEADO", 0.0)
DUBIOUS = view("BLOQUEADO", 0.0, distance=15.0)  # sin confirmar: pide 2 ciclos


def inputs(now: float, v: ObstacleView = FREE, residue: str | None = None, ack: bool = False,
           hint: float | None = None) -> ExploreInputs:
    return ExploreInputs(now=now, view=v, residue=residue, ack_pending=ack, progress_hint=hint)


def make(**kwargs: object) -> Explorer:
    return Explorer(ExploreConfig(**kwargs), rng=random.Random(7))  # type: ignore[arg-type]


def run_until(explorer: Explorer, start: float, v: ObstacleView, state: str, limit: float = 10.0,
              dt: float = 0.1):  # noqa: ANN201
    t = start
    while t < start + limit:
        cmd = explorer.step(inputs(t, v))
        if cmd.state == state:
            return t, cmd
        t += dt
    raise AssertionError(f"no se llegó a {state}")


class AdvanceTests(unittest.TestCase):
    def test_avanza_con_velocidad_ajustada_por_factor(self) -> None:
        explorer = make(cruise=0.5)
        cmd = explorer.step(inputs(0.0, view("LENTO", 0.4)))
        self.assertEqual((cmd.action, cmd.state), ("AVANZAR", "AVANZAR"))
        self.assertAlmostEqual(cmd.speed, 0.2)
        self.assertTrue(cmd.reason)

    def test_barrido_de_camara_acotado_y_vaiven(self) -> None:
        explorer = make()
        pans, tilts = [], []
        for i in range(120):
            cmd = explorer.step(inputs(i * 0.1))
            pans.append(cmd.camera[0])  # type: ignore[index]
            tilts.append(cmd.camera[1])  # type: ignore[index]
        # El barrido es corto (8 grados) a propósito: la visión de obstáculos tiene que mirar al frente.
        self.assertTrue(all(-8.0 <= p <= 8.0 for p in pans))
        self.assertLess(min(pans), -5.0)
        self.assertGreater(max(pans), 5.0)
        self.assertEqual(len(set(tilts)), 1)
        self.assertLess(tilts[0], 0.0)

    def test_direccion_siempre_en_rango_y_hay_giros_suaves(self) -> None:
        explorer = make()
        steers = {explorer.step(inputs(i * 0.1)).steer_deg for i in range(400)}
        self.assertTrue(all(-30.0 <= s <= 30.0 for s in steers))
        self.assertIn(0.0, steers)
        self.assertGreater(len(steers), 1)

    def test_es_determinista(self) -> None:
        a, b = make(), make()
        for i in range(100):
            self.assertEqual(a.step(inputs(i * 0.1)), b.step(inputs(i * 0.1)))


class CarLikeDodgeTests(unittest.TestCase):
    """Un coche no gira parado: marcha atrás con la dirección contraria o giro hacia delante."""

    def test_retroceso_usa_la_direccion_contraria_al_giro(self) -> None:
        explorer = make(back_s=0.4, stop_s=0.2)
        explorer.step(inputs(0.0))
        blocked = view("BLOQUEADO", 0.0, side="DERECHA")  # pegado (5 cm): empieza marcha atrás
        explorer.step(inputs(1.0, blocked))
        back = explorer.step(inputs(1.3, blocked))
        self.assertEqual(back.action, "RETROCEDER")
        self.assertLess(back.steer_deg, 0.0)  # girará a la derecha: atrás con la dirección a la izquierda

    def test_obstaculo_lejano_se_esquiva_girando_hacia_delante(self) -> None:
        explorer = make(stop_s=0.2)
        explorer.step(inputs(0.0))
        far_block = view("BLOQUEADO", 0.0, side="IZQUIERDA", distance=30.0)
        explorer.step(inputs(1.0, far_block))
        self.assertEqual(explorer.step(inputs(1.0, far_block)).action, "PARAR")
        turn = explorer.step(inputs(1.3, far_block))
        self.assertEqual(turn.action, "GIRAR")
        self.assertGreater(turn.speed, 0.0)  # avanza despacio mientras gira: no se queda clavado

    def test_marcha_atras_acotada_por_esquiva(self) -> None:
        explorer = make(back_s=5.0)
        explorer.step(inputs(0.0))
        t, run, longest = 1.0, 0.0, 0.0
        while t < 8.0:
            cmd = explorer.step(inputs(t, BLOCKED if t < 6.0 else FREE))
            run = run + 0.05 if cmd.action == "RETROCEDER" else 0.0
            longest = max(longest, run)
            t += 0.05
        self.assertLessEqual(longest, 1.0 + 0.1)  # nunca más de MAX_BACK_S seguidos (los rebacks llevan un giro antes)

    def test_sin_progreso_sin_causa_visible_retrocede_y_cambia_de_lado(self) -> None:
        explorer = make(progress_s=2.0, stop_s=0.1)
        far = view(distance=100.0)
        t, signs, backs = 0.0, [], 0
        while t < 40.0 and len(signs) < 2:
            cmd = explorer.step(inputs(t, far))
            backs += cmd.action == "RETROCEDER"
            if cmd.action == "GIRAR":
                signs.append(cmd.steer_deg > 0)
                while explorer.step(inputs(t, far)).state == "ESQUIVAR":
                    t += 0.1
            t += 0.1
        self.assertGreaterEqual(backs, 1)
        self.assertEqual(len(signs), 2)
        self.assertNotEqual(signs[0], signs[1])

    def test_separarse_de_lo_que_se_ve_a_un_lado_sin_parar(self) -> None:
        explorer = make()
        side = ObstacleView(200.0, "OK", VisionAssessment(False, 0.0, None, "t", left=0.0, right=0.5),
                            None, "LIBRE", 1.0, "t")
        cmd = explorer.step(inputs(0.0, side))
        self.assertEqual(cmd.action, "AVANZAR")
        self.assertLess(cmd.steer_deg, 0.0)  # obstáculo a la derecha: dirección a la izquierda (negativo)


class DodgeTests(unittest.TestCase):
    def test_bloqueo_para_retrocede_y_gira_hacia_side_hint(self) -> None:
        explorer = make(back_s=0.4, stop_s=0.2)
        explorer.step(inputs(0.0))
        blocked = view("BLOQUEADO", 0.0, side="DERECHA")
        cmd = explorer.step(inputs(1.0, blocked))
        self.assertEqual((cmd.state, cmd.action, cmd.speed), ("ESQUIVAR", "PARAR", 0.0))
        cmd = explorer.step(inputs(1.3, blocked))
        self.assertEqual((cmd.state, cmd.action), ("ESQUIVAR", "RETROCEDER"))
        self.assertGreater(cmd.speed, 0.0)
        self.assertLessEqual(cmd.speed, 0.3)
        # Tras el retroceso el obstáculo ya no está pegado (30 cm): se puede girar hacia delante.
        cmd = explorer.step(inputs(1.9, view("BLOQUEADO", 0.0, side="DERECHA", distance=30.0)))
        self.assertEqual((cmd.state, cmd.action), ("ESQUIVAR", "GIRAR"))
        self.assertGreater(cmd.steer_deg, 0.0)  # derecha = positivo

    def test_gira_a_la_izquierda_si_ese_es_el_lado(self) -> None:
        explorer = make()
        explorer.step(inputs(0.0))
        blocked = view("BLOQUEADO", 0.0, side="IZQUIERDA")
        explorer.step(inputs(1.0, blocked))
        _, cmd = run_until(explorer, 1.1, blocked, "ESQUIVAR")
        t = 1.1
        while cmd.action != "GIRAR":
            t += 0.1
            cmd = explorer.step(inputs(t, blocked))
        self.assertLess(cmd.steer_deg, 0.0)

    def test_retroceso_nunca_supera_medio_segundo(self) -> None:
        explorer = make(back_s=5.0)  # la configuración se acota a 0.5 s
        explorer.step(inputs(0.0))
        t, back_time = 1.0, 0.0
        while t < 4.0:
            cmd = explorer.step(inputs(t, BLOCKED if t < 1.01 else FREE))
            if cmd.action == "RETROCEDER":
                back_time += 0.05
            t += 0.05
        self.assertLessEqual(back_time, 0.6)

    def test_lento_no_provoca_esquiva(self) -> None:
        explorer = make()
        cmd = explorer.step(inputs(0.0, view("LENTO", 0.3)))
        self.assertEqual(cmd.state, "AVANZAR")

    def test_sin_side_hint_gira_al_azar_con_tiempo_acotado(self) -> None:
        explorer = make(turn_max_s=2.0)
        explorer.step(inputs(0.0))
        t, turning = 1.0, 0.0
        sign = set()
        while t < 8.0:
            cmd = explorer.step(inputs(t, BLOCKED if t < 1.05 else FREE))
            if cmd.action == "GIRAR":
                turning += 0.1
                sign.add(cmd.steer_deg > 0)
            t += 0.1
        self.assertEqual(len(sign), 1)
        self.assertLessEqual(turning, 2.2)
        self.assertEqual(explorer.step(inputs(t)).state, "AVANZAR")

    def test_tras_esquivar_vuelve_a_avanzar(self) -> None:
        explorer = make()
        explorer.step(inputs(0.0))
        explorer.step(inputs(1.0, BLOCKED))
        t = 1.1
        while explorer.step(inputs(t)).state == "ESQUIVAR":
            t += 0.1
            self.assertLess(t, 10.0)
        self.assertEqual(explorer.step(inputs(t)).state, "AVANZAR")


class InspectAndWaitTests(unittest.TestCase):
    def test_candidato_inspecciona_parado_y_apunta_camara(self) -> None:
        explorer = make()
        explorer.step(inputs(0.0))
        cmd = explorer.step(inputs(1.0, residue="CANDIDATO"))
        self.assertEqual((cmd.state, cmd.action, cmd.speed), ("INSPECCIONAR", "INSPECCIONAR", 0.0))
        self.assertIsNotNone(cmd.camera)

    def test_confirmado_o_descartado_salen_de_inspeccion(self) -> None:
        for outcome in ("CONFIRMADO", "DESCARTADO"):
            with self.subTest(outcome=outcome):
                explorer = make()
                explorer.step(inputs(0.0))
                explorer.step(inputs(1.0, residue="CANDIDATO"))
                self.assertEqual(explorer.step(inputs(1.5, residue="CANDIDATO")).state, "INSPECCIONAR")
                self.assertEqual(explorer.step(inputs(2.0, residue=outcome)).state, "AVANZAR")

    def test_inspeccion_con_timeout(self) -> None:
        explorer = make(inspect_max_s=3.0)
        explorer.step(inputs(0.0))
        explorer.step(inputs(1.0, residue="CANDIDATO"))
        cmd = explorer.step(inputs(5.0, residue="CANDIDATO"))
        self.assertEqual(cmd.state, "AVANZAR")
        # y no vuelve a inspeccionar de inmediato
        self.assertEqual(explorer.step(inputs(5.1, residue="CANDIDATO")).state, "AVANZAR")

    def test_espera_aviso_mientras_ack_pending(self) -> None:
        explorer = make()
        explorer.step(inputs(0.0))
        explorer.step(inputs(1.0, residue="CANDIDATO"))
        cmd = explorer.step(inputs(2.0, residue="CONFIRMADO", ack=True))
        self.assertEqual((cmd.state, cmd.action, cmd.speed), ("ESPERAR_AVISO", "ESPERAR_AVISO", 0.0))
        self.assertEqual(explorer.step(inputs(30.0, residue="CONFIRMADO", ack=True)).state, "ESPERAR_AVISO")
        cmd = explorer.step(inputs(31.0, residue="CONFIRMADO", ack=False))
        self.assertEqual(cmd.state, "AVANZAR")

    def test_espera_aviso_no_cuenta_para_el_tiempo_maximo(self) -> None:
        explorer = make(max_s=60.0)
        explorer.step(inputs(0.0))
        explorer.step(inputs(10.0, ack=True))
        cmd = explorer.step(inputs(100.0, ack=False))
        self.assertNotEqual(cmd.state, "FIN")


class EndTests(unittest.TestCase):
    def test_fin_por_tiempo_maximo(self) -> None:
        explorer = make(max_s=30.0)
        explorer.step(inputs(0.0))
        cmd = explorer.step(inputs(31.0))
        self.assertEqual((cmd.action, cmd.state, cmd.speed), ("FIN", "FIN", 0.0))
        self.assertIn("TIEMPO", cmd.reason)

    def test_fin_es_terminal(self) -> None:
        explorer = make(max_s=1.0)
        explorer.step(inputs(0.0))
        explorer.step(inputs(2.0))
        self.assertEqual(explorer.step(inputs(2.1)).action, "FIN")

    def test_antiatasco_giro_largo_y_nunca_fin(self) -> None:
        # Cambio de diseño: el atasco ya no termina la búsqueda; las recuperaciones rotan sin fin.
        explorer = make(max_stuck=3, stuck_window_s=30.0, max_s=1000.0, long_turn_s=3.0)
        explorer.step(inputs(0.0))
        t = 0.0
        long_turn_seen, final = False, None
        while t < 120.0 and final is None:
            t += 0.1
            cmd = explorer.step(inputs(t, BLOCKED))
            if cmd.action == "GIRAR" and "largo" in cmd.reason:
                long_turn_seen = True
            if cmd.action == "FIN":
                final = cmd
        self.assertTrue(long_turn_seen)
        self.assertIsNone(final)

    def test_esquivas_espaciadas_no_atascan(self) -> None:
        explorer = make(max_stuck=3, stuck_window_s=10.0, max_s=1000.0)
        t = 0.0
        explorer.step(inputs(t))
        for _ in range(6):
            t += 30.0  # mucho más que la ventana
            explorer.step(inputs(t, BLOCKED))
            for _ in range(60):
                t += 0.1
                cmd = explorer.step(inputs(t))
                self.assertNotEqual(cmd.action, "FIN")


class UserExtensionTests(unittest.TestCase):
    def test_bloqueo_suelto_se_confirma_en_dos_ciclos(self) -> None:
        explorer = make()
        explorer.step(inputs(0.0))
        first = explorer.step(inputs(1.0, DUBIOUS))
        self.assertEqual((first.state, first.action), ("AVANZAR", "AVANZAR"))
        self.assertGreater(first.speed, 0.0)
        self.assertLess(first.speed, 0.25)
        self.assertEqual(explorer.step(inputs(1.1, DUBIOUS)).action, "PARAR")

    def test_lectura_suelta_no_confirmada_se_olvida(self) -> None:
        explorer = make()
        explorer.step(inputs(0.0))
        explorer.step(inputs(1.0, DUBIOUS))
        explorer.step(inputs(1.1, FREE))
        self.assertEqual(explorer.step(inputs(1.2, DUBIOUS)).state, "AVANZAR")

    def test_precipicio_y_muy_cerca_son_inmediatos(self) -> None:
        for v in (view("BLOQUEADO", 0.0, cliff="CLIFF", distance=100.0), view("BLOQUEADO", 0.0, distance=9.9)):
            explorer = make()
            explorer.step(inputs(0.0))
            self.assertEqual(explorer.step(inputs(1.0, v)).action, "PARAR")

    def test_sin_progreso_por_distancia_es_atasco(self) -> None:
        explorer = make(progress_s=5.0)
        stuck_view = view("LIBRE", 1.0, distance=100.0)
        explorer.step(inputs(0.0, stuck_view))
        cmd = explorer.step(inputs(5.5, stuck_view))
        self.assertEqual((cmd.state, cmd.action, cmd.speech), ("ESQUIVAR", "PARAR", "ATASCADO"))
        self.assertIn("SIN_PROGRESO", cmd.reason)

    def test_distancia_que_cambia_no_es_atasco(self) -> None:
        explorer = make(progress_s=5.0)
        explorer.step(inputs(0.0, view(distance=100.0)))
        self.assertEqual(explorer.step(inputs(5.5, view(distance=80.0))).state, "AVANZAR")

    def test_distancia_lejana_no_cuenta_como_atasco(self) -> None:
        explorer = make(progress_s=5.0)
        explorer.step(inputs(0.0, view(distance=250.0)))
        self.assertEqual(explorer.step(inputs(6.0, view(distance=250.0))).state, "AVANZAR")

    def test_progress_hint_manda_sobre_la_distancia(self) -> None:
        moving = view(distance=100.0)
        explorer = make(progress_s=5.0)
        explorer.step(inputs(0.0, moving, hint=0.0))
        for i in range(1, 5):
            explorer.step(inputs(float(i), moving, hint=5.0))
        self.assertEqual(explorer.step(inputs(5.5, moving, hint=5.0)).state, "AVANZAR")
        explorer = make(progress_s=5.0)
        explorer.step(inputs(0.0, moving, hint=0.0))
        explorer.step(inputs(2.0, moving, hint=0.1))
        self.assertEqual(explorer.step(inputs(5.5, moving, hint=0.1)).state, "ESQUIVAR")

    def _escalation_turns(self) -> tuple[dict[str, float], ExploreCommand]:
        explorer = make(max_stuck=2, max_s=10000.0, stuck_window_s=60.0)
        explorer.step(inputs(0.0))
        steers: dict[str, float] = {}
        t = 0.0
        while t < 300.0:
            t += 0.1
            cmd = explorer.step(inputs(t, view("BLOQUEADO", 0.0, side="DERECHA")))
            if cmd.action == "GIRAR":
                steers.setdefault(cmd.reason.split(" hacia")[0], cmd.steer_deg)
            if cmd.action == "FIN":
                break
        return steers, cmd

    def test_escalado_giro_largo_luego_opuesto_y_sigue_sin_fin(self) -> None:
        # Antes terminaba en FIN ATASCADO; ahora el ciclo de recuperaciones continúa.
        steers, last = self._escalation_turns()
        self.assertIn("giro largo antiatasco", steers)
        self.assertIn("cambio de rumbo opuesto", steers)
        self.assertNotEqual(last.action, "FIN")

    def test_giro_opuesto_va_al_lado_contrario(self) -> None:
        steers, _ = self._escalation_turns()
        self.assertGreater(steers["giro largo antiatasco"], 0.0)
        self.assertLess(steers["cambio de rumbo opuesto"], 0.0)

    def test_speech_solo_en_transiciones(self) -> None:
        explorer = make(search_speech_s=20.0, max_s=1000.0)
        speeches = []
        for i in range(450):  # 45 s avanzando
            cmd = explorer.step(inputs(i * 0.1))
            if cmd.speech:
                speeches.append(cmd.speech)
        self.assertEqual(speeches, ["EN_MARCHA", "BUSCANDO", "BUSCANDO"])

    def test_speech_de_esquiva_inspeccion_y_fin(self) -> None:
        explorer = make(max_s=20.0)
        got = [explorer.step(inputs(0.0)).speech]
        got.append(explorer.step(inputs(1.0, BLOCKED)).speech)
        t = 1.1
        while True:
            cmd = explorer.step(inputs(t))
            if cmd.state == "AVANZAR":
                got.append(cmd.speech)
                break
            t += 0.1
        got.append(explorer.step(inputs(t + 0.1, residue="CANDIDATO")).speech)
        got.append(explorer.step(inputs(t + 0.2, residue="CANDIDATO")).speech)
        got.append(explorer.step(inputs(t + 100.0)).speech)
        got.append(explorer.step(inputs(t + 101.0)).speech)
        self.assertEqual(got, ["EN_MARCHA", "OBSTACULO", "SIGO", "INSPECCIONANDO", None, "FIN", None])

    def test_speech_precipicio(self) -> None:
        explorer = make()
        explorer.step(inputs(0.0))
        cmd = explorer.step(inputs(1.0, view("BLOQUEADO", 0.0, cliff="CLIFF")))
        self.assertEqual(cmd.speech, "PRECIPICIO")

    def test_speech_espera_y_aviso_recibido(self) -> None:
        explorer = make()
        explorer.step(inputs(0.0))
        self.assertEqual(explorer.step(inputs(1.0, ack=True)).speech, "ESPERANDO_AVISO")
        self.assertIsNone(explorer.step(inputs(2.0, ack=True)).speech)
        self.assertEqual(explorer.step(inputs(3.0)).speech, "AVISO_RECIBIDO")
        self.assertIsNone(explorer.step(inputs(3.1)).speech)

    def test_ack_timeout_sigue_buscando_sin_aviso(self) -> None:
        explorer = make(ack_timeout_s=10.0, max_s=1000.0)
        explorer.step(inputs(0.0))
        self.assertEqual(explorer.step(inputs(1.0, ack=True)).state, "ESPERAR_AVISO")
        self.assertEqual(explorer.step(inputs(10.0, ack=True)).state, "ESPERAR_AVISO")
        cmd = explorer.step(inputs(11.5, ack=True))
        self.assertEqual(cmd.state, "AVANZAR")
        self.assertTrue(cmd.reason.startswith("SIN_AVISO"))
        later = explorer.step(inputs(12.0, ack=True))
        self.assertEqual(later.state, "AVANZAR")
        self.assertFalse(later.reason.startswith("SIN_AVISO"))
        self.assertEqual(explorer.step(inputs(13.0, ack=False)).state, "AVANZAR")
        self.assertEqual(explorer.step(inputs(14.0, ack=True)).state, "ESPERAR_AVISO")  # nueva espera

    def test_modo_continuo_hasta_max_s_pese_a_esperas(self) -> None:
        explorer = make(ack_timeout_s=5.0, max_s=30.0)
        t, last = 0.0, None
        while t < 400.0:
            last = explorer.step(inputs(t, ack=(int(t) % 20 < 3)))
            if last.action == "FIN":
                break
            t += 0.5
        self.assertEqual(last.action, "FIN")  # type: ignore[union-attr]
        self.assertIn("TIEMPO", last.reason)  # type: ignore[union-attr]

    def test_vision_bloqueada_sin_ultrasonido_se_esquiva_girando(self) -> None:
        explorer = make()
        v = ObstacleView(None, "SIN_DATO", VisionAssessment(True, 1.0, "IZQUIERDA", "t"), None, "LENTO", 0.2, "t")
        cmd = explorer.step(inputs(0.0, v))
        self.assertEqual(cmd.action, "AVANZAR")
        self.assertLess(cmd.steer_deg, 0.0)
        self.assertGreater(cmd.speed, 0.0)


class ConfigTests(unittest.TestCase):
    def test_config_es_inmutable(self) -> None:
        with self.assertRaises(Exception):
            ExploreConfig().cruise = 1.0  # type: ignore[misc]

    def test_config_invalida(self) -> None:
        with self.assertRaises(ValueError):
            ExploreConfig(cruise=1.5)
        self.assertEqual(replace(ExploreConfig(), max_s=5.0).max_s, 5.0)


if __name__ == "__main__":
    unittest.main()
