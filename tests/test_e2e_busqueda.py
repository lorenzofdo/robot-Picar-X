"""E2E del modo búsqueda: simulación con reloj falso (rápida y determinista), sin hardware ni red."""

from __future__ import annotations

import json
import math
import random
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from robotica.incident_log import IncidentLog
from robotica.search_runner import SearchConfig, search_explore_config
from robotica.search_types import HomingConfig
from robotica.search_sim import Rect, SearchWorld, SearchWorldConfig, SimResidue, default_layout, u_corner
from robotica.search_sim_ai import build_sim_runner
from robotica.stop_arbiter import StopArbiter, StopSource
from robotica.zones import load_zones

ZONES = Path(__file__).resolve().parents[1] / "config" / "zonas.example.json"
SAFE_CLEARANCE_CM = 5.0  # exigido a los obstáculos BAJOS
NO_CONTACT_CM = 5.0  # y a TODO lo demás (paredes y cajas altas): la huella del chasis, no el centro
U_CONTACT_FREE_CM = 0.0  # dentro del rincón en U (112 cm de ancho) maniobrar roza (~0,3 cm): solo se exige no chocar
SEEDS = (1, 2, 3)  # semillas del ensayo corto; el barrido completo es tools/barrido_busqueda.py


class FakeClock:
    def __init__(self) -> None:
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t

    def wait(self, dt: float) -> None:
        self.t += dt


class RecordingVoice:
    def __init__(self, clock: FakeClock, drive_calls) -> None:  # noqa: ANN001
        self.events: list[tuple[float, str, int]] = []
        self._clock, self._calls = clock, drive_calls

    def say(self, event: str, **params: object) -> None:
        self.events.append((self._clock.t, event, len(self._calls())))

    def names(self) -> list[str]:
        return [e[1] for e in self.events]


class Sim:
    """Un ensayo montado: mundo, runner, voz y resultado."""

    def __init__(self, layout: SearchWorldConfig, *, max_s: float, api_mode: str | None = "ok",
                 ack_delay_s: float | None = 5.0, seed: int = 1, stop_at_s: float | None = None) -> None:
        self.clock = FakeClock()
        self.world = SearchWorld(layout, clock=self.clock)
        self.base = Path(tempfile.mkdtemp(prefix="uax-e2e-busqueda-"))
        self.arbiter = StopArbiter()
        self.voice = RecordingVoice(self.clock, lambda: self.world.orders)
        # La vuelta a la salida tiene sus propias pruebas (test_search_runner_home.py);
        # aquí se mide solo la búsqueda, que termina por tiempo.
        config = SearchConfig(explore=search_explore_config(cruise=0.5, max_s=max_s),
                              homing=HomingConfig(enabled=False))
        self.runner, self.kit = build_sim_runner(
            self.world, self.base, zones=load_zones(ZONES), config=config, voice=self.voice, arbiter=self.arbiter,
            clock=self.clock, wait=self.clock.wait, api_mode=api_mode, ack_delay_s=ack_delay_s, inline=True,
            rng=random.Random(seed))
        self.stop_at_s, self._person = stop_at_s, self.kit["hooks"].on_cycle
        self.kit["hooks"].on_cycle = self._cycle
        self.started = self.clock.t
        self.stopped_travel: float | None = None
        self.outcome = ""

    def _cycle(self) -> None:
        self._person()
        if self.stop_at_s is not None and self.clock.t - self.started >= self.stop_at_s and not self.arbiter():
            self.arbiter.request(StopSource.PANEL, "PANEL_STOP:e2e")
            self.stopped_travel = self.world.travelled_cm

    def run(self) -> "Sim":
        self.outcome = self.runner.run()
        return self

    def incidents(self):  # noqa: ANN201
        return IncidentLog(self.kit["incidents"]).load().incidents


class FullSearchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.sim = Sim(default_layout(invalid_prob=0.3), max_s=240.0).run()
        cls.names = cls.sim.voice.names()

    def test_termina_por_tiempo_no_por_atasco_y_no_choca(self) -> None:
        sim = self.sim
        self.assertTrue(sim.outcome.startswith("FIN:TIEMPO_AGOTADO"), sim.outcome)
        self.assertEqual(sim.world.collisions, 0)
        self.assertGreater(sim.world.min_clearance_cm, NO_CONTACT_CM)  # huella del chasis a > 5 cm de todo
        self.assertGreater(sim.world.low_min_clearance_cm, SAFE_CLEARANCE_CM)  # también a los obstáculos bajos
        self.assertGreater(sim.world.travelled_cm, 1000.0)

    def test_incidencias_completas_con_foto_zona_y_responsables(self) -> None:
        incidents = self.sim.incidents()
        self.assertGreaterEqual(len(incidents), 2)
        zones = load_zones(ZONES)
        for item in incidents:
            data = item.to_dict()
            self.assertEqual(data["origin"], "busqueda")
            loc = data["location"]
            self.assertTrue(all(math.isfinite(loc[k]) for k in ("x_cm", "y_cm", "rumbo_deg")))
            self.assertEqual((data["zone"], tuple(data["assignees"])), zones.locate(loc["x_cm"], loc["y_cm"]))
            self.assertTrue(data["api_report"]["texto"])
            self.assertIn(data["verdict_source"], ("CONJUNTA", "LOCAL"))
            self.assertTrue(Path(data["photo"]).is_file())
            self.assertIsNone(data["photo_problem"])

    def test_orden_de_la_voz_y_espera_del_aviso(self) -> None:
        names = self.names
        order = [names.index(e) for e in ("EN_MARCHA", "INSPECCIONANDO", "BASURA", "INFORME_ENVIADO",
                                          "ESPERANDO_AVISO", "AVISO_RECIBIDO")]
        self.assertEqual(order, sorted(order), names[:20])
        self.assertEqual(names[0], "EN_MARCHA")
        self.assertEqual(names[-1], "FIN")

    def test_tras_el_aviso_sigue_buscando(self) -> None:
        events = self.sim.voice.events
        ack = next(e for e in events if e[1] == "AVISO_RECIBIDO")
        moves_after = [c for c in self.sim.world.orders[ack[2]:] if c[0] in ("DRIVE", "BACK")]
        self.assertGreater(len(moves_after), 50)
        self.assertEqual(len(self.sim.kit["person"].acknowledged), len(self.sim.incidents()) - self._unacked())

    def _unacked(self) -> int:
        return 1 if self.sim.kit["store"].state_of(self.sim.incidents()[-1].incident_id) == "NUEVA" else 0

    def test_robot_estado_json_actualizado(self) -> None:
        data = json.loads((self.sim.base / "robot_estado.json").read_text(encoding="utf-8"))
        for key in ("x_cm", "y_cm", "rumbo_deg"):
            self.assertTrue(math.isfinite(data[key]))
        self.assertIn(data["estado"], ("PARADO", "FIN"))
        self.assertIn("hora", data)

    def test_metricas(self) -> None:
        stats = self.sim.runner.stats
        print(f"\nMETRICAS e2e: exploración {self.sim.clock.t - self.sim.started:.0f} s simulados, "
              f"recorrido {self.sim.world.travelled_cm:.0f} cm, esquivas {stats.dodges}, "
              f"atascos resueltos {stats.unstuck}, incidencias {stats.incidents}, "
              f"separación mínima {self.sim.world.min_clearance_cm:.1f} cm, intervenciones humanas 0")
        self.assertEqual(stats.suppressed, 0)


class SeedsTests(unittest.TestCase):
    def test_varias_semillas_sin_choque_y_con_separacion(self) -> None:
        for seed in SEEDS:
            with self.subTest(seed=seed):
                sim = Sim(replace(default_layout(invalid_prob=0.3), seed=seed), max_s=240.0, seed=seed).run()
                self.assertTrue(sim.outcome.startswith("FIN:TIEMPO_AGOTADO"), sim.outcome)
                self.assertEqual(sim.world.collisions, 0)
                self.assertGreater(sim.world.min_clearance_cm, NO_CONTACT_CM)
                self.assertGreater(sim.world.low_min_clearance_cm, SAFE_CLEARANCE_CM)


class ApiTests(unittest.TestCase):
    LAYOUT = SearchWorldConfig(residues=(SimResidue(75.0, 0.0, "vidrio", dubious=True),), invalid_prob=0.0)

    def test_residuo_dudoso_decide_la_api_junto_al_local(self) -> None:
        sim = Sim(self.LAYOUT, max_s=40.0).run()
        incident = sim.incidents()[0].to_dict()
        self.assertEqual(incident["verdict_source"], "CONJUNTA")
        self.assertEqual(incident["category"], "vidrio")
        self.assertEqual(incident["api_report"]["estado"], "OK")
        self.assertNotIn("API_FALLO", sim.voice.names())

    def test_api_caida_decide_el_local_y_se_dice(self) -> None:
        sim = Sim(self.LAYOUT, max_s=40.0, api_mode="down").run()
        incident = sim.incidents()[0].to_dict()
        self.assertEqual(incident["verdict_source"], "LOCAL")
        self.assertEqual(incident["api_report"]["estado"], "FALLO")
        self.assertIn("API_FALLO", sim.voice.names())
        self.assertLess(sim.voice.names().index("API_FALLO"), sim.voice.names().index("BASURA"))

    def test_sin_api_no_dice_api_fallo(self) -> None:
        sim = Sim(self.LAYOUT, max_s=40.0, api_mode=None).run()
        self.assertEqual(sim.incidents()[0].to_dict()["verdict_source"], "LOCAL")
        self.assertNotIn("API_FALLO", sim.voice.names())

    def test_sin_aviso_a_tiempo_sigue_buscando(self) -> None:
        sim = Sim(self.LAYOUT, max_s=100.0, ack_delay_s=None).run()  # nadie marca el aviso: vence a los 60 s
        names = sim.voice.names()
        self.assertIn("ESPERANDO_AVISO", names)
        self.assertNotIn("AVISO_RECIBIDO", names)
        waited = next(e for e in sim.voice.events if e[1] == "ESPERANDO_AVISO")
        self.assertGreater(len([c for c in sim.world.orders[waited[2]:] if c[0] == "DRIVE"]), 20)


class StopAndCornerTests(unittest.TestCase):
    def test_parada_del_arbitro_motores_a_cero_y_no_se_mueve_mas(self) -> None:
        sim = Sim(default_layout(invalid_prob=0.0), max_s=120.0, stop_at_s=12.0).run()
        self.assertEqual(sim.outcome, "STOPPED:PANEL")
        self.assertEqual(sim.world.orders[-1][0], "STOP")
        self.assertEqual(sim.world.speed_cm_s, 0.0)
        self.assertAlmostEqual(sim.world.travelled_cm, sim.stopped_travel, delta=2.0)  # ni un ciclo más
        self.assertIn("PARADA", sim.voice.names())

    def test_rincon_en_u_sale_sin_atascarse(self) -> None:
        layout = SearchWorldConfig(tall=u_corner(), start=(268.0, 0.0, 0.0), invalid_prob=0.3)
        sim = Sim(layout, max_s=90.0).run()
        self.assertFalse(sim.outcome.startswith("FIN:ATASCADO"), sim.outcome)
        self.assertEqual(sim.world.collisions, 0)
        self.assertGreater(sim.world.min_clearance_cm, U_CONTACT_FREE_CM)

    def test_sin_ultrasonido_se_apoya_en_la_camara(self) -> None:
        layout = replace(default_layout(), invalid_prob=1.0, residues=())
        sim = Sim(layout, max_s=90.0).run()
        self.assertFalse(sim.outcome.startswith("FIN:ATASCADO"), sim.outcome)
        self.assertGreater(sim.world.travelled_cm, 80.0)  # avanza (despacio) en vez de pararse sin motivo
        self.assertEqual(sim.world.collisions, 0)
        self.assertNotIn("PARADA", sim.voice.names())


if __name__ == "__main__":
    unittest.main()
