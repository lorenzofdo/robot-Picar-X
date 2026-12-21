"""Inspección en la bahía: panel vivo durante la IA lenta y distancia fresca con motores parados."""
from __future__ import annotations

import time
import unittest
from types import SimpleNamespace

from robotica.contracts import ObservationQuality, SensorObservation
from test_mission_runner import FakeResult, World, build, start_at


class PanelDuranteInspeccionTests(unittest.TestCase):
    def test_publica_estado_cada_medio_segundo_durante_una_inspeccion_lenta(self):
        world = World()
        marcas = {}

        def classify_lento(path):
            marcas["antes"] = publicaciones["n"]
            time.sleep(1.3)
            marcas["despues"] = publicaciones["n"]
            return FakeResult("OK", 0.9, 1300.0, "CONFIDENT")

        runner = build(world, drive_s=1.0, classify=classify_lento)
        publicaciones = {"n": 0}
        original = runner._bus.publish

        def contar(snapshot):
            publicaciones["n"] += 1
            return original(snapshot)

        runner._bus.publish = contar
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        self.assertGreaterEqual(marcas["despues"] - marcas["antes"], 2)


class DistanciaFrescaEnLaBahiaTests(unittest.TestCase):
    def _ejecutar(self, lectura_en_bahia):
        world = World()
        vistos = {}
        runner_box = {}

        def distancia(t):
            runner = runner_box.get("r")
            if runner is not None and runner._live.inspecting:
                vistos["eventos_en_lectura"] = len(world.events)
                return lectura_en_bahia
            return 150.0

        world.distances = distancia

        def prepare(photo, **kwargs):
            vistos["distance"] = kwargs["distance"]
            return SimpleNamespace(ok=False, reason="PRUEBA", request=None)

        runner = build(world, drive_s=1.0)
        runner_box["r"] = runner
        runner._hooks.prepare_report = prepare
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        return world, runner, vistos

    def test_usa_una_lectura_nueva_con_los_motores_parados(self):
        world, _, vistos = self._ejecutar(33.0)
        self.assertEqual(vistos["distance"].value, 33.0)
        self.assertEqual(vistos["distance"].quality, ObservationQuality.VALID)
        # La lectura no mueve motores: nada se ordena después de ella.
        self.assertEqual(len(world.events), vistos["eventos_en_lectura"])

    def test_lectura_invalida_conserva_la_anterior_y_lo_anota(self):
        _, runner, vistos = self._ejecutar(None)
        self.assertEqual(vistos["distance"].value, 150.0)
        self.assertTrue(any("sin lectura nueva" in line for line in runner.logs), runner.logs)


if __name__ == "__main__":
    unittest.main()
