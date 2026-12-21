"""Escritor JSONL de la telemetria del banco: cambio+latido, rotacion, fallos de disco y parada."""

from __future__ import annotations

import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

from robotica.search_telemetry import SearchTelemetry


class Clock:
    def __init__(self) -> None:
        self.t = 500.0

    def __call__(self) -> float:
        return self.t


def lines(path: Path) -> list[dict]:
    return [json.loads(x) for x in path.read_text(encoding="utf-8").splitlines()]


class TelemetryTests(unittest.TestCase):
    def setUp(self) -> None:
        self.dir = Path(tempfile.mkdtemp(prefix="uax-tele-"))
        self.path = self.dir / "sub" / "banco.jsonl"
        self.clock = Clock()

    def make(self, **kw) -> SearchTelemetry:  # noqa: ANN003
        return SearchTelemetry(self.path, clock=self.clock, **kw)

    def test_escribe_solo_cambios_y_latido(self) -> None:
        tele = self.make(heartbeat_s=1.0)
        for _ in range(10):
            tele.record(action="AVANZAR", speed=0.3)
            self.clock.t += 0.05
        self.assertEqual(tele.records, 1)
        self.clock.t += 1.0
        tele.record(action="AVANZAR", speed=0.3)
        tele.record(action="RETROCEDER", speed=-0.2, por_huella=True, reason="x" * 500)
        tele.close("FIN:X")
        rows = lines(self.path)
        self.assertEqual([r["action"] for r in rows], ["AVANZAR", "AVANZAR", "RETROCEDER", "PARAR"])
        self.assertEqual(rows[2]["speed"], -0.2)
        self.assertTrue(rows[2]["por_huella"])
        self.assertLessEqual(len(rows[2]["reason"]), 80)
        self.assertEqual((rows[-1]["event"], rows[-1]["outcome"]), ("fin", "FIN:X"))
        self.assertEqual(rows[0]["t"], 0.0)

    def test_parada_lleva_instantes_relativos(self) -> None:
        tele = self.make()
        tele.record(action="AVANZAR", speed=0.3)
        self.clock.t += 2.0
        tele.stop_event(requested_age_s=0.04, source="PANEL")
        tele.close()
        stop = next(r for r in lines(self.path) if r.get("event") == "parada")
        self.assertAlmostEqual(stop["stop_applied_at"] - stop["stop_requested_at"], 0.04, places=3)
        self.assertEqual(stop["stop_source"], "PANEL")

    def test_rotacion_acota_el_tamano(self) -> None:
        tele = self.make(max_bytes=2048)
        for i in range(200):
            tele.record(action="AVANZAR", speed=0.2 + (i % 5) / 100, state="X" * 20)
            self.clock.t += 0.05
        tele.close()
        self.assertTrue(self.path.with_name("banco.jsonl.1").exists())
        for file in self.path.parent.iterdir():
            self.assertLessEqual(file.stat().st_size, 2048 + 400)

    def test_fallo_de_disco_no_lanza_y_el_log_es_limitado(self) -> None:
        logs: list[str] = []
        tele = self.make(log=logs.append)
        with mock.patch.object(Path, "open", side_effect=OSError("disco lleno")):
            for i in range(100):
                tele.record(action="AVANZAR", speed=0.2 + i / 1000)
            tele.stop_event(requested_age_s=0.0, source="PANEL")
            tele.close("X")
        self.assertLessEqual(len(logs), 2)
        self.assertGreater(tele.dropped, 0)

    def test_valores_no_finitos_no_rompen(self) -> None:
        tele = self.make()
        tele.record(action="AVANZAR", speed=float("nan"), distance_cm=float("inf"), battery_v=None)
        tele.close()
        self.assertIsNone(lines(self.path)[0]["distance_cm"])

    def test_coste_por_ciclo_pequeno(self) -> None:
        tele = SearchTelemetry(self.path)
        start = time.perf_counter()
        for i in range(2000):
            tele.record(action="AVANZAR", speed=0.3, steer=(i % 3) * 10.0, state="AVANZAR", distance_cm=50.0)
        per_cycle = (time.perf_counter() - start) / 2000
        tele.close()
        self.assertLess(per_cycle, 0.002)  # el ciclo es de 50 ms; lo medido es ~10-30 us


if __name__ == "__main__":
    unittest.main()
