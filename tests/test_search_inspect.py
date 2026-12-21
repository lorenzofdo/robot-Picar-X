"""Inspector de búsqueda: sin veredicto, la duda de suelo local nunca se levanta."""

from __future__ import annotations

import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path

from robotica.incident_log import IncidentLog
from robotica.search_inspect import Inspector


class _Zones:
    def locate(self, x, y):
        return "Z1", ()


class _Local:
    box = None
    model_sha256 = None


class SinVeredictoTests(unittest.TestCase):
    def make(self, tmp: str, *, classify) -> Inspector:
        return Inspector(photo_dir=Path(tmp), save_photo=lambda frame, path: path.write_bytes(b"x"),
                         classify_photo=classify, incident_log=IncidentLog(Path(tmp) / "inc.jsonl"),
                         zones=_Zones(), station_id="E1", monotonic=lambda: 0.0,
                         wall_clock=lambda: datetime(2026, 12, 17, tzinfo=timezone.utc), inline=True)

    def _resultado(self, floor_doubt: bool):
        with tempfile.TemporaryDirectory() as tmp:
            def boom(path):
                raise RuntimeError("modelo roto")
            inspector = self.make(tmp, classify=boom)
            inspector.start(object(), (0.0, 0.0, 0.0), distance_cm=30.0, floor_doubt=floor_doubt)
            return inspector.poll()

    def test_sin_veredicto_con_duda_de_suelo_no_sigue(self) -> None:
        out = self._resultado(True)
        self.assertEqual(out.verdict.api_detail, "SIN_VEREDICTO")
        self.assertFalse(out.verdict.keep_moving)
        self.assertFalse(out.keep_moving)

    def test_sin_veredicto_sin_duda_de_suelo_sigue(self) -> None:
        out = self._resultado(False)
        self.assertEqual(out.verdict.api_detail, "SIN_VEREDICTO")
        self.assertTrue(out.keep_moving)

    def test_timeout_con_duda_de_suelo_no_sigue(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            reloj = [0.0]
            inspector = self.make(tmp, classify=lambda path: _Local())
            inspector._mono = lambda: reloj[0]
            inspector._inline = True
            # El juez real necesita el modelo: se simula que la inspección venció con el local listo.
            inspector.start(object(), (0.0, 0.0, 0.0), distance_cm=30.0, floor_doubt=True)
            work = inspector._work
            work.verdict = None
            work.done.clear()
            reloj[0] = 999.0
            out = inspector.poll()
        self.assertFalse(out.keep_moving)


if __name__ == "__main__":
    unittest.main()
