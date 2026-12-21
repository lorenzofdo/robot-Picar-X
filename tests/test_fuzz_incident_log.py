"""Fuzz determinista de JSONL dañado del registro de incidencias."""

import random
import tempfile
import unittest
from pathlib import Path

from robotica.incident_log import IncidentLog


class FuzzIncidentLogTests(unittest.TestCase):
    def test_lineas_corruptas_no_impiden_cargar(self) -> None:
        rng = random.Random(2604)
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "incidencias.jsonl"
            bad = ["{", "[]", "\x00", "{" + "x" * 4000]
            bad.extend("".join(chr(rng.randrange(32, 127)) for _ in range(80)) for _ in range(80))
            path.write_text("\n".join(bad), encoding="utf-8")
            content = IncidentLog(path).load()
            self.assertEqual(content.incidents, ())
            self.assertGreater(content.skipped_lines, 0)
