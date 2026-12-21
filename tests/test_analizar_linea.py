"""Pruebas de tools/analizar_linea.py."""

import io
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import analizar_linea  # noqa: E402
from robotica.grayscale_calibration import save_calibration  # noqa: E402
from robotica.line_probe import LineProbeSession, summarize  # noqa: E402
from test_line_follow import make_calibration, readings  # noqa: E402


def probe_records(samples):
    session = LineProbeSession(make_calibration())
    return [session.step(g, i * 0.1) for i, g in enumerate(samples)]


class AnalyzeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)

    def write(self, name, rows, raw=""):
        path = self.dir / name
        path.write_text("\n".join(json.dumps(r) for r in rows) + "\n" + raw, encoding="utf-8")
        return path

    def run_tool(self, argv):
        out = io.StringIO()
        return analizar_linea.main(argv, stdout=out), out.getvalue()

    def test_saturation_recommendation(self):
        path = self.write("a.jsonl", probe_records([readings(0, 0, 1)] * 30))
        code, out = self.run_tool([str(path)])
        self.assertEqual(code, 0)
        self.assertIn("# Análisis de pista", out)
        self.assertIn("satura", out)

    def test_oscillation_recommendation(self):
        samples = [readings(0, 0, 1) if i % 2 else readings(1, 0, 0) for i in range(40)]
        _, out = self.run_tool([str(self.write("o.jsonl", probe_records(samples)))])
        self.assertIn("oscilación", out)

    def test_clean_run_and_bad_lines_skipped(self):
        path = self.write("c.jsonl", probe_records([readings(0, 1, 0)] * 30), raw="no es json\n")
        _, out = self.run_tool([str(path)])
        self.assertIn("inválidos", out)
        self.assertNotIn("satura", out)

    def test_multiple_files(self):
        a = self.write("a.jsonl", probe_records([readings(0, 1, 0)] * 5))
        b = self.write("b.jsonl", probe_records([readings(0, 1, 0)] * 5))
        _, out = self.run_tool([str(a), str(b)])
        self.assertIn("## a.jsonl", out)
        self.assertIn("## b.jsonl", out)

    def test_mission_records_need_calibration(self):
        rows = [{"t_s": i * 0.1, "gray": list(readings(0, 0, 1))} for i in range(20)]
        path = self.write("m.jsonl", rows)
        _, out = self.run_tool([str(path)])
        self.assertIn("Sin muestras.", out)
        cal = self.dir / "cal.json"
        save_calibration(cal, make_calibration())
        _, out = self.run_tool([str(path), "--calibracion", str(cal)])
        self.assertIn("Muestras: 20", out)

    def test_missing_file_is_error(self):
        code, _ = self.run_tool([str(self.dir / "nada.jsonl")])
        self.assertEqual(code, 1)

    def test_summary_matches_probe(self):
        recs = probe_records([readings(0, 1, 0)] * 10)
        loaded, skipped = analizar_linea.load_records(self.write("s.jsonl", recs), None)
        self.assertEqual(skipped, 0)
        self.assertEqual(summarize(loaded)["samples"], summarize(recs)["samples"])

    def test_dirty_records_are_counted_not_raised(self):
        good = probe_records([readings(0, 1, 0)] * 5)
        bad = [
            {**good[0], "classes": ["SUELO"]},
            {**good[0], "steer_deg": None},
            {**good[0], "speed_factor": "x"},
            {k: v for k, v in good[0].items() if k != "t"},
            {**good[0], "gray": ["a", 1, 2]},
        ]
        path = self.write("d.jsonl", [*good, *bad])
        loaded, skipped = analizar_linea.load_records(path, None)
        self.assertEqual((len(loaded), skipped), (5, 5))
        code, out = self.run_tool([str(path)])
        self.assertEqual(code, 0)
        self.assertIn("Registros inválidos (mal formados, sin lecturas/tiempo o con campos no numéricos): 5", out)

    def test_non_monotonic_time_sums_sessions(self):
        first = probe_records([readings(0, 1, 0)] * 11)   # 0.0 .. 1.0
        second = probe_records([readings(0, 1, 0)] * 6)   # 0.0 .. 0.5
        _, out = self.run_tool([str(self.write("n.jsonl", [*first, *second]))])
        self.assertIn("Muestras: 17 (1.5 s)", out)
        self.assertEqual(analizar_linea.duration_by_sessions([]), 0.0)
        self.assertGreaterEqual(analizar_linea.duration_by_sessions(first[::-1]), 0.0)


if __name__ == "__main__":
    unittest.main()
