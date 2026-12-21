"""Puerta de aceptación v1 -> v2 sobre dos evaluacion.json de real_photo_eval (solo stdlib)."""
import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import comparar_modelos as cm  # noqa: E402

PHOTOS = [f"metal_z09-o0{i}_20261201T100000_00{i}.jpg" for i in range(1, 6)]


def evaluation(*, acierto=0.9, falsos_ok=0, p95=120.0, sha="a" * 64, photos=PHOTOS, total=None) -> dict:
    fotos = [{"foto": name, "total_ms": total} for name in photos]
    return {"resumen": {"decision": {"acierto": acierto, "falsos_ok": falsos_ok, "total": len(photos)},
                        "acierto_clase": acierto - 0.05, "latencia_ms": {"mediana": 90.0, "p95": p95, "max": 200.0},
                        "modelo_sha256": sha}, "fotos": fotos}


class GateTests(unittest.TestCase):
    def test_better_v2_is_accepted(self):
        verdict = cm.compare(evaluation(acierto=0.82, p95=130), evaluation(acierto=0.9, p95=120, sha="b" * 64))
        self.assertTrue(verdict["aceptado"], verdict)
        self.assertTrue(all(c["ok"] for c in verdict["criterios"]))

    def test_any_false_ok_rejects(self):
        verdict = cm.compare(evaluation(), evaluation(falsos_ok=1, acierto=0.95, sha="b" * 64))
        self.assertFalse(verdict["aceptado"])
        self.assertIn("falsos OK", " ".join(c["nombre"] for c in verdict["criterios"] if not c["ok"]))

    def test_worse_than_v1_or_below_80_rejects(self):
        self.assertFalse(cm.compare(evaluation(acierto=0.9), evaluation(acierto=0.85, sha="b" * 64))["aceptado"])
        self.assertFalse(cm.compare(evaluation(acierto=0.6), evaluation(acierto=0.79, sha="b" * 64))["aceptado"])
        self.assertTrue(cm.compare(evaluation(acierto=0.8), evaluation(acierto=0.8, sha="b" * 64))["aceptado"])

    def test_slower_p95_rejects(self):
        self.assertFalse(cm.compare(evaluation(p95=100), evaluation(p95=101, sha="b" * 64))["aceptado"])

    def test_different_photo_sets_fail_closed(self):
        with self.assertRaises(ValueError):
            cm.compare(evaluation(), evaluation(photos=PHOTOS[:4], sha="b" * 64))

    def test_same_model_twice_fails_closed(self):
        with self.assertRaises(ValueError):
            cm.compare(evaluation(), evaluation())

    def test_missing_metrics_fail_closed(self):
        broken = evaluation(sha="b" * 64)
        broken["resumen"]["latencia_ms"] = None
        with self.assertRaises(ValueError):
            cm.compare(evaluation(), broken)

    def test_total_ms_p95_is_reported_when_present(self):
        verdict = cm.compare(evaluation(total=150.0), evaluation(total=140.0, sha="b" * 64))
        self.assertEqual(verdict["total_ms_p95"], {"v1": 150.0, "v2": 140.0})


class MainTests(unittest.TestCase):
    def run_main(self, v1, v2):
        with tempfile.TemporaryDirectory() as tmp:
            paths = []
            for name, data in (("v1.json", v1), ("v2.json", v2)):
                path = Path(tmp) / name
                path.write_text(json.dumps(data) if isinstance(data, dict) else data, encoding="utf-8")
                paths.append(str(path))
            out = io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
                code = cm.main(["--v1", paths[0], "--v2", paths[1]])
        return code, out.getvalue()

    def test_exit_codes(self):
        self.assertEqual(self.run_main(evaluation(), evaluation(sha="b" * 64))[0], 0)
        code, text = self.run_main(evaluation(), evaluation(falsos_ok=2, sha="b" * 64))
        self.assertEqual(code, 1)
        self.assertIn("RECHAZADO", text)
        self.assertEqual(self.run_main(evaluation(), "{roto")[0], 2)


if __name__ == "__main__":
    unittest.main()
