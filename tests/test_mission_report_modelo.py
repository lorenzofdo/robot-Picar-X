"""D6: SHA del modelo, versión y umbral en el estado y en el informe; API_NO_DISPONIBLE con decisión local."""

from __future__ import annotations

import tempfile
import unittest
from datetime import timedelta
from functools import partial
from pathlib import Path
from types import SimpleNamespace

from robotica.external_client import ApiCallResult, ApiReportLog
from robotica.external_report import build_report_request
from robotica.mission_report import build_summary, collect_mission, render_html

from test_mission_report import MISSION_ID, _build_runner, _FakeWorld, _write_photos

MODEL_SHA = "ab" * 32


def _classify(path):
    return SimpleNamespace(decision="INCIDENCIA", confidence=0.89, latency_ms=38.0, reason="WASTE_DETECTED",
                           category="plastico", can_report_ok=True, model_sha256=MODEL_SHA)


class ModelTraceabilityTests(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory(prefix="test-modelo-")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)

    def _run(self, *, send_report=None, log_api=None, prepare_report=None):
        world = _FakeWorld()
        photos = _write_photos(self.tmp / "fotos", 2, residue=True)
        runner = _build_runner(world, photos=photos, classify_fn=_classify, send_report=send_report,
                               log_api=log_api, prepare_report=prepare_report)
        runner._hooks.model_version = "mobilenet-2026-12-01"
        runner._hooks.min_confidence = 0.82
        world.script.append((0.2, lambda: world.bus.submit_start("t1")))
        world.exit_at = 3.0
        outcome = runner.run()
        runner.await_pending_api(timeout_s=5.0)
        return runner, outcome

    def test_snapshot_and_report_carry_sha_version_and_threshold(self) -> None:
        runner, outcome = self._run()
        snap = runner.snapshot()
        self.assertEqual((snap["local_model_sha256"], snap["local_model_version"], snap["local_threshold"]),
                         (MODEL_SHA, "mobilenet-2026-12-01", 0.82))
        data = collect_mission(runner, mission_id=MISSION_ID, outcome=outcome)
        summary = build_summary(data)
        self.assertEqual(summary["modelo"], {"sha256": MODEL_SHA, "version": "mobilenet-2026-12-01",
                                             "umbral": 0.82})
        html_text = render_html(data)
        header = html_text.split("</header>")[0]
        self.assertIn(MODEL_SHA, header)
        self.assertIn("mobilenet-2026-12-01", header)
        self.assertIn("0.82", header)
        round_section = html_text.split("<h2>Ronda 1")[1]
        self.assertIn(MODEL_SHA, round_section)
        self.assertIn("umbral 0.82", round_section)

    def test_api_failure_shows_literal_and_keeps_local_decision(self) -> None:
        api_log = ApiReportLog(self.tmp / "informes_api.jsonl")
        runner, outcome = self._run(
            prepare_report=partial(build_report_request, mission_state="SAFE_STOPPED",
                                   max_distance_age=timedelta(seconds=30)),
            send_report=lambda req: ApiCallResult(state="UNAVAILABLE", reason="TIMEOUT", latency_ms=10000.0),
            log_api=partial(api_log.record, provider="openai", model="m"))
        data = collect_mission(runner, mission_id=MISSION_ID, outcome=outcome,
                               api_log_path=self.tmp / "informes_api.jsonl")
        html_text = render_html(data)
        self.assertIn("API_NO_DISPONIBLE", html_text)
        self.assertIn("decisión local conservada: INCIDENCIA", html_text)
        self.assertEqual(data["rounds"][0]["local_decision"], "INCIDENCIA")

    def test_without_rounds_there_is_no_model_section(self) -> None:
        world = _FakeWorld()
        runner = _build_runner(world, photos=[], classify_fn=None)
        self.assertNotIn("modelo", build_summary(collect_mission(runner, mission_id=MISSION_ID, outcome="X")))


if __name__ == "__main__":
    unittest.main()


class EventsFileTests(unittest.TestCase):
    def test_write_report_dumps_full_event_history_next_to_summary(self) -> None:
        import json

        from robotica.mission_report import write_report

        with tempfile.TemporaryDirectory(prefix="test-eventos-") as tmp:
            world = _FakeWorld()
            runner = _build_runner(world, photos=_write_photos(Path(tmp) / "f", 2, residue=True),
                                   classify_fn=_classify)
            for number in range(30):  # más que los 12 del panel: el archivo conserva el historial entero
                runner._record(f"EVENTO_{number}")
            world.script.append((0.2, lambda: world.bus.submit_start("t1")))
            world.exit_at = 3.0
            outcome = runner.run()
            data = collect_mission(runner, mission_id=MISSION_ID, outcome=outcome)
            result = write_report(data, Path(tmp) / "misiones")
            self.assertTrue(result.ok, result.reason)
            path = result.report_dir / "eventos.json"
            payload = json.loads(path.read_text(encoding="utf-8"))
            names = [e["event"] for e in payload["events"]]
            self.assertEqual(payload["mission_id"], MISSION_ID)
            self.assertIn("EVENTO_0", names)
            self.assertIn("EVENTO_29", names)
            self.assertTrue(all("t" in e for e in payload["events"]))
            self.assertNotIn("events", json.loads(result.summary_path.read_text(encoding="utf-8")))
