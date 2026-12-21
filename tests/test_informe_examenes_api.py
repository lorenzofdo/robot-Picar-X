"""El informe no mezcla las llamadas a la API de los exámenes con la foto 0 de la bahía."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from robotica.mission_report import _load_api_log_for_mission


def _line(station: str, sha: str, text: str) -> str:
    return json.dumps({"mission_id": "M1", "round": 1, "photo_index": 0, "station_id": station,
                       "image_sha256": sha, "response_text": text, "logged_at": "2026-12-16T12:00:00"})


class ExamEntriesTests(unittest.TestCase):
    def test_exam_calls_do_not_replace_the_bay_photo(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "informes_api.jsonl"
            log.write_text("\n".join([_line("BAHIA-1", "aaa", "BAHIA"), _line("EXAMEN-MANUAL", "bbb", "VISTA"),
                                      _line("EXAMEN-OBSTACULO", "ccc", "CAJA")]) + "\n", encoding="utf-8")
            grouped = _load_api_log_for_mission(log, "M1")
        self.assertEqual([e["image_sha256"] for e in grouped[(1, 0)]], ["aaa"])

    def test_round_with_only_exams_has_no_bay_photo(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "informes_api.jsonl"
            log.write_text(_line("EXAMEN-MANUAL", "bbb", "VISTA") + "\n", encoding="utf-8")
            self.assertEqual(_load_api_log_for_mission(log, "M1"), {})


if __name__ == "__main__":
    unittest.main()
