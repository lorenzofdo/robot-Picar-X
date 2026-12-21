"""D6: umbral validado del modelo (metadata.json) con una sola fuente de respaldo (0,7)."""

from __future__ import annotations

import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from robotica import mission_cli
from robotica.mission_model import DEFAULT_MIN_CONFIDENCE, file_sha256, model_version, resolve_min_confidence


class ResolveThresholdTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def meta(self, content):
        (self.dir / "metadata.json").write_text(content if isinstance(content, str) else json.dumps(content),
                                                encoding="utf-8")

    def test_default_is_seven_tenths_without_model_or_metadata(self):
        self.assertEqual(DEFAULT_MIN_CONFIDENCE, 0.7)
        self.assertEqual(resolve_min_confidence(None, None), (0.7, "defecto"))
        self.assertEqual(resolve_min_confidence(None, self.dir), (0.7, "defecto"))

    def test_validated_threshold_is_read_from_metadata(self):
        self.meta({"umbral_validado": 0.83})
        self.assertEqual(resolve_min_confidence(None, self.dir), (0.83, "metadata.json"))

    def test_explicit_value_wins(self):
        self.meta({"umbral_validado": 0.83})
        self.assertEqual(resolve_min_confidence(0.6, self.dir), (0.6, "--confianza-minima"))

    def test_invalid_metadata_falls_back(self):
        for content in ("no es json", {"umbral_validado": "alto"}, {"umbral_validado": 0.1},
                        {"umbral_validado": 1.5}, {"umbral_validado": True}, [1, 2]):
            with self.subTest(content=content):
                self.meta(content)
                self.assertEqual(resolve_min_confidence(None, self.dir), (0.7, "defecto"))

    def test_version_and_sha(self):
        self.meta({"version": "v3", "fecha_utc": "2026-12-01"})
        self.assertEqual(model_version(self.dir), "v3")
        self.meta({"fecha_utc": "2026-12-01"})
        self.assertEqual(model_version(self.dir), "2026-12-01")
        self.assertIsNone(model_version(self.dir / "no_existe"))
        blob = self.dir / "m.bin"
        blob.write_bytes(b"abc")
        self.assertEqual(file_sha256(blob), hashlib.sha256(b"abc").hexdigest())
        self.assertIsNone(file_sha256(self.dir / "nada"))

    def test_cli_default_is_none_and_threshold_resolved_once(self):
        args = mission_cli._parser().parse_args(["--simulado"])
        self.assertIsNone(args.confianza_minima)
        self.meta({"umbral_validado": 0.9})
        args = mission_cli._parser().parse_args(["--simulado", "--modelo-dir", str(self.dir)])
        self.assertEqual(mission_cli._min_confidence(args), 0.9)


if __name__ == "__main__":
    unittest.main()
