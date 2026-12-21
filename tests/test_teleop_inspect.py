"""Pruebas del Inspector del mando: todo inyectado, sin red ni modelo."""

import json
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

from robotica.teleop_inspect import Inspector

NOW = datetime(2026, 12, 2, 10, 0, 0, tzinfo=timezone.utc)
SECRET = "sk-super-secreta-123"
JPEG = b"\xff\xd8fake\xff\xd9"


def local_result(decision="INCIDENCIA", category="plastico", confidence=0.83, reason="WASTE_DETECTED"):
    return SimpleNamespace(decision=decision, category=category, confidence=confidence,
                           latency_ms=120.0, reason=reason)


class InspectorTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.out = Path(self._tmp.name) / "mando"
        self.config = SimpleNamespace(provider="openai", model="m", api_key=SECRET)
        self.sent: list = []
        self.logged: list = []

    def make(self, *, jpeg=(1, JPEG), classify=lambda path: local_result(), config="default", distance=40.0, send=None):
        def build(path, **kwargs):
            return SimpleNamespace(ok=True, reason="", request=SimpleNamespace(path=path, **kwargs))

        def default_send(request, cfg):
            self.sent.append(request)
            report = SimpleNamespace(observacion="botella", riesgo="BAJO", recomendacion="retirar")
            return SimpleNamespace(state="AVAILABLE", reason="OK", report=report)

        cfg = self.config if config == "default" else config
        return Inspector(lambda: jpeg, read_distance=lambda: distance, out_dir=self.out,
                         classify=classify, load_config=lambda: cfg, build_request=build,
                         send=send or default_send,
                         api_log=lambda *a, **k: self.logged.append((a, k)),
                         clock=lambda: NOW, run_inline=True)

    def test_saves_jpeg_runs_local_and_skips_api_when_not_asked(self) -> None:
        inspector = self.make()
        self.assertEqual(inspector.start(False), (True, "EN_CURSO"))
        state = inspector.state()
        self.assertEqual(state["estado"], "LISTA")
        self.assertEqual(state["local"]["decision"], "INCIDENCIA")
        self.assertEqual(state["local"]["categoria"], "plastico")
        self.assertEqual(state["api"], {"estado": "NO_PEDIDA", "texto": ""})
        self.assertEqual(state["seq"], 1)
        saved = list(self.out.glob("*.jpg"))
        self.assertEqual(len(saved), 1)
        self.assertRegex(saved[0].name, r"^\d{8}-\d{6}\.jpg$")
        self.assertEqual(inspector.photo_bytes(), JPEG)
        self.assertEqual(self.sent, [])

    def test_api_ok_logs_and_never_leaks_key(self) -> None:
        inspector = self.make()
        inspector.start(True)
        state = inspector.state()
        self.assertEqual(state["api"]["estado"], "OK")
        self.assertIn("botella", state["api"]["texto"])
        self.assertEqual(len(self.logged), 1)
        self.assertNotIn(SECRET, repr(state))

    def test_no_model_gives_sin_modelo(self) -> None:
        inspector = self.make(classify=None)
        inspector.start(False)
        self.assertEqual(inspector.state()["local"]["decision"], "SIN_MODELO")
        missing = self.make(classify=lambda p: local_result("INCIDENCIA", None, 0.0, "MODEL_MISSING"))
        missing.start(False)
        self.assertEqual(missing.state()["local"]["decision"], "SIN_MODELO")

    def test_api_without_config_reports_sin_clave(self) -> None:
        inspector = self.make(config=None)
        inspector.start(True)
        self.assertEqual(inspector.state()["api"]["estado"], "SIN_CLAVE")
        self.assertFalse(inspector.api_available())

    def test_invalid_config_error_text_is_not_shown(self) -> None:
        def bad():
            raise ValueError(f"clave {SECRET} mala")

        inspector = self.make()
        inspector._load_config = bad
        inspector.start(True)
        self.assertEqual(inspector.state()["api"]["estado"], "FALLO")
        self.assertNotIn(SECRET, repr(inspector.state()))
        self.assertFalse(inspector.api_available())

    def test_api_without_distance_fails_cleanly(self) -> None:
        inspector = self.make(distance=None)
        inspector.start(True)
        self.assertEqual(inspector.state()["api"]["estado"], "FALLO")
        self.assertEqual(self.sent, [])

    def test_api_failure_result_is_reported(self) -> None:
        def failed(request, cfg):
            return SimpleNamespace(state="UNAVAILABLE", reason="HTTP_401", report=None)

        inspector = self.make(send=failed)
        inspector.start(True)
        self.assertEqual(inspector.state()["api"], {"estado": "FALLO", "texto": "HTTP_401"})

    def test_local_classifier_exception_becomes_sin_modelo(self) -> None:
        def boom(path):
            raise RuntimeError("x")

        inspector = self.make(classify=boom)
        inspector.start(False)
        self.assertEqual(inspector.state()["estado"], "LISTA")
        self.assertEqual(inspector.state()["local"]["decision"], "SIN_MODELO")

    def test_no_image_is_rejected(self) -> None:
        inspector = self.make(jpeg=None)
        self.assertEqual(inspector.start(False), (False, "SIN_IMAGEN"))
        self.assertIsNone(inspector.state())
        self.assertIsNone(inspector.photo_bytes())

    def test_second_request_while_busy_is_rejected(self) -> None:
        inspector = self.make()
        inspector._busy = True
        self.assertEqual(inspector.start(False), (False, "YA_EN_CURSO"))

    def test_state_is_json_safe(self) -> None:
        inspector = self.make()
        inspector.start(True)
        json.dumps(inspector.state())

    def test_same_second_captures_do_not_overwrite(self) -> None:
        inspector = self.make()
        inspector.start(False)
        inspector.start(False)
        self.assertEqual(len(list(self.out.glob("*.jpg"))), 2)


if __name__ == "__main__":
    unittest.main()
