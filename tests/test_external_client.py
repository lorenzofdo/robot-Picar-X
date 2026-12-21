"""Cliente de API externa probado contra un servidor HTTP local (sin red externa)."""

import contextlib
import io
import json
import os
import tempfile
import threading
import time
import unittest
import urllib.error
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

from robotica import external_client
from robotica.contracts import ObservationQuality, SensorObservation
from robotica.external_client import ApiConfig, ApiReportLog, load_api_config, send_report
from robotica.external_report import build_report_request
from robotica.sensor_ids import ULTRASONIC_FRONT

NOW = datetime.now(timezone.utc)
SECRET = "sk-super-secreta-123"
REPORT = {"observacion": "Una botella en el suelo", "riesgo": "medio", "recomendacion": "Retirarla"}


def segment(marker, payload):
    return bytes([0xFF, marker]) + (len(payload) + 2).to_bytes(2, "big") + payload


def jpeg():
    sof = segment(0xC0, bytes([8]) + (480).to_bytes(2, "big") + (640).to_bytes(2, "big") + bytes([1, 1, 0x11, 0]))
    sos = segment(0xDA, bytes([1, 1, 0x00, 0, 63, 0]))
    return (b"\xff\xd8" + segment(0xE0, b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00") + sof + sos
            + b"\x55" * 2048 + b"\xff\xd9")


class Handler(BaseHTTPRequestHandler):
    mode = "openai"
    seen = []

    def log_message(self, *args):
        pass

    def do_POST(self):
        body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        type(self).seen.append({"path": self.path, "headers": dict(self.headers), "body": json.loads(body)})
        mode = type(self).mode
        if mode == "busy_main":  # el principal saturado (503); el de reserva contesta bien
            mode = "http503" if json.loads(body).get("model") == "modelo-x" else "openai"
        if mode == "slow":
            time.sleep(1.0)
        if mode == "http500":
            payload, status = {"error": f"fallo interno, clave {SECRET}"}, 500
        elif mode == "http503":
            payload, status = {"error": {"code": 503, "message": "high demand"}}, 503
        elif mode == "invalid":
            payload, status = {"choices": [{"message": {"content": "no es JSON"}}]}, 200
        elif mode == "length":
            payload, status = {"choices": [{"finish_reason": "length", "message": {"content": '{"observacion": "Una bo'}}]}, 200
        elif mode == "anthropic":
            payload, status = {"content": [{"type": "text", "text": json.dumps(REPORT)}]}, 200
        elif mode == "echo_key":
            echoed = {**REPORT, "observacion": f"Una botella; la clave es {SECRET}"}
            payload, status = {"choices": [{"message": {"content": json.dumps(echoed)}}]}, 200
        elif mode == "long":
            payload, status = {"choices": [{"message": {"content": "x" * 10000 + SECRET}}]}, 200
        else:
            payload, status = {"choices": [{"message": {"content": json.dumps(REPORT)}}]}, 200
        data = json.dumps(payload).encode()
        try:
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        except OSError:
            pass


    def do_GET(self):
        type(self).seen.append({"path": self.path, "headers": dict(self.headers), "body": None})
        if type(self).mode == "models_error":
            payload, status = {"error": f"clave {SECRET}"}, 403
        else:
            payload, status = {"data": [{"id": "models/gemini-a"}, {"id": "gemini-b"}, {"x": 1}]}, 200
        data = json.dumps(payload).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


class ClientTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        cls.server.daemon_threads = True
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()
        cls.url = f"http://127.0.0.1:{cls.server.server_address[1]}/v1"

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()

    def setUp(self):
        Handler.seen = []
        self._dir = tempfile.TemporaryDirectory()
        self.addCleanup(self._dir.cleanup)
        self.photo = Path(self._dir.name) / "foto.jpg"
        self.photo.write_bytes(jpeg())
        distance = SensorObservation(ULTRASONIC_FRONT, 37.5, "cm", NOW, ObservationQuality.VALID)
        built = build_report_request(
            self.photo, distance=distance, mission_state="INSPECCION", local_decision="INCIDENCIA",
            local_confidence=0.9, station_id="BAHIA-1", now=NOW, max_distance_age=timedelta(seconds=5))
        self.assertTrue(built.ok, built.reason)
        self.request = built.request

    def config(self, provider="openai", **kw):
        return ApiConfig(provider, self.url, "modelo-x", SECRET, **kw)

    def test_openai_valid(self):
        Handler.mode = "openai"
        result = send_report(self.request, self.config())
        self.assertEqual((result.state, result.reason), ("AVAILABLE", "OK"))
        self.assertEqual(result.report.riesgo, "medio")
        self.assertGreaterEqual(result.latency_ms, 0)  # en Windows time.monotonic avanza a saltos de ~16 ms
        seen = Handler.seen[0]
        self.assertEqual(seen["path"], "/v1/chat/completions")
        self.assertEqual(seen["headers"]["Authorization"], f"Bearer {SECRET}")
        content = seen["body"]["messages"][0]["content"]
        self.assertIn("37.5 cm", content[0]["text"])
        self.assertTrue(content[1]["image_url"]["url"].startswith("data:image/jpeg;base64,"))
        self.assertIn(self.request.image_base64, content[1]["image_url"]["url"])
        self.assertEqual(seen["body"]["max_tokens"], 2048)
        self.assertNotIn("reasoning_effort", seen["body"])
        self.assertNotIn("response_format", seen["body"])

    def test_openai_optional_fields_sent_when_configured(self):
        Handler.mode = "openai"
        send_report(self.request, self.config(max_tokens=512, reasoning_effort="low", json_mode=True))
        body = Handler.seen[0]["body"]
        self.assertEqual(body["max_tokens"], 512)
        self.assertEqual(body["reasoning_effort"], "low")
        self.assertEqual(body["response_format"], {"type": "json_object"})

    def test_anthropic_ignores_openai_only_fields(self):
        Handler.mode = "anthropic"
        send_report(self.request, self.config("anthropic", max_tokens=700, reasoning_effort="low", json_mode=True))
        body = Handler.seen[0]["body"]
        self.assertEqual(body["max_tokens"], 700)
        self.assertNotIn("reasoning_effort", body)
        self.assertNotIn("response_format", body)

    def test_finish_reason_length_reports_truncation(self):
        Handler.mode = "length"
        result = send_report(self.request, self.config())
        self.assertEqual((result.state, result.reason), ("UNAVAILABLE", "INVALID_RESPONSE"))
        self.assertIn("respuesta cortada (max_tokens)", result.raw_excerpt)

    def test_list_models_ok_and_error(self):
        Handler.mode = "openai"
        ids, reason = external_client.list_models(self.config())
        self.assertEqual((ids, reason), (["gemini-a", "gemini-b"], "OK"))
        self.assertEqual(Handler.seen[0]["path"], "/v1/models")
        self.assertEqual(Handler.seen[0]["headers"]["Authorization"], f"Bearer {SECRET}")
        Handler.mode = "models_error"
        self.assertEqual(external_client.list_models(self.config()), (None, "HTTP_403"))

    def test_cli_listar_modelos(self):
        env = {"UAX_API_PROVIDER": "openai", "UAX_API_MODEL": "m", "UAX_API_KEY": SECRET, "UAX_API_URL": self.url}
        for mode, code, expected in (("openai", 0, "gemini-a\ngemini-b\n"), ("models_error", 1, "")):
            Handler.mode = mode
            out, err = io.StringIO(), io.StringIO()
            with mock.patch.dict(os.environ, env, clear=True), contextlib.redirect_stdout(out), \
                    contextlib.redirect_stderr(err):
                result = external_client.main(["--listar-modelos"])
            self.assertEqual((result, out.getvalue()), (code, expected))
            self.assertNotIn(SECRET, out.getvalue() + err.getvalue())

    def test_anthropic_valid(self):
        Handler.mode = "anthropic"
        result = send_report(self.request, self.config("anthropic"))
        self.assertEqual(result.state, "AVAILABLE")
        seen = Handler.seen[0]
        self.assertEqual(seen["path"], "/v1/messages")
        self.assertEqual({k.lower(): v for k, v in seen["headers"].items()}["x-api-key"], SECRET)
        self.assertEqual({k.lower(): v for k, v in seen["headers"].items()}["anthropic-version"], "2023-06-01")
        blocks = seen["body"]["messages"][0]["content"]
        self.assertEqual(blocks[0]["source"]["data"], self.request.image_base64)
        self.assertIn("37.5 cm", blocks[1]["text"])

    def test_invalid_response(self):
        Handler.mode = "invalid"
        result = send_report(self.request, self.config())
        self.assertEqual((result.state, result.reason), ("UNAVAILABLE", "INVALID_RESPONSE"))
        self.assertIsNone(result.report)

    def test_http_500_hides_key_and_limits_excerpt(self):
        Handler.mode = "http500"
        result = send_report(self.request, self.config())
        self.assertEqual(result.reason, "HTTP_500")
        self.assertNotIn(SECRET, result.raw_excerpt)
        self.assertLessEqual(len(result.raw_excerpt), 300)

    def test_slow_response_times_out(self):
        Handler.mode = "slow"
        result = send_report(self.request, self.config(timeout_s=0.1))
        self.assertEqual((result.state, result.reason), ("UNAVAILABLE", "TIMEOUT"))

    def test_network_error_never_raises(self):
        def refuse(http_request, timeout):
            raise urllib.error.URLError(ConnectionRefusedError("rechazada"))

        result = send_report(self.request, self.config(), opener=refuse)
        self.assertEqual(result.reason, "NETWORK_ERROR")

    def test_latency_uses_injected_clock(self):
        Handler.mode = "openai"
        ticks = iter([10.0, 10.25])
        result = send_report(self.request, self.config(), clock=lambda: next(ticks))
        self.assertAlmostEqual(result.latency_ms, 250.0)

    def test_log_has_no_image_or_key(self):
        Handler.mode = "openai"
        result = send_report(self.request, self.config())
        path = Path(self._dir.name) / "sub" / "log.jsonl"
        ApiReportLog(path).record(self.request, result, now=NOW, provider="openai", model="modelo-x")
        text = path.read_text(encoding="utf-8")
        self.assertNotIn(self.request.image_base64, text)
        self.assertNotIn(SECRET, text)
        entry = json.loads(text.splitlines()[0])
        self.assertEqual(entry["state"], "AVAILABLE")
        self.assertEqual(entry["image_sha256"], self.request.image_sha256)
        self.assertEqual(entry["provider"], "openai")

    def test_response_text_kept_in_result_and_log(self):
        Handler.mode = "openai"
        result = send_report(self.request, self.config())
        self.assertEqual(json.loads(result.response_text), REPORT)
        path = Path(self._dir.name) / "log.jsonl"
        sent_at = NOW - timedelta(seconds=1)
        ApiReportLog(path).record(self.request, result, now=NOW, provider="openai", model="modelo-x",
                                  mission_id="20261201-201500", round_number=2, photo_index=1,
                                  photo_name=str(self.photo), attempt=3, sent_at=sent_at)
        entry = json.loads(path.read_text(encoding="utf-8").splitlines()[0])
        self.assertEqual(json.loads(entry["response_text"]), REPORT)
        self.assertEqual((entry["mission_id"], entry["round"], entry["photo_index"], entry["attempt"]),
                         ("20261201-201500", 2, 1, 3))
        self.assertEqual(entry["photo_name"], "foto.jpg")  # solo el nombre, nunca la ruta
        self.assertEqual(entry["sent_at"], sent_at.isoformat())
        self.assertNotIn(self._dir.name, json.dumps(entry))

    def test_photo_name_and_index_come_from_request(self):
        distance = SensorObservation(ULTRASONIC_FRONT, 37.5, "cm", NOW, ObservationQuality.VALID)
        built = build_report_request(
            self.photo, distance=distance, mission_state="INSPECCION", local_decision="OK",
            local_confidence=0.9, station_id="BAHIA-1", now=NOW, max_distance_age=timedelta(seconds=5),
            photo_index=2)
        self.assertEqual((built.request.photo_index, built.request.photo_name), (2, "foto.jpg"))
        self.assertNotIn("foto.jpg", built.request.prompt)
        result = external_client.ApiCallResult("UNAVAILABLE", "TIMEOUT", 10.0)
        path = Path(self._dir.name) / "log.jsonl"
        ApiReportLog(path).record(built.request, result, now=NOW)
        entry = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual((entry["photo_index"], entry["photo_name"], entry["response_text"]),
                         (2, "foto.jpg", None))
        self.assertEqual((entry["mission_id"], entry["round"], entry["attempt"], entry["sent_at"]),
                         (None, None, None, None))

    def test_photo_basename_strips_any_folder(self):
        from robotica.external_report import photo_basename
        for raw in ("/home/pi/capturas/mision/a.jpg", "C:\\Users\\x\\capturas\\a.jpg", "a.jpg"):
            self.assertEqual(photo_basename(raw), "a.jpg")
        self.assertIsNone(photo_basename(None))

    def test_key_absent_everywhere_in_log_even_if_echoed(self):
        path = Path(self._dir.name) / "log.jsonl"
        for mode in ("echo_key", "http500", "long", "invalid"):
            with self.subTest(mode=mode):
                Handler.mode = mode
                result = send_report(self.request, self.config())
                self.assertNotIn(SECRET, result.response_text or "")
                ApiReportLog(path).record(self.request, result, now=NOW, provider="openai", model="m",
                                          mission_id="m1", round_number=1, photo_index=0, attempt=1,
                                          sent_at=NOW)
        text = path.read_text(encoding="utf-8")
        self.assertNotIn(SECRET, text)
        self.assertNotIn(self.request.image_base64, text)
        entries = [json.loads(line) for line in text.splitlines()]
        echoed, http500, long, _ = entries
        self.assertEqual(echoed["state"], "AVAILABLE")
        self.assertIn("***", echoed["report"]["observacion"])
        self.assertIn("***", echoed["response_text"])
        self.assertEqual(http500["reason"], "HTTP_500")
        self.assertIn("fallo interno", http500["response_text"])
        self.assertEqual(len(long["response_text"]), external_client.MAX_RESPONSE_TEXT_CHARS)

    def test_no_response_text_on_timeout(self):
        Handler.mode = "slow"
        result = send_report(self.request, self.config(timeout_s=0.1))
        self.assertIsNone(result.response_text)

    def test_total_deadline_applies_even_if_the_transport_ignores_the_socket_timeout(self):
        release = threading.Event()
        self.addCleanup(release.set)

        def stuck_opener(http_request, timeout):  # como un DNS lento: ignora el timeout de socket
            release.wait(2.0)
            raise OSError("liberado")

        start = time.monotonic()
        result = send_report(self.request, self.config(timeout_s=0.2), opener=stuck_opener)
        self.assertLess(time.monotonic() - start, 1.0)
        self.assertEqual((result.state, result.reason), ("UNAVAILABLE", "TIMEOUT"))
        self.assertIsNone(result.report)

    def test_fast_transport_errors_keep_their_reason_under_the_deadline(self):
        def failing_opener(http_request, timeout):
            raise OSError("sin red")

        result = send_report(self.request, self.config(timeout_s=1.0), opener=failing_opener)
        self.assertEqual((result.state, result.reason), ("UNAVAILABLE", "NETWORK_ERROR"))

    def test_busy_main_model_falls_back_to_reserve_model(self):
        Handler.mode = "busy_main"
        result = send_report(self.request, self.config(fallback_model="modelo-reserva"))
        self.assertEqual((result.state, result.reason, result.model_used), ("AVAILABLE", "OK", "modelo-reserva"))
        self.assertEqual([s["body"]["model"] for s in Handler.seen], ["modelo-x", "modelo-reserva"])
        self.assertEqual(result.to_dict()["model_used"], "modelo-reserva")

    def test_busy_main_model_without_reserve_keeps_503(self):
        Handler.mode = "busy_main"
        result = send_report(self.request, self.config())
        self.assertEqual((result.state, result.reason, result.model_used), ("UNAVAILABLE", "HTTP_503", None))
        self.assertEqual(len(Handler.seen), 1)

    def test_reserve_key_is_used_on_429_and_hidden(self):
        Handler.mode = "busy_main"
        result = send_report(self.request, self.config(fallback_model="modelo-reserva", fallback_api_key="clave-reserva-xyz"))
        self.assertEqual(result.reason, "OK")
        self.assertEqual(Handler.seen[-1]["headers"]["Authorization"], "Bearer clave-reserva-xyz")
        self.assertNotIn("clave-reserva-xyz", repr(self.config(fallback_api_key="clave-reserva-xyz")))

    def test_repr_hides_key(self):
        self.assertNotIn(SECRET, repr(self.config()))


class ConfigTests(unittest.TestCase):
    def test_empty_is_none(self):
        self.assertIsNone(load_api_config({}))

    def test_incomplete_raises_without_key(self):
        with self.assertRaises(ValueError) as ctx:
            load_api_config({"UAX_API_PROVIDER": "openai", "UAX_API_KEY": SECRET})
        self.assertNotIn(SECRET, str(ctx.exception))

    def test_defaults_and_timeout(self):
        env = {"UAX_API_PROVIDER": "anthropic", "UAX_API_MODEL": "m", "UAX_API_KEY": SECRET,
               "UAX_API_TIMEOUT_S": "2.5"}
        config = load_api_config(env)
        self.assertEqual(config.base_url, "https://api.anthropic.com/v1")
        self.assertEqual(config.timeout_s, 2.5)

    def test_rejects_bad_values(self):
        base = {"UAX_API_PROVIDER": "openai", "UAX_API_MODEL": "m", "UAX_API_KEY": SECRET}
        for extra in ({"UAX_API_URL": "http://example.com/v1"}, {"UAX_API_TIMEOUT_S": "100"},
                      {"UAX_API_TIMEOUT_S": "abc"}, {"UAX_API_PROVIDER": "otro"}):
            with self.assertRaises(ValueError, msg=str(extra)) as ctx:
                load_api_config({**base, **extra})
            self.assertNotIn(SECRET, str(ctx.exception))

    def test_new_options_parsed_and_defaults(self):
        base = {"UAX_API_PROVIDER": "openai", "UAX_API_MODEL": "m", "UAX_API_KEY": SECRET}
        config = load_api_config(base)
        self.assertEqual((config.max_tokens, config.reasoning_effort, config.json_mode), (2048, None, False))
        config = load_api_config({**base, "UAX_API_MAX_TOKENS": "4096", "UAX_API_REASONING_EFFORT": "None",
                                  "UAX_API_JSON_MODE": "1"})
        self.assertEqual((config.max_tokens, config.reasoning_effort, config.json_mode), (4096, "none", True))

    def test_rejects_bad_new_options(self):
        base = {"UAX_API_PROVIDER": "openai", "UAX_API_MODEL": "m", "UAX_API_KEY": SECRET}
        for extra in ({"UAX_API_MAX_TOKENS": "63"}, {"UAX_API_MAX_TOKENS": "8193"}, {"UAX_API_MAX_TOKENS": "x"},
                      {"UAX_API_REASONING_EFFORT": "extreme"}, {"UAX_API_JSON_MODE": "yes"}):
            with self.assertRaises(ValueError, msg=str(extra)) as ctx:
                load_api_config({**base, **extra})
            self.assertNotIn(SECRET, str(ctx.exception))

    def test_local_http_allowed(self):
        env = {"UAX_API_PROVIDER": "openai", "UAX_API_MODEL": "m", "UAX_API_KEY": "k",
               "UAX_API_URL": "http://localhost:11434/v1/"}
        self.assertEqual(load_api_config(env).base_url, "http://localhost:11434/v1")


class CliTests(unittest.TestCase):
    def test_without_config_returns_2(self):
        env = {k: v for k, v in os.environ.items() if not k.startswith("UAX_API_")}
        err = io.StringIO()
        with mock.patch.dict(os.environ, env, clear=True), contextlib.redirect_stderr(err):
            code = external_client.main(["--foto", "x.jpg", "--distancia-cm", "20"])
        self.assertEqual(code, 2)
        self.assertIn("API no configurada", err.getvalue())


class ExcerptMaskingTests(unittest.TestCase):
    def test_masks_key_variants_and_control_chars(self):
        from robotica.external_client import _excerpt
        text = "error Bearer sk-abcdef123456 x-api-key: zzzzzz999999 clave-propia\x1b[31m"
        out = _excerpt(text, "clave-propia")
        for secret in ("sk-abcdef123456", "zzzzzz999999", "clave-propia", "\x1b"):
            self.assertNotIn(secret, out)


class ForcedFailureTests(unittest.TestCase):
    """Ensayo controlado (H3-04): el fallo afecta solo al cliente externo y no abre red."""

    def test_timeout_and_error_results(self):
        from robotica.external_client import FORCED_FAILURE_MARKER, forced_failure_sender
        for kind, reason in (("timeout", "TIMEOUT"), ("error", "HTTP_500")):
            with self.subTest(kind=kind):
                result = forced_failure_sender(kind, timeout_s=0.05)(object())
                self.assertEqual((result.state, result.reason), ("UNAVAILABLE", reason))
                self.assertIsNone(result.report)
                self.assertEqual(result.raw_excerpt, FORCED_FAILURE_MARKER)

    def test_timeout_waits_for_the_configured_timeout(self):
        from robotica.external_client import forced_failure_sender
        start = time.monotonic()
        result = forced_failure_sender("timeout", timeout_s=0.1)(object())
        self.assertGreaterEqual(time.monotonic() - start, 0.09)
        self.assertGreaterEqual(result.latency_ms, 90.0)

    def test_invalid_kind_is_rejected(self):
        from robotica.external_client import forced_failure_sender
        with self.assertRaises(ValueError):
            forced_failure_sender("otro", timeout_s=1.0)

    def test_never_opens_the_network(self):
        from robotica.external_client import forced_failure_sender
        with mock.patch.object(external_client, "_default_opener", side_effect=AssertionError("red")):
            forced_failure_sender("error", timeout_s=0.01)(object())


if __name__ == "__main__":
    unittest.main()


class MissionTimeoutCapTests(unittest.TestCase):
    """D7: en la misión el tope total de la API es duro (10 s) y list_models también lo respeta."""

    def config(self, timeout_s):
        return ApiConfig(provider="openai", base_url="https://example.test/v1", model="m", api_key=SECRET,
                         timeout_s=timeout_s)

    def test_timeout_above_cap_is_clamped_and_logged(self):
        logged = []
        capped = external_client.cap_mission_timeout(self.config(30.0), logged.append)
        self.assertEqual(capped.timeout_s, external_client.MISSION_MAX_TIMEOUT_S)
        self.assertEqual(external_client.MISSION_MAX_TIMEOUT_S, 10.0)
        self.assertEqual(len(logged), 1)
        self.assertIn("UAX_API_TIMEOUT_S", logged[0])
        self.assertNotIn(SECRET, logged[0])

    def test_timeout_within_cap_is_untouched_and_silent(self):
        logged = []
        config = self.config(2.5)
        self.assertIs(external_client.cap_mission_timeout(config, logged.append), config)
        self.assertEqual(logged, [])

    def test_list_models_has_a_total_deadline(self):
        release = threading.Event()

        def hanging_opener(request, timeout):
            release.wait(5)
            raise OSError("liberado")

        started = time.monotonic()
        try:
            result = external_client.list_models(self.config(0.1), opener=hanging_opener)
        finally:
            release.set()
        self.assertEqual(result, (None, "TIMEOUT"))
        self.assertLess(time.monotonic() - started, 2.0)
