"""Pruebas del panel web local: servidor real en 127.0.0.1, puerto 0, sin red externa."""

import json
import re
import tempfile
import unittest
from pathlib import Path
import urllib.error
import urllib.request

from robotica.control_bus import ControlBus
from robotica.stop_arbiter import StopArbiter, StopSource
from robotica.web_panel import WebPanelServer, build_panel
from robotica.web_panel_page import PAGE_HTML

TOKEN = "clave-de-prueba"


class WebPanelTests(unittest.TestCase):
    def setUp(self) -> None:
        self.arbiter = StopArbiter()
        self.bus = ControlBus(arbiter=self.arbiter)
        self.beats = 0
        self.beat_error: Exception | None = None
        self.server = build_panel(self.bus, host="127.0.0.1", port=0, token=TOKEN, on_heartbeat=self._on_beat)
        self.server.start()
        host, port = self.server.address
        self.base = f"http://{host}:{port}"

    def tearDown(self) -> None:
        self.server.stop()

    def _on_beat(self) -> None:
        self.beats += 1
        if self.beat_error is not None:
            raise self.beat_error

    def request(self, method, path, *, body=None, token=TOKEN, ctype="application/json", raw=None, client=None):
        data = raw if raw is not None else (None if body is None else json.dumps(body).encode())
        req = urllib.request.Request(self.base + path, data=data, method=method)
        if client:
            req.add_header("X-Panel-Client", client)
        if token is not None:
            req.add_header("X-Panel-Token", token)
        if data is not None and ctype:
            req.add_header("Content-Type", ctype)
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, resp.read()
        except urllib.error.HTTPError as error:
            payload = error.read()
            error.close()
            return error.code, payload

    def test_serves_page(self) -> None:
        status, body = self.request("GET", "/?clave=abc", token=None)
        self.assertEqual(status, 200)
        self.assertIn("PARADA", body.decode())

    def test_spectator_cannot_mask_link_loss_or_start_but_can_stop(self):
        self.request("POST", "/api/inicio", body={"id": "primero"}, client="movil")
        for client in ("otro", None):
            for path in ("/api/latido", "/api/inicio"):
                _, data = self.request("POST", path, body={"id": "segundo"}, client=client)
                self.assertFalse(json.loads(data)["accepted"])
        self.assertEqual(self.beats, 1)
        self.assertEqual(len(self.bus.take_start_requests()), 1)
        self.request("POST", "/api/latido", body={}, client="movil")
        self.assertEqual(self.beats, 2)
        self.request("POST", "/api/parada", body={}, client="otro")
        self.assertEqual(self.arbiter.latched.source, StopSource.PANEL)

    def test_control_is_released_when_its_tab_goes_silent(self):
        from robotica import web_panel

        now = [100.0]
        self.server._monotonic = lambda: now[0]
        self.request("POST", "/api/inicio", body={"id": "primero"}, client="movil")
        now[0] += web_panel.CONTROLLER_RELEASE_S - 0.5
        _, data = self.request("POST", "/api/latido", body={}, client="nuevo")
        self.assertEqual(json.loads(data)["reason"], "OTHER_CONTROLLER")
        now[0] += 1.0  # el móvil con el mando lleva > CONTROLLER_RELEASE_S sin latir
        _, data = self.request("POST", "/api/latido", body={}, client="nuevo")
        self.assertTrue(json.loads(data)["accepted"])
        _, data = self.request("POST", "/api/inicio", body={"id": "reanudar-x"}, client="nuevo")
        self.assertTrue(json.loads(data)["accepted"])
        _, data = self.request("POST", "/api/latido", body={}, client="movil")  # el viejo vuelve tarde
        self.assertEqual(json.loads(data)["reason"], "OTHER_CONTROLLER")

    def test_state_has_server_time_and_snapshot(self) -> None:
        self.bus.publish({"mission_phase": "RUNNING", "distance_cm": 42.0})
        status, body = self.request("GET", "/api/estado")
        data = json.loads(body)
        self.assertEqual(status, 200)
        self.assertEqual(data["mission_phase"], "RUNNING")
        self.assertRegex(data["server_time"], r"^\d{4}-\d\d-\d\dT.*([+-]\d\d:\d\d|Z)$")

    def test_instance_id_present_stable_and_distinct(self) -> None:
        first = json.loads(self.request("GET", "/api/estado")[1])["instance_id"]
        second = json.loads(self.request("GET", "/api/estado")[1])["instance_id"]
        self.assertTrue(first)
        self.assertEqual(first, second)
        other = build_panel(ControlBus(arbiter=StopArbiter()), host="127.0.0.1", port=0, token=TOKEN)
        try:
            self.assertNotEqual(first, other.instance_id)
        finally:
            other._httpd.server_close()

    def test_stop_works_without_instance_or_link(self) -> None:
        status, body = self.request("POST", "/api/parada", body={})
        self.assertEqual(status, 200)
        self.assertTrue(json.loads(body)["accepted"])

    def test_state_rejects_bad_or_missing_token(self) -> None:
        self.assertEqual(self.request("GET", "/api/estado", token="mal")[0], 403)
        self.assertEqual(self.request("GET", "/api/estado", token=None)[0], 403)

    def test_stop_without_token_still_latches(self) -> None:
        status, body = self.request("POST", "/api/parada", body={"id": "p1"}, token=None)
        data = json.loads(body)
        self.assertEqual(status, 200)
        self.assertTrue(self.arbiter())
        self.assertIn("TOKEN", data["reason"])
        self.assertEqual(self.arbiter.latched.source, StopSource.PANEL)

    def test_stop_with_token_latches(self) -> None:
        status, body = self.request("POST", "/api/parada", body={"id": "p2"})
        self.assertEqual((status, json.loads(body)["reason"]), (200, "STOP_LATCHED"))
        self.assertTrue(self.arbiter())

    def test_stop_with_invalid_json_latches(self) -> None:
        status, _ = self.request("POST", "/api/parada", raw=b"{no json")
        self.assertEqual(status, 200)
        self.assertTrue(self.arbiter())

    def test_stop_with_oversized_body_latches(self) -> None:
        self.request("POST", "/api/parada", raw=b"x" * 5000)
        self.assertTrue(self.arbiter())

    def test_start_queues_in_bus(self) -> None:
        self.assertIsNone(self.bus.heartbeat_age())
        status, body = self.request("POST", "/api/inicio", body={"id": "abc-123"})
        self.assertEqual(status, 200)
        self.assertTrue(json.loads(body)["accepted"])
        self.assertEqual([r.intent_id for r in self.bus.take_start_requests()], ["abc-123"])
        self.assertIsNotNone(self.bus.heartbeat_age())
        self.assertEqual(self.beats, 1)

    def test_start_requires_token_and_valid_json(self) -> None:
        self.assertEqual(self.request("POST", "/api/inicio", body={"id": "a"}, token="mal")[0], 403)
        self.assertEqual(self.request("POST", "/api/inicio", raw=b"{")[0], 400)
        status, body = self.request("POST", "/api/inicio", body={"id": "<script>"})
        self.assertEqual(status, 400)
        self.assertFalse(json.loads(body)["accepted"])
        self.assertEqual(self.bus.take_start_requests(), ())

    def test_heartbeat_updates_bus_and_callback(self) -> None:
        self.assertIsNone(self.bus.heartbeat_age())
        status, _ = self.request("POST", "/api/latido", body={})
        self.assertEqual(status, 200)
        self.assertIsNotNone(self.bus.heartbeat_age())
        self.assertEqual(self.beats, 1)

    def test_heartbeat_callback_failure_does_not_break_server(self) -> None:
        self.beat_error = RuntimeError("fallo")
        with self.assertLogs("robotica.web_panel", level="ERROR"):
            status, _ = self.request("POST", "/api/latido", body={})
        self.assertEqual(status, 200)
        self.assertEqual(self.request("GET", "/api/estado")[0], 200)

    def test_oversized_body_is_413(self) -> None:
        status, _ = self.request("POST", "/api/inicio", raw=b"x" * 2000)
        self.assertEqual(status, 413)

    def test_non_json_content_type_is_400(self) -> None:
        status, _ = self.request("POST", "/api/inicio", raw=b'{"id":"a"}', ctype="text/plain")
        self.assertEqual(status, 400)

    def test_unknown_route_is_404(self) -> None:
        self.assertEqual(self.request("GET", "/nada")[0], 404)
        self.assertEqual(self.request("POST", "/api/nada", body={})[0], 404)

    def test_wrong_methods_are_405(self) -> None:
        self.assertEqual(self.request("GET", "/api/inicio")[0], 405)
        self.assertEqual(self.request("POST", "/api/estado", body={})[0], 405)
        self.assertEqual(self.request("PUT", "/api/parada", body={})[0], 405)
        self.assertEqual(self.request("DELETE", "/")[0], 405)

    def test_stop_latches_even_if_body_never_arrives(self) -> None:
        import socket
        import time

        host, port = self.server.address
        with socket.create_connection((host, port), timeout=5) as sock:
            sock.sendall(b"POST /api/parada HTTP/1.1\r\nHost: x\r\nContent-Type: application/json\r\n"
                         b"Content-Length: 500\r\n\r\n")
            deadline = time.monotonic() + 2
            while not self.arbiter() and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertTrue(self.arbiter(), "la parada debe aplicarse sin esperar al cuerpo")

    def _handle_error_with(self, error: BaseException):
        import contextlib
        import io

        buffer = io.StringIO()
        with contextlib.redirect_stderr(buffer), self.assertLogs("robotica.web_panel", level="DEBUG") as logs:
            try:
                raise error
            except BaseException:  # noqa: BLE001 - reproduce el contexto de socketserver
                self.server._httpd.handle_error(None, ("10.0.0.7", 5555))
        return buffer.getvalue(), logs.records

    def test_client_disconnect_errors_print_no_traceback(self) -> None:
        import socket

        for error in (ConnectionResetError(), BrokenPipeError(), ConnectionAbortedError(), socket.timeout()):
            with self.subTest(error=type(error).__name__):
                stderr, records = self._handle_error_with(error)
                self.assertEqual(stderr, "")
                self.assertTrue(all(r.levelname == "DEBUG" for r in records))

    def test_other_errors_log_one_warning_without_request_line_or_traceback(self) -> None:
        stderr, records = self._handle_error_with(ValueError("GET /api/estado?clave=SECRETO"))
        self.assertEqual(stderr, "")
        warnings = [r for r in records if r.levelname == "WARNING"]
        self.assertEqual(len(warnings), 1)
        self.assertNotIn("SECRETO", warnings[0].getMessage())
        self.assertIn("ValueError", warnings[0].getMessage())

    def test_client_that_resets_connection_leaves_stderr_clean(self) -> None:
        import contextlib
        import io
        import socket
        import struct
        import time

        host, port = self.server.address
        buffer = io.StringIO()
        with contextlib.redirect_stderr(buffer):
            for _ in range(3):
                sock = socket.create_connection((host, port), timeout=5)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
                sock.sendall(b"GET /api/estado HTTP/1.1\r\nHost: x\r\n")
                sock.close()  # RST en mitad de la petición
            time.sleep(0.3)
        self.assertNotIn("Traceback", buffer.getvalue())
        self.assertEqual(self.request("GET", "/api/estado")[0], 200)

    def test_security_headers_on_page(self) -> None:
        req = urllib.request.Request(self.base + "/")
        with urllib.request.urlopen(req, timeout=5) as resp:
            self.assertIn("frame-ancestors 'none'", resp.headers["Content-Security-Policy"])
            self.assertEqual(resp.headers["X-Frame-Options"], "DENY")

    def test_keep_alive_heartbeats_do_not_corrupt_next_request(self) -> None:
        import http.client

        host, port = self.server.address
        conn = http.client.HTTPConnection(host, port, timeout=5)
        headers = {"X-Panel-Token": TOKEN, "Content-Type": "application/json"}
        try:
            for _ in range(3):  # misma conexión persistente, como el navegador
                conn.request("POST", "/api/latido", body="{}", headers=headers)
                response = conn.getresponse()
                self.assertEqual(response.status, 200)
                response.read()
            conn.request("GET", "/api/estado", headers={"X-Panel-Token": TOKEN})
            response = conn.getresponse()
            self.assertEqual(response.status, 200)
            response.read()
        finally:
            conn.close()

    def test_empty_token_raises(self) -> None:
        with self.assertRaises(ValueError):
            WebPanelServer(self.bus, host="127.0.0.1", port=0, token="  ")


class _AckBus(ControlBus):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.acks = []

    def post_ack(self, now_monotonic):
        from robotica.control_bus import BusReply
        self.acks.append(now_monotonic)
        return BusReply(True, "ACK_RECORDED")


class AckRouteTests(unittest.TestCase):
    def _start(self, bus):
        server = build_panel(bus, host="127.0.0.1", port=0, token=TOKEN)
        server.start()
        self.addCleanup(server.stop)
        host, port = server.address
        return f"http://{host}:{port}"

    def _post(self, base, path, token=TOKEN):
        req = urllib.request.Request(base + path, data=b"{}", method="POST")
        req.add_header("Content-Type", "application/json")
        if token is not None:
            req.add_header("X-Panel-Token", token)
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, json.loads(resp.read())
        except urllib.error.HTTPError as error:
            payload = json.loads(error.read())
            error.close()
            return error.code, payload

    def test_ack_requires_token_and_calls_bus(self) -> None:
        bus = _AckBus(arbiter=StopArbiter())
        base = self._start(bus)
        self.assertEqual(self._post(base, "/api/revisada", token=None)[0], 403)
        self.assertEqual(bus.acks, [])
        status, data = self._post(base, "/api/revisada")
        self.assertEqual((status, data), (200, {"accepted": True, "reason": "ACK_RECORDED"}))
        self.assertEqual(len(bus.acks), 1)

    def test_ramp_requires_token_and_only_when_offered(self) -> None:
        bus = ControlBus(arbiter=StopArbiter())
        base = self._start(bus)
        self.assertEqual(self._post(base, "/api/rampa", token=None)[0], 403)
        status, data = self._post(base, "/api/rampa")
        self.assertEqual((status, data["reason"]), (409, "RAMP_NOT_AVAILABLE"))
        bus.expect_ramp(True)
        self.assertEqual(self._post(base, "/api/rampa", token=None)[0], 403)
        self.assertFalse(bus.take_ramp())  # sin token no cuenta
        status, data = self._post(base, "/api/rampa")
        self.assertEqual((status, data["reason"]), (200, "RAMP_QUEUED"))
        self.assertTrue(bus.take_ramp())

    def test_ack_not_supported_is_503(self) -> None:
        bus = ControlBus(arbiter=StopArbiter())
        if hasattr(bus, "post_ack"):
            self.skipTest("el bus ya implementa post_ack")
        status, data = self._post(self._start(bus), "/api/revisada")
        self.assertEqual((status, data["reason"]), (503, "ACK_NOT_SUPPORTED"))

    def test_stop_still_works_without_token(self) -> None:
        arbiter = StopArbiter()
        base = self._start(_AckBus(arbiter=arbiter))
        self.assertEqual(self._post(base, "/api/parada", token=None)[0], 200)
        self.assertTrue(arbiter())


class MediaRoutesTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.photo: Path | None = None
        self.incidents: list = []
        self.boom = False
        self.arbiter = StopArbiter()
        self.bus = ControlBus(arbiter=self.arbiter)
        self.server = build_panel(self.bus, host="127.0.0.1", port=0, token=TOKEN,
                                  latest_photo=lambda: self.photo, recent_incidents=self._incidents)
        self.server.start()
        host, port = self.server.address
        self.base = f"http://{host}:{port}"

    def tearDown(self) -> None:
        self.server.stop()
        self.tmp.cleanup()

    def _incidents(self):
        if self.boom:
            raise RuntimeError("C:/secreto/ruta")
        return self.incidents

    def get(self, path, token=TOKEN):
        req = urllib.request.Request(self.base + path, method="GET")
        if token is not None:
            req.add_header("X-Panel-Token", token)
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, resp.read(), resp.headers
        except urllib.error.HTTPError as error:
            payload = error.read()
            error.close()
            return error.code, payload, error.headers

    def _write(self, name: str, size: int = 10) -> Path:
        path = self.root / name
        path.write_bytes(b"\xff\xd8" + b"a" * (size - 2))
        return path

    def test_token_required(self) -> None:
        self.photo = self._write("a.jpg")
        self.assertEqual(self.get("/api/foto", token=None)[0], 403)
        self.assertEqual(self.get("/api/foto", token="mal")[0], 403)
        self.assertEqual(self.get("/api/incidencias", token=None)[0], 403)

    def test_no_photo_is_404(self) -> None:
        self.assertEqual(self.get("/api/foto")[0], 404)

    def test_default_providers_absent(self) -> None:
        bare = build_panel(ControlBus(arbiter=StopArbiter()), host="127.0.0.1", port=0, token=TOKEN)
        self.addCleanup(bare._httpd.server_close)
        self.assertEqual(bare.photo_bytes()[0], 404)
        self.assertEqual(bare.incidents_payload(), {"incidencias": []})

    def test_returns_photo_bytes(self) -> None:
        self.photo = self._write("a.jpg", 100)
        status, body, headers = self.get("/api/foto")
        self.assertEqual(status, 200)
        self.assertEqual(body, self.photo.read_bytes())
        self.assertEqual(headers["Content-Type"], "image/jpeg")
        self.assertEqual(headers["Cache-Control"], "no-store")

    def test_client_cannot_choose_path(self) -> None:
        self.photo = self._write("a.jpg")
        status, body, _ = self.get("/api/foto?ruta=../../etc/passwd")
        self.assertEqual(status, 200)
        self.assertEqual(body, self.photo.read_bytes())

    def test_rejects_big_photo(self) -> None:
        self.photo = self._write("a.jpg", 3 * 1024 * 1024 + 1)
        self.assertIn(self.get("/api/foto")[0], (404, 413))

    def test_accepts_photo_at_limit(self) -> None:
        self.photo = self._write("a.jpg", 3 * 1024 * 1024)
        self.assertEqual(self.get("/api/foto")[0], 200)

    def test_rejects_bad_extension(self) -> None:
        self.photo = self._write("a.png")
        self.assertEqual(self.get("/api/foto")[0], 404)

    def test_missing_file_is_404(self) -> None:
        self.photo = self.root / "no.jpg"
        self.assertEqual(self.get("/api/foto")[0], 404)

    def test_incidents_limited_and_sanitized(self) -> None:
        self.incidents = [
            {"incident_id": f"id{i}", "created_at": f"2026-01-01T00:00:{i:02d}", "station_id": "E1",
             "category": "fuga", "confidence": 0.9, "status": "PENDIENTE", "photo": "C:/x/f.jpg",
             "photo_sha256": "a" * 64, "model_sha256": "b" * 64, "reason": "r", "note": "n"}
            for i in range(15)
        ]
        status, body, _ = self.get("/api/incidencias")
        data = json.loads(body)
        self.assertEqual(status, 200)
        self.assertEqual(len(data["incidencias"]), 10)
        self.assertEqual(data["incidencias"][0]["id"], "id14")
        self.assertEqual(set(data["incidencias"][0]),
                         {"id", "hora", "estacion", "categoria", "confianza", "estado"})
        text = body.decode()
        self.assertNotIn("C:", text)
        self.assertNotIn("a" * 64, text)

    def test_incident_provider_error_gives_empty_list(self) -> None:
        self.boom = True
        status, body, _ = self.get("/api/incidencias")
        data = json.loads(body)
        self.assertEqual(status, 200)
        self.assertEqual(data["incidencias"], [])
        self.assertIn("error", data)
        self.assertNotIn("secreto", body.decode())
        self.assertEqual(self.get("/api/estado")[0], 200)

    def test_stop_without_token_still_works(self) -> None:
        req = urllib.request.Request(self.base + "/api/parada", data=b"", method="POST")
        with urllib.request.urlopen(req, timeout=5) as resp:
            self.assertEqual(resp.status, 200)
        self.assertEqual(self.arbiter.latched.source, StopSource.PANEL)


class PageContentTests(unittest.TestCase):
    def test_page_does_not_use_inner_html(self) -> None:
        self.assertNotIn("innerHTML", PAGE_HTML)
        self.assertNotIn("document.write", PAGE_HTML)
        self.assertIn("textContent", PAGE_HTML)

    def test_link_pause_turns_inicio_into_reanudar(self):
        self.assertIn("s.link_paused === true", PAGE_HTML)
        self.assertIn('"REANUDAR" : "INICIO"', PAGE_HTML)
        self.assertIn("LINK_NOT_STABLE", PAGE_HTML)

    def test_token_survives_reload_in_session_storage_only(self):
        # Recargar el panel (tirar hacia abajo) no debe dejarlo sin token: sessionStorage
        # (se borra al cerrar la pestaña); nunca localStorage (persistiría en el móvil).
        self.assertIn('sessionStorage.setItem("uax_clave"', PAGE_HTML)
        self.assertIn('sessionStorage.getItem("uax_clave")', PAGE_HTML)
        self.assertNotIn("localStorage", PAGE_HTML)

    def test_page_has_hidden_patrol_block_built_with_text_nodes(self) -> None:
        self.assertIn('id="c_patrulla" hidden', PAGE_HTML)
        self.assertIn("function renderPatrol", PAGE_HTML)
        self.assertIn('show("c_patrulla", p !== null)', PAGE_HTML)
        self.assertIn("td.textContent", PAGE_HTML)

    def test_page_distinguishes_inspecting_from_going_to_bay(self) -> None:
        self.assertIn("inspeccionando bah", PAGE_HTML)
        self.assertIn("yendo a la bah", PAGE_HTML)
        self.assertIn("ESPERANDO INICIO PARA SEGUIR", PAGE_HTML)
        self.assertIn('"INSPECCION"', PAGE_HTML)

    def test_page_has_no_external_dependencies(self) -> None:
        self.assertNotRegex(PAGE_HTML, r"(src|href)=[\"']https?://")

    def test_page_intervals(self) -> None:
        constants = {k: int(v) for k, v in re.findall(r"(\w+_MS) = (\d+)", PAGE_HTML)}
        self.assertLessEqual(constants["HEARTBEAT_MS"], 250)
        # Con 300 ms una respuesta perdida o retrasada no hace pasar de 1 s (H3: 1229 ms con 500 ms).
        self.assertLessEqual(constants["POLL_MS"], 300)
        self.assertLessEqual(constants["UPDATE_LIMIT_MS"], 1000)
        self.assertIn("if (pollsInFlight >= MAX_POLLS_IN_FLIGHT) { return; }", PAGE_HTML)
        self.assertIn("SUPERA 1 s", PAGE_HTML)
        self.assertLessEqual(constants["LOST_MS"], 1000)
        self.assertIn("setInterval(beat, HEARTBEAT_MS)", PAGE_HTML)
        self.assertIn("setInterval(poll, POLL_MS)", PAGE_HTML)

    def test_page_has_photo_and_incidents(self) -> None:
        for text in ("/api/foto", "/api/incidencias", "revokeObjectURL", "createObjectURL"):
            self.assertIn(text, PAGE_HTML)

    def test_page_texts(self) -> None:
        for text in ("ENLACE PERDIDO", "API_NO_DISPONIBLE", "Zona despejada y persona junto al robot"):
            self.assertIn(text, PAGE_HTML)

    def test_photo_key_is_stable_and_transient_errors_retry(self) -> None:
        key_line = re.search(r"function photoKeyOf.*?return [^;]*;", PAGE_HTML, re.S).group(0)
        self.assertNotIn("recorded_at", key_line)
        self.assertIn("PHOTO_RETRY_MS", PAGE_HTML)
        self.assertIn("r.status === 404", PAGE_HTML)

    def test_page_visibility_and_start_gating(self) -> None:
        for text in ("visibilitychange", "document.hidden", "updateStart", "startBlockReason",
                     "PESTA\\u00d1A EN SEGUNDO PLANO", "Nueva misi\\u00f3n conectada", "instance_id",
                     "LINK_NOT_ALIVE", "rejectText"):
            self.assertIn(text, PAGE_HTML)

    def test_stop_button_never_disabled_by_page_logic(self) -> None:
        self.assertNotIn('id="parada" type="button" disabled', PAGE_HTML)
        self.assertNotIn('$("parada").disabled', PAGE_HTML)
        parada = re.search(r'\$\("parada"\)\.addEventListener.*?\n\}\);', PAGE_HTML, re.S).group(0)
        for gate in ("document.hidden", "startBlockReason", "lost"):
            self.assertNotIn(gate, parada)

    def test_page_has_new_panel_elements(self) -> None:
        for text in ("phase_label", "Historial de eventos", "intervalo medio", "Incidencia revisada",
                     "no mueve el robot", "/api/revisada", "/api/rampa", "ES UNA RAMPA: SUBIR", "ramp_offered", "BATER", "waiting_incident_ack",
                     "stop_applied_ms", "reintentando", "latido perdido", "latido_fijo", "renderBeatFreq",
                     "panel_heartbeat_age_s", "Actualizaci", "lista_misiones", "Misiones anteriores",
                     "/api/misiones", "Ver informe", "PARTIAL", "api_reports",
                     'window.open("about:blank", "_blank")', "win.location.replace(url)"):
            self.assertIn(text, PAGE_HTML)

    def test_fixed_heartbeat_indicator_attached_to_stop_bar(self) -> None:
        barra = re.search(r'<div id="parada_barra">.*?</div>\s*<script>', PAGE_HTML, re.S).group(0)
        self.assertIn('id="latido_fijo"', barra)
        self.assertIn('<button id="parada" type="button">PARADA</button>', barra)

    def test_page_js_syntax(self) -> None:
        import shutil
        import subprocess
        node = shutil.which("node")
        if node is None:
            self.skipTest("node no disponible")
        script = re.search(r"<script>(.*)</script>", PAGE_HTML, re.S).group(1)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "p.js"
            path.write_text(script, encoding="utf-8")
            result = subprocess.run([node, "--check", str(path)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_token_ok_false_for_none(self) -> None:
        panel = build_panel(ControlBus(arbiter=StopArbiter()), host="127.0.0.1", port=0, token="t" * 20)
        try:
            self.assertFalse(panel.token_ok(None))
        finally:
            panel._httpd.server_close()


class MissionHistoryRoutesTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.missions_dir = self.root / "misiones"
        self.missions_dir.mkdir()
        self.arbiter = StopArbiter()
        self.bus = ControlBus(arbiter=self.arbiter)
        self.server = build_panel(self.bus, host="127.0.0.1", port=0, token=TOKEN,
                                  missions_dir=self.missions_dir)
        self.server.start()
        host, port = self.server.address
        self.base = f"http://{host}:{port}"

    def tearDown(self) -> None:
        self.server.stop()
        self.tmp.cleanup()

    def get(self, path: str, token: str | None = TOKEN):
        req = urllib.request.Request(self.base + path, method="GET")
        if token is not None:
            req.add_header("X-Panel-Token", token)
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, resp.read(), resp.headers
        except urllib.error.HTTPError as error:
            payload = error.read()
            error.close()
            return error.code, payload, error.headers

    def _write_mission(self, mission_id: str, *, html: bytes | None = b"<!DOCTYPE html><h1>Informe</h1>",
                       extra: dict | None = None) -> Path:
        folder = self.missions_dir / mission_id
        folder.mkdir(parents=True, exist_ok=True)
        summary = {
            "mission_id": mission_id,
            "started_at": f"2026-12-01T20:00:00+00:00",
            "ended_at": f"2026-12-01T20:01:00+00:00",
            "outcome": "ROUTE_COMPLETED",
            "simulated": True,
            "rounds_completed": 1,
            "rounds_total": 2,
            "bays": [{"station_id": "BAHIA-1", "round": 1, "final_state": "BAHIA_LIMPIA",
                      "local_decision": "OK", "secret_path": "/etc/shadow"}],
            "photos_total": 3,
            "incidents_total": 0,
            "api_calls_total": 3,
            "api_calls_ok": 3,
            "api_calls_failed": 0,
            "has_report_html": True,
            "api_key": "SECRETO_SUPER_PRIVADO",
            "photo_path": "C:/secreto/foto.jpg",
        }
        if extra:
            summary.update(extra)
        (folder / "resumen.json").write_text(json.dumps(summary), encoding="utf-8")
        if html is not None:
            (folder / "informe.html").write_bytes(html)
        return folder

    def test_token_required_on_missions_and_report(self) -> None:
        self._write_mission("20261201-201500")
        self.assertEqual(self.get("/api/misiones", token=None)[0], 403)
        self.assertEqual(self.get("/api/misiones", token="mal")[0], 403)
        self.assertEqual(self.get("/api/misiones/20261201-201500/informe", token=None)[0], 403)
        self.assertEqual(self.get("/api/misiones/20261201-201500/informe", token="mal")[0], 403)

    def test_empty_or_missing_missions_dir_returns_empty_list(self) -> None:
        status, body, _ = self.get("/api/misiones")
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(body), {"missions": []})

        missing_server = build_panel(ControlBus(arbiter=StopArbiter()), host="127.0.0.1", port=0,
                                     token=TOKEN, missions_dir=self.root / "no-existe")
        self.addCleanup(missing_server._httpd.server_close)
        self.assertEqual(missing_server.missions_payload(), {"missions": []})

        none_server = build_panel(ControlBus(arbiter=StopArbiter()), host="127.0.0.1", port=0, token=TOKEN)
        self.addCleanup(none_server._httpd.server_close)
        self.assertEqual(none_server.missions_payload(), {"missions": []})

    def test_populated_missions_sorted_newest_first_max_20_and_sanitized(self) -> None:
        for idx in range(25):
            mid = f"20261201-20{idx:04d}"
            self._write_mission(mid, html=(b"<html>ok</html>" if idx != 24 else None))
        status, body, _ = self.get("/api/misiones")
        self.assertEqual(status, 200)
        text = body.decode("utf-8")
        self.assertNotIn("SECRETO_SUPER_PRIVADO", text)
        self.assertNotIn("C:/secreto", text)
        self.assertNotIn("/etc/shadow", text)
        payload = json.loads(text)
        missions = payload["missions"]
        self.assertEqual(len(missions), 20)
        self.assertEqual(missions[0]["mission_id"], "20261201-200024")
        self.assertEqual(missions[-1]["mission_id"], "20261201-200005")
        self.assertFalse(missions[0]["has_report_html"])
        self.assertTrue(missions[1]["has_report_html"])
        expected_keys = {
            "mission_id", "started_at", "ended_at", "outcome", "simulated",
            "rounds_completed", "rounds_total", "bays", "photos_total",
            "incidents_total", "api_calls_total", "api_calls_ok",
            "api_calls_failed", "has_report_html",
        }
        self.assertEqual(set(missions[0].keys()), expected_keys)
        self.assertEqual(set(missions[0]["bays"][0].keys()),
                         {"station_id", "round", "final_state", "local_decision"})

    def test_report_serves_html_with_strict_csp_and_rejects_oversized(self) -> None:
        html_bytes = "<!DOCTYPE html><html lang='es'><body><h1>Misión</h1></body></html>".encode("utf-8")
        self._write_mission("20261201-201500", html=html_bytes)
        status, body, headers = self.get("/api/misiones/20261201-201500/informe")
        self.assertEqual(status, 200)
        self.assertEqual(body, html_bytes)
        self.assertEqual(headers["Content-Type"], "text/html; charset=utf-8")
        self.assertEqual(headers["X-Content-Type-Options"], "nosniff")
        self.assertEqual(headers["Cache-Control"], "no-store")
        self.assertEqual(headers["Referrer-Policy"], "no-referrer")
        csp = headers["Content-Security-Policy"]
        self.assertIn("script-src 'none'", csp)
        self.assertIn("img-src 'self' data:", csp)
        self.assertIn("style-src 'unsafe-inline'", csp)

        # Ni GET /api/misiones ni /informe tocan el bus ni el árbitro de parada.
        self.assertFalse(self.arbiter())
        self.assertEqual(self.bus.take_start_requests(), ())

        # Informe mayor de 8 MiB se rechaza con 413.
        self._write_mission("20261201-201600", html=b"a" * (8 * 1024 * 1024 + 1))
        self.assertEqual(self.get("/api/misiones/20261201-201600/informe")[0], 413)

    def test_path_traversal_and_invalid_ids_rejected(self) -> None:
        outside = self.root / "secreto"
        outside.mkdir()
        (outside / "informe.html").write_text("SECRETO", encoding="utf-8")
        (self.root / "informe.html").write_text("SECRETO_RAIZ", encoding="utf-8")

        for bad_path in (
            "/api/misiones/../etc/passwd/informe",
            "/api/misiones/..%2f/informe",
            "/api/misiones/..%2Fsecreto/informe",
            "/api/misiones/..%5csecreto/informe",
            "/api/misiones/.oculto/informe",
            "/api/misiones/id%00/informe",
            "/api/misiones/id$malo/informe",
            "/api/misiones/" + ("a" * 65) + "/informe",
            "/api/misiones//informe",
        ):
            with self.subTest(bad_path=bad_path):
                status, body, _ = self.get(bad_path)
                self.assertIn(status, (400, 404))
                self.assertNotIn(b"SECRETO", body)


class PanelIntervalsRouteTests(unittest.TestCase):
    """H3-05: el navegador env\u00eda el intervalo medido entre respuestas de estado (lotes de 5 s)."""

    GOOD = {"n": 10, "media_ms": 500.4, "p50_ms": 498.0, "p95_ms": 560.0, "max_ms": 640.0, "perdidas": 1,
            "nominal_ms": 500}

    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name) / "sub" / "panel_intervalos.jsonl"
        self.bus = ControlBus(arbiter=StopArbiter())
        self.server = build_panel(self.bus, host="127.0.0.1", port=0, token=TOKEN, intervals_path=self.path)
        self.server.start()
        host, port = self.server.address
        self.base = f"http://{host}:{port}"

    def tearDown(self) -> None:
        self.server.stop()
        self.tmp.cleanup()

    def post(self, body=None, *, token=TOKEN, raw=None, ctype="application/json"):
        data = raw if raw is not None else json.dumps(body).encode()
        req = urllib.request.Request(self.base + "/api/panel-intervalos", data=data, method="POST")
        if token is not None:
            req.add_header("X-Panel-Token", token)
        if ctype:
            req.add_header("Content-Type", ctype)
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, json.loads(resp.read())
        except urllib.error.HTTPError as error:
            payload = error.read()
            error.close()
            return error.code, json.loads(payload)

    def lines(self):
        if not self.path.exists():
            return []
        return [json.loads(x) for x in self.path.read_text(encoding="utf-8").splitlines()]

    def test_requires_token(self) -> None:
        for token in (None, "mal"):
            with self.subTest(token=token):
                status, body = self.post(self.GOOD, token=token)
                self.assertEqual((status, body["reason"]), (403, "TOKEN_INVALIDO"))
        self.assertEqual(self.lines(), [])

    def test_valid_batch_is_appended_with_server_metadata(self) -> None:
        status, body = self.post(self.GOOD)
        self.assertEqual((status, body["accepted"]), (200, True))
        self.post(dict(self.GOOD, n=20))
        rows = self.lines()
        self.assertEqual([r["n"] for r in rows], [10, 20])
        self.assertEqual(rows[0]["p95_ms"], 560.0)
        self.assertIn("recibido_en", rows[0])
        self.assertEqual(rows[0]["instance_id"], self.server.instance_id)
        self.assertNotIn(TOKEN, self.path.read_text(encoding="utf-8"))

    def test_strict_validation_rejects_bad_batches(self) -> None:
        bad = [
            [1, 2, 3], "texto", None,
            {k: v for k, v in self.GOOD.items() if k != "p95_ms"},
            dict(self.GOOD, extra=1),
            dict(self.GOOD, n=-1), dict(self.GOOD, n=1001), dict(self.GOOD, n=1.5), dict(self.GOOD, n=True),
            dict(self.GOOD, perdidas=-1), dict(self.GOOD, perdidas="1"),
            dict(self.GOOD, media_ms=-0.1), dict(self.GOOD, media_ms=60001), dict(self.GOOD, p95_ms="560"),
            dict(self.GOOD, max_ms=None), dict(self.GOOD, nominal_ms=0), dict(self.GOOD, nominal_ms=10001),
            dict(self.GOOD, p50_ms=700.0), dict(self.GOOD, p95_ms=700.0),  # p50 <= p95 <= max
        ]
        for item in bad:
            with self.subTest(item=item):
                status, body = self.post(item)
                self.assertEqual((status, body["accepted"]), (400, False))
        self.assertEqual(self.lines(), [])

    def test_non_finite_numbers_are_rejected(self) -> None:
        for token in ("NaN", "Infinity", "-Infinity"):
            raw = ('{"n":1,"media_ms":%s,"p50_ms":1,"p95_ms":1,"max_ms":1,"perdidas":0,"nominal_ms":500}'
                   % token).encode()
            with self.subTest(token=token):
                self.assertEqual(self.post(raw=raw)[0], 400)
        self.assertEqual(self.lines(), [])

    def test_body_size_and_type_are_limited(self) -> None:
        self.assertEqual(self.post(raw=b"x" * 5000)[0], 413)
        self.assertEqual(self.post(raw=b"{no json")[0], 400)
        self.assertEqual(self.post(self.GOOD, ctype="text/plain")[0], 400)
        self.assertEqual(self.lines(), [])

    def test_record_cap_protects_the_disk(self) -> None:
        from robotica import web_panel
        original = web_panel.MAX_INTERVAL_RECORDS
        web_panel.MAX_INTERVAL_RECORDS = 3
        try:
            codes = [self.post(self.GOOD)[0] for _ in range(5)]
        finally:
            web_panel.MAX_INTERVAL_RECORDS = original
        self.assertEqual(codes, [200, 200, 200, 429, 429])
        self.assertEqual(len(self.lines()), 3)

    def test_without_destination_answers_503(self) -> None:
        bus = ControlBus(arbiter=StopArbiter())
        server = build_panel(bus, host="127.0.0.1", port=0, token=TOKEN)
        server.start()
        try:
            host, port = server.address
            req = urllib.request.Request(f"http://{host}:{port}/api/panel-intervalos",
                                         data=json.dumps(self.GOOD).encode(), method="POST")
            req.add_header("X-Panel-Token", TOKEN)
            req.add_header("Content-Type", "application/json")
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(req, timeout=5)
            self.assertEqual(ctx.exception.code, 503)
            ctx.exception.close()
        finally:
            server.stop()

    def test_get_is_not_allowed(self) -> None:
        req = urllib.request.Request(self.base + "/api/panel-intervalos", method="GET")
        req.add_header("X-Panel-Token", TOKEN)
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            urllib.request.urlopen(req, timeout=5)
        self.assertEqual(ctx.exception.code, 405)
        ctx.exception.close()

    def test_callable_path_is_resolved_late(self) -> None:
        late = Path(self.tmp.name) / "tarde.jsonl"
        server = build_panel(ControlBus(arbiter=StopArbiter()), host="127.0.0.1", port=0, token=TOKEN,
                             intervals_path=lambda: late)
        server.start()
        try:
            status, body = server.handle_intervals(dict(self.GOOD))
            self.assertEqual((status, body.accepted), (200, True))
            self.assertTrue(late.exists())
        finally:
            server.stop()


class PanelPageTraceabilityTests(unittest.TestCase):
    def test_page_measures_received_intervals_in_the_browser(self) -> None:
        self.assertIn("performance.now()", PAGE_HTML)
        self.assertIn("/api/panel-intervalos", PAGE_HTML)
        for field in ("n:", "media_ms", "p50_ms", "p95_ms", "max_ms", "perdidas", "nominal_ms"):
            self.assertIn(field, PAGE_HTML)
        self.assertIn("INTERVAL_FLUSH_MS = 5000", PAGE_HTML)

    def test_page_shows_api_error_and_stamp_boxes_with_text_content(self) -> None:
        for element in ('id="api_error"', 'id="c_sello"', 'id="sello_aviso"'):
            self.assertIn(element, PAGE_HTML)
        self.assertIn("s.api_error", PAGE_HTML)
        self.assertIn("s.sello", PAGE_HTML)
        self.assertNotIn("innerHTML", PAGE_HTML)


if __name__ == "__main__":
    unittest.main()
