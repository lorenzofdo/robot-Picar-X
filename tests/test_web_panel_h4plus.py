"""Panel H4+: órdenes PAUSA/EXAMINAR/SORTEAR/SEGUIR, rearme y foto por nombre (servidor real, 127.0.0.1)."""

import json
import re
import shutil
import subprocess
import tempfile
import unittest
import urllib.error
import urllib.request
from pathlib import Path

from robotica.control_bus import BusReply, ControlBus
from robotica.stop_arbiter import StopArbiter
from robotica.web_panel import build_panel
from robotica.web_panel_page import PAGE_HTML

TOKEN = "clave-h4plus"


class FakeCommandBus(ControlBus):
    def __init__(self) -> None:
        super().__init__(arbiter=StopArbiter())
        self.commands: list[tuple[str, str]] = []

    def submit_command(self, kind, intent_id):
        if not isinstance(intent_id, str) or not intent_id:
            return BusReply(False, "INVALID_INTENT_ID")
        self.commands.append((kind, intent_id))
        return BusReply(True, "COMMAND_QUEUED")


class _Base(unittest.TestCase):
    bus_factory = FakeCommandBus
    panel_kwargs: dict = {}

    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.bus = self.bus_factory()
        self.server = build_panel(self.bus, host="127.0.0.1", port=0, token=TOKEN, **self.make_kwargs())
        self.server.start()
        host, port = self.server.address
        self.base = f"http://{host}:{port}"

    def tearDown(self) -> None:
        self.server.stop()
        self.tmp.cleanup()

    def make_kwargs(self) -> dict:
        return {}

    def request(self, method, path, *, body=None, token=TOKEN, client=None, raw=None):
        data = raw if raw is not None else (None if body is None else json.dumps(body).encode())
        req = urllib.request.Request(self.base + path, data=data, method=method)
        if token is not None:
            req.add_header("X-Panel-Token", token)
        if client:
            req.add_header("X-Panel-Client", client)
        if data is not None:
            req.add_header("Content-Type", "application/json")
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, resp.read(), resp.headers
        except urllib.error.HTTPError as error:
            payload = error.read()
            headers = error.headers
            error.close()
            return error.code, payload, headers


class CommandRouteTests(_Base):
    def test_each_command_reaches_bus(self) -> None:
        for path, kind in (("/api/pausa", "PAUSA"), ("/api/examinar", "EXAMINAR"),
                           ("/api/sortear", "SORTEAR"), ("/api/seguir", "SEGUIR"),
                           ("/api/vistas_frente", "VISTAS_FRENTE"), ("/api/vistas_varias", "VISTAS_VARIAS")):
            status, data, _ = self.request("POST", path, body={"id": "x-" + kind}, client="m1")
            self.assertEqual(status, 200, path)
            self.assertEqual(json.loads(data), {"accepted": True, "reason": "COMMAND_QUEUED"})
            self.assertIn((kind, "x-" + kind), self.bus.commands)

    def test_commands_need_token(self) -> None:
        for path in ("/api/pausa", "/api/examinar", "/api/sortear", "/api/seguir", "/api/rearmar"):
            for token in (None, "mala"):
                status, _, _ = self.request("POST", path, body={"id": "a"}, token=token)
                self.assertEqual(status, 403, path)
        self.assertEqual(self.bus.commands, [])

    def test_only_controller_may_examine_sort_follow_but_anyone_may_pause(self) -> None:
        self.assertEqual(self.request("POST", "/api/inicio", body={"id": "i1"}, client="dueno")[0], 200)
        for path in ("/api/examinar", "/api/sortear", "/api/seguir", "/api/vistas_frente", "/api/vistas_varias"):
            status, data, _ = self.request("POST", path, body={"id": "o1"}, client="otro")
            self.assertEqual(status, 400)
            self.assertEqual(json.loads(data)["reason"], "OTHER_CONTROLLER")
            self.assertEqual(self.request("POST", path, body={"id": "o2"}, client="dueno")[0], 200)
        self.assertEqual(self.request("POST", "/api/pausa", body={"id": "p1"}, client="otro")[0], 200)

    def test_invalid_body_is_rejected(self) -> None:
        self.assertEqual(self.request("POST", "/api/pausa", raw=b"no json")[0], 400)
        self.assertEqual(self.request("POST", "/api/pausa", raw=b"x" * 5000)[0], 413)
        status, data, _ = self.request("POST", "/api/pausa", body={"otro": 1})
        self.assertEqual(status, 400)
        self.assertEqual(json.loads(data)["reason"], "INVALID_INTENT_ID")
        self.assertEqual(self.bus.commands, [])

    def test_get_on_command_route_is_405(self) -> None:
        self.assertEqual(self.request("GET", "/api/pausa")[0], 405)


class BusWithoutCommandsTests(_Base):

    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.bus = type("OldBus", (ControlBus,), {"submit_command": None})(arbiter=StopArbiter())
        self.server = build_panel(self.bus, host="127.0.0.1", port=0, token=TOKEN)
        self.server.start()
        host, port = self.server.address
        self.base = f"http://{host}:{port}"

    def test_503_when_bus_has_no_submit_command(self) -> None:
        for path in ("/api/pausa", "/api/examinar", "/api/sortear", "/api/seguir"):
            status, data, _ = self.request("POST", path, body={"id": "a"})
            self.assertEqual(status, 503)
            self.assertEqual(json.loads(data)["reason"], "COMMANDS_UNAVAILABLE")


class RearmRouteTests(_Base):
    def make_kwargs(self) -> dict:
        self.names: list[str] = []

        def on_rearm(name: str) -> BusReply:
            self.names.append(name)
            return BusReply(name != "Pendiente", "REARM_REQUESTED" if name != "Pendiente" else "REARM_PENDING")

        return {"on_rearm": on_rearm}

    def test_valid_name_calls_callback(self) -> None:
        status, data, _ = self.request("POST", "/api/rearmar", body={"nombre": "Ana-María López", "confirmo": True})
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(data)["reason"], "REARM_REQUESTED")
        self.assertEqual(self.names, ["Ana-María López"])

    def test_confirmation_is_required(self) -> None:
        for body in ({"nombre": "Ana"}, {"nombre": "Ana", "confirmo": False}, {"nombre": "Ana", "confirmo": "true"}):
            status, data, _ = self.request("POST", "/api/rearmar", body=body)
            self.assertEqual(status, 400)
            self.assertEqual(json.loads(data)["reason"], "CONFIRMATION_REQUIRED")
        self.assertEqual(self.names, [])

    def test_rejected_reply_is_409(self) -> None:
        status, data, _ = self.request("POST", "/api/rearmar", body={"nombre": "Pendiente", "confirmo": True})
        self.assertEqual(status, 409)
        self.assertFalse(json.loads(data)["accepted"])

    def test_invalid_names(self) -> None:
        for name in ("A", "x" * 41, "a;b", "ab\n", " Ana", "Ana ", "12", "--", "../..", "Zoë", None, 5, ["Ana"]):
            status, data, _ = self.request("POST", "/api/rearmar", body={"nombre": name, "confirmo": True})
            self.assertEqual(status, 400, repr(name))
            self.assertEqual(json.loads(data)["reason"], "INVALID_NAME")
        self.assertEqual(self.names, [])


class RearmUnavailableTests(_Base):
    def test_503_without_callback(self) -> None:
        status, data, _ = self.request("POST", "/api/rearmar", body={"nombre": "Ana"})
        self.assertEqual(status, 503)
        self.assertEqual(json.loads(data)["reason"], "REARM_UNAVAILABLE")

    def test_callback_exception_is_500_without_leak(self) -> None:
        def boom(name):
            raise RuntimeError(TOKEN)
        server = build_panel(self.bus, host="127.0.0.1", port=0, token=TOKEN, on_rearm=boom)
        server.start()
        try:
            host, port = server.address
            req = urllib.request.Request(f"http://{host}:{port}/api/rearmar", data=b'{"nombre":"Ana","confirmo":true}', method="POST",
                                         headers={"X-Panel-Token": TOKEN, "Content-Type": "application/json"})
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(req, timeout=5)
            body = ctx.exception.read()
            ctx.exception.close()
            self.assertEqual(ctx.exception.code, 500)
            self.assertNotIn(TOKEN.encode(), body)
        finally:
            server.stop()


class NamedPhotoTests(_Base):
    def make_kwargs(self) -> dict:
        root = Path(self.tmp.name)
        (root / "ok.jpg").write_bytes(b"\xff\xd8jpg")
        (root / "grafico.png").write_bytes(b"\x89PNGdata")
        (root / "nota.txt").write_text("secreto")
        (root / "ultima.jpg").write_bytes(b"\xff\xd8ultima")
        self.lookups: list[str] = []

        def lookup(name: str):
            self.lookups.append(name)
            candidate = root / name
            return candidate if candidate.exists() else None

        return {"photo_lookup": lookup, "latest_photo": lambda: root / "ultima.jpg"}

    def test_named_photo_served_with_mime(self) -> None:
        status, data, headers = self.request("GET", "/api/foto?nombre=ok.jpg")
        self.assertEqual((status, data, headers["Content-Type"]), (200, b"\xff\xd8jpg", "image/jpeg"))
        status, data, headers = self.request("GET", "/api/foto?nombre=grafico.png")
        self.assertEqual((status, headers["Content-Type"]), (200, "image/png"))

    def test_without_name_returns_latest(self) -> None:
        status, data, _ = self.request("GET", "/api/foto")
        self.assertEqual((status, data), (200, b"\xff\xd8ultima"))
        self.assertEqual(self.lookups, [])

    def test_requires_token(self) -> None:
        self.assertEqual(self.request("GET", "/api/foto?nombre=ok.jpg", token=None)[0], 403)

    def test_path_traversal_and_bad_names_never_reach_lookup(self) -> None:
        for name in ("../ok.jpg", "..%2Fok.jpg", "a/b.jpg", "a%5Cb.jpg", "ok.jpg%00.txt", "nota.txt", "ok", "",
                     "a..b.jpg", "x" * 81 + ".jpg", "ok.jpg&nombre=nota.txt", "C:%5Cx.jpg", "ok.gif"):
            status, _, _ = self.request("GET", "/api/foto?nombre=" + name)
            self.assertEqual(status, 400, name)
        self.assertEqual(self.lookups, [])

    def test_missing_named_photo_is_404(self) -> None:
        self.assertEqual(self.request("GET", "/api/foto?nombre=falta.jpg")[0], 404)

    def test_without_lookup_named_photo_is_404(self) -> None:
        server = build_panel(self.bus, host="127.0.0.1", port=0, token=TOKEN)
        server.start()
        try:
            host, port = server.address
            req = urllib.request.Request(f"http://{host}:{port}/api/foto?nombre=ok.jpg", headers={"X-Panel-Token": TOKEN})
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(req, timeout=5)
            ctx.exception.close()
            self.assertEqual(ctx.exception.code, 404)
        finally:
            server.stop()


class PageH4PlusTests(unittest.TestCase):
    def test_new_sections_and_ids_exist(self) -> None:
        for ident in ("pausa", "examinar", "inicio", "parada", "obst_caja", "seguir", "sortear", "c_offline", "off_estado",
                      "off_foto", "off_api", "off_local", "lista_off", "off_enlace_banner", "c_sensores", "s_dist",
                      "obst_si_no", "s_g0", "s_g1", "s_g2", "s_bat", "s_vel", "fases", "c_progreso", "lista_examenes",
                      "c_supervisor", "rearm_nombre", "rearmar"):
            self.assertIn(f'id="{ident}"', PAGE_HTML, ident)
        for text in ("SIN CONEXI&Oacute;N", "Obst&aacute;culo delante", "Sensores en vivo", "Progreso en la pista"):
            self.assertIn(text, PAGE_HTML)

    def test_page_uses_new_endpoints_and_resume_on_pause(self) -> None:
        for path in ("/api/pausa", "/api/examinar", "/api/seguir", "/api/sortear", "/api/rearmar", "/api/foto?nombre="):
            self.assertIn(path, PAGE_HTML)
        self.assertIn('(linkPaused || manualPaused || puedeContinuar) ? "reanudar-"', PAGE_HTML)

    def test_no_external_resources_and_old_features_kept(self) -> None:
        self.assertNotRegex(PAGE_HTML, r"(src|href)=\"https?://")
        for text in ("SUPERA 1 s", "POLL_MS = 300", "api/latido", "mapa_caja"):
            self.assertIn(text, PAGE_HTML)

    @unittest.skipUnless(shutil.which("node"), "node no disponible")
    def test_script_passes_node_check(self) -> None:
        script = re.search(r"<script>(.*)</script>", PAGE_HTML, re.S).group(1)
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder) / "panel.js"
            target.write_text(script, encoding="utf-8")
            result = subprocess.run(["node", "--check", str(target)], capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
