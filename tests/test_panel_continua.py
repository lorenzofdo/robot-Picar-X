"""Panel de misión continua: rutas REINICIAR/MODO/VELOCIDAD y controles de la página."""
import json
import unittest
import urllib.error
import urllib.request

from robotica.control_bus import BusReply, ControlBus
from robotica.stop_arbiter import StopArbiter
from robotica.web_panel import build_panel
from robotica.web_panel_page import PAGE_HTML

TOKEN = "clave-de-prueba"


class _FakeBus(ControlBus):
    """Bus con los mandos nuevos: acepta modos conocidos y velocidades en rango."""

    def __init__(self) -> None:
        super().__init__(arbiter=StopArbiter())
        self.calls: list[tuple] = []

    def submit_command(self, kind, intent_id):
        self.calls.append((kind, intent_id))
        return BusReply(True, "QUEUED")

    def submit_mode(self, mode, intent_id):
        self.calls.append(("MODO", mode, intent_id))
        return BusReply(True, "QUEUED") if mode in ("LINEA", "RAMPA", "RECTO") else BusReply(False, "INVALID_MODE")

    def submit_speed(self, speed, intent_id):
        self.calls.append(("VEL", speed, intent_id))
        return BusReply(True, "QUEUED") if 0.2 <= speed <= 1.0 else BusReply(False, "INVALID_SPEED")


class _OldBus(ControlBus):
    """Misión antigua: sin los métodos nuevos."""

    submit_mode = None
    submit_speed = None


class _RoutesBase(unittest.TestCase):
    BUS = _FakeBus

    def setUp(self) -> None:
        self.bus = self.BUS() if self.BUS is _FakeBus else self.BUS(arbiter=StopArbiter())
        self.server = build_panel(self.bus, host="127.0.0.1", port=0, token=TOKEN)
        self.server.start()
        host, port = self.server.address
        self.base = f"http://{host}:{port}"

    def tearDown(self) -> None:
        self.server.stop()

    def post(self, path, body=None, *, token=TOKEN, raw=None):
        data = raw if raw is not None else json.dumps(body).encode()
        req = urllib.request.Request(self.base + path, data=data, method="POST")
        req.add_header("Content-Type", "application/json")
        if token is not None:
            req.add_header("X-Panel-Token", token)
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, json.loads(resp.read())
        except urllib.error.HTTPError as error:
            payload = error.read()
            error.close()
            return error.code, json.loads(payload)


class ContinuaRoutesTests(_RoutesBase):
    def test_valid_orders_reach_the_bus(self) -> None:
        self.assertEqual(self.post("/api/reiniciar", {"id": "r1"})[0], 200)
        self.assertEqual(self.post("/api/modo", {"modo": "RAMPA", "intent_id": "m1"})[0], 200)
        self.assertEqual(self.post("/api/velocidad", {"velocidad": 0.45, "intent_id": "v1"})[0], 200)
        self.assertEqual(self.bus.calls, [("REINICIAR", "r1"), ("MODO", "RAMPA", "m1"), ("VEL", 0.45, "v1")])

    def test_token_and_json_are_required(self) -> None:
        for path, body in (("/api/reiniciar", {}), ("/api/modo", {"modo": "LINEA"}), ("/api/velocidad", {"velocidad": 0.4})):
            with self.subTest(path=path):
                self.assertEqual(self.post(path, body, token=None)[0], 403)
                self.assertEqual(self.post(path, raw=b"{no json")[0], 400)
        self.assertEqual(self.bus.calls, [])

    def test_invalid_values_are_rejected(self) -> None:
        self.assertEqual(self.post("/api/modo", {"modo": "VOLAR", "intent_id": "a"}), (400, {"accepted": False, "reason": "INVALID_MODE"}))
        self.assertEqual(self.post("/api/modo", {"modo": 3})[1]["reason"], "INVALID_MODE")
        self.assertEqual(self.post("/api/velocidad", {"velocidad": 2.0, "intent_id": "b"})[1]["reason"], "INVALID_SPEED")
        for bad in ("rapido", True, None):
            with self.subTest(bad=bad):
                self.assertEqual(self.post("/api/velocidad", {"velocidad": bad})[1]["reason"], "INVALID_SPEED")


class ContinuaSinMetodosTests(_RoutesBase):
    BUS = _OldBus

    def test_missing_bus_methods_give_503_unavailable(self) -> None:
        self.assertEqual(self.post("/api/modo", {"modo": "LINEA"}), (503, {"accepted": False, "reason": "UNAVAILABLE"}))
        self.assertEqual(self.post("/api/velocidad", {"velocidad": 0.4})[0], 503)


class ContinuaPageTests(unittest.TestCase):
    def test_page_has_new_controls(self) -> None:
        for ident in ("modo_caja", "vel_caja", "vel_menos", "vel_mas", "vel_rango", "vel_auto", "reiniciar", "pausa_motivo", "h4_res"):
            self.assertIn(f'id="{ident}"', PAGE_HTML)
        for modo in ("LINEA", "RAMPA", "RECTO"):
            self.assertIn(f'data-modo="{modo}"', PAGE_HTML)
        self.assertIn('aria-live="polite"', PAGE_HTML)

    def test_page_text_logic_and_routes(self) -> None:
        for fragment in ('"CONTINUAR"', "s.puede_continuar", "s.ha_empezado", "LINEA_PERDIDA", "RECUPERACION",
                         "/api/reiniciar", "/api/modo", "/api/velocidad", "\\u00bfReiniciar la misi"):
            self.assertIn(fragment, PAGE_HTML)
        self.assertIn('"reanudar-"', PAGE_HTML)
        self.assertIn('id="parada"', PAGE_HTML)

    def test_new_controls_hide_when_keys_missing(self) -> None:
        self.assertIn('id="h4_caja" hidden', PAGE_HTML)
        self.assertIn('show("modo_caja", !!modo)', PAGE_HTML)
        self.assertIn('show("vel_caja", !!vel)', PAGE_HTML)


if __name__ == "__main__":
    unittest.main()
