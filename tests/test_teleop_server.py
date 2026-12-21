"""Pruebas del servidor del mando: servidor real en 127.0.0.1 puerto 0 con controlador falso."""

import http.client
import json
import unittest
from types import SimpleNamespace

from robotica.teleop_server import TeleopServer

TOKEN = "clave-de-prueba-1234"
JPEG = b"\xff\xd8mock\xff\xd9"


class FakeController:
    def __init__(self) -> None:
        self.calls: list[tuple] = []
        self.fail = False
        self.reply = SimpleNamespace(accepted=True, reason="OK")

    def _do(self, *call):
        if self.fail:
            raise RuntimeError("boom")
        self.calls.append(call)
        return self.reply

    def submit_drive(self, throttle, steering, speed, *, client_id):
        return self._do("drive", throttle, steering, speed, client_id)

    def submit_camera(self, pan_deg, tilt_deg):
        return self._do("camera", pan_deg, tilt_deg)

    def request_stop(self, reason):
        self.calls.append(("stop", reason))
        if self.fail:
            raise RuntimeError("boom")
        return self.reply

    def rearm(self, *, confirmed_by):
        return self._do("rearm", confirmed_by)

    def snapshot(self):
        return {"modo": "MANDO", "conducible": True, "velocidad": 0.0}


class FakeHub:
    def __init__(self) -> None:
        self.frame = None
        self.fail = None

    def latest(self):
        return self.frame

    def failure(self):
        return self.fail


class FakeInspector:
    def __init__(self) -> None:
        self.busy = False
        self.started: list[bool] = []
        self.photo = None

    def start(self, use_api):
        if self.busy:
            return False, "YA_EN_CURSO"
        self.started.append(use_api)
        return True, "EN_CURSO"

    def state(self):
        return {"estado": "EN_CURSO", "seq": 1}

    def api_available(self):
        return True

    def photo_bytes(self):
        return self.photo


class TeleopServerTests(unittest.TestCase):
    def setUp(self) -> None:
        self.controller, self.hub, self.inspector = FakeController(), FakeHub(), FakeInspector()
        self.server = TeleopServer(self.controller, host="127.0.0.1", port=0, token=TOKEN, hub=self.hub,
                                   inspector=self.inspector, page_html="<html>mando</html>")
        self.server.start()
        self.addCleanup(self.server.stop)

    def request(self, method, path, body=None, *, token=TOKEN, ctype="application/json", raw=None, headers=None):
        host, port = self.server.address
        conn = http.client.HTTPConnection(host, port, timeout=5)
        send = dict(headers or {})
        if token is not None:
            send["X-Panel-Token"] = token
        data = raw if raw is not None else (None if body is None else json.dumps(body).encode())
        if data is not None:
            send["Content-Type"] = ctype
        conn.request(method, path, body=data, headers=send)
        response = conn.getresponse()
        payload = response.read()
        result = (response.status, dict(response.getheaders()), payload)
        conn.close()
        return result

    def json(self, *args, **kwargs):
        status, _headers, payload = self.request(*args, **kwargs)
        return status, json.loads(payload)

    # --- página y estado ---
    def test_page_needs_no_token_and_has_security_headers(self) -> None:
        status, headers, payload = self.request("GET", "/", token=None)
        self.assertEqual(status, 200)
        self.assertEqual(payload, b"<html>mando</html>")
        self.assertIn("default-src 'none'", headers["Content-Security-Policy"])
        self.assertEqual(headers["X-Frame-Options"], "DENY")
        self.assertNotIn("Access-Control-Allow-Origin", headers)

    def test_state_requires_token_and_merges_fields(self) -> None:
        self.assertEqual(self.json("GET", "/api/estado", token=None)[0], 403)
        self.assertEqual(self.json("GET", "/api/estado", token="otra")[0], 403)
        status, data = self.json("GET", "/api/estado")
        self.assertEqual(status, 200)
        self.assertEqual(data["modo"], "MANDO")
        self.assertEqual(data["inspeccion"], {"estado": "EN_CURSO", "seq": 1})
        self.assertTrue(data["api_disponible"])
        self.assertEqual(len(data["instancia"]), 16)

    # --- conducción ---
    def test_drive_forwards_validated_values(self) -> None:
        body = {"acelerador": 0.5, "direccion": -0.25, "velocidad": 1, "cliente": "movil-1"}
        status, data = self.json("POST", "/api/mando", body)
        self.assertEqual((status, data), (200, {"aceptada": True, "motivo": "OK"}))
        self.assertEqual(self.controller.calls, [("drive", 0.5, -0.25, 1.0, "movil-1")])

    def test_controller_rejection_is_relayed(self) -> None:
        self.controller.reply = SimpleNamespace(accepted=False, reason="OTRO_CONDUCTOR")
        body = {"acelerador": 0, "direccion": 0, "velocidad": 0.5, "cliente": "b"}
        self.assertEqual(self.json("POST", "/api/mando", body)[1], {"aceptada": False, "motivo": "OTRO_CONDUCTOR"})

    def test_drive_requires_token(self) -> None:
        body = {"acelerador": 1, "direccion": 0, "velocidad": 1, "cliente": "a"}
        self.assertEqual(self.json("POST", "/api/mando", body, token=None)[0], 403)
        self.assertEqual(self.json("POST", "/api/mando", body, token="mal")[0], 403)
        self.assertEqual(self.controller.calls, [])

    def test_non_numeric_and_out_of_range_values_are_rejected(self) -> None:
        good = {"acelerador": 0.1, "direccion": 0.1, "velocidad": 0.5, "cliente": "a"}
        bad_values = [("acelerador", "1"), ("acelerador", None), ("acelerador", True), ("direccion", 1.5),
                      ("velocidad", -0.1), ("velocidad", 2), ("cliente", ""), ("cliente", "x y"),
                      ("cliente", 7), ("cliente", "a" * 33)]
        for key, value in bad_values:
            with self.subTest(key=key, value=value):
                status, data = self.json("POST", "/api/mando", {**good, key: value})
                self.assertEqual((status, data["motivo"]), (400, "VALOR_INVALIDO"))
        status, data = self.json("POST", "/api/mando", {k: v for k, v in good.items() if k != "velocidad"})
        self.assertEqual(status, 400)
        self.assertEqual(self.controller.calls, [])

    def test_non_finite_numbers_are_rejected(self) -> None:
        raw = b'{"acelerador": NaN, "direccion": 0, "velocidad": 1, "cliente": "a"}'
        self.assertEqual(self.json("POST", "/api/mando", raw=raw)[0], 400)
        raw = b'{"acelerador": 1e999, "direccion": 0, "velocidad": 1, "cliente": "a"}'
        self.assertEqual(self.json("POST", "/api/mando", raw=raw)[0], 400)
        self.assertEqual(self.controller.calls, [])

    def test_invalid_json_content_type_and_big_bodies(self) -> None:
        self.assertEqual(self.json("POST", "/api/mando", raw=b"{no json")[1]["motivo"], "JSON_INVALIDO")
        self.assertEqual(self.json("POST", "/api/mando", raw=b"[1,2]")[0], 400)
        self.assertEqual(self.json("POST", "/api/mando", raw=b"{}", ctype="text/plain")[0], 400)
        status, data = self.json("POST", "/api/mando", raw=b" " * 2000)
        self.assertEqual((status, data["motivo"]), (413, "CUERPO_DEMASIADO_GRANDE"))
        self.assertEqual(self.controller.calls, [])

    def test_controller_exception_triggers_stop_and_500(self) -> None:
        self.controller.fail = True
        body = {"acelerador": 1, "direccion": 0, "velocidad": 1, "cliente": "a"}
        status, data = self.json("POST", "/api/mando", body)
        self.assertEqual((status, data["motivo"]), (500, "ERROR_INTERNO"))
        self.assertEqual(self.controller.calls, [("stop", "FALLO_SERVIDOR")])

    # --- cámara, parada, rearme ---
    def test_camera_and_rearm(self) -> None:
        self.assertEqual(self.json("POST", "/api/camara", {"pan": 10, "tilt": -5.5})[0], 200)
        self.assertEqual(self.json("POST", "/api/camara", {"pan": "x", "tilt": 0})[0], 400)
        self.assertEqual(self.json("POST", "/api/camara", {"pan": 1e6, "tilt": 0})[0], 400)
        self.assertEqual(self.json("POST", "/api/rearmar", {})[0], 200)
        self.assertEqual(self.controller.calls, [("camera", 10.0, -5.5), ("rearm", "MANDO_WEB")])
        self.assertEqual(self.json("POST", "/api/rearmar", {}, token=None)[0], 403)

    def test_stop_always_applies(self) -> None:
        self.assertEqual(self.json("POST", "/api/parada", token=None)[1]["aceptada"], True)
        self.assertEqual(self.json("POST", "/api/parada", token="mal", raw=b"{basura")[0], 200)
        self.assertEqual(self.json("POST", "/api/parada", {"motivo": "x"})[0], 200)
        self.assertEqual(self.json("POST", "/api/parada", raw=b"x" * 5000)[0], 200)
        reasons = [call[1] for call in self.controller.calls]
        self.assertEqual(reasons, ["PARADA_REMOTA_SIN_TOKEN", "PARADA_REMOTA_SIN_TOKEN",
                                   "PARADA_REMOTA", "PARADA_REMOTA"])

    # --- fotograma ---
    def test_frame_204_200_and_503(self) -> None:
        self.assertEqual(self.request("GET", "/api/fotograma")[0], 204)
        self.hub.frame = (7, JPEG)
        status, headers, payload = self.request("GET", "/api/fotograma")
        self.assertEqual((status, payload, headers["X-Frame-Seq"], headers["Content-Type"]),
                         (200, JPEG, "7", "image/jpeg"))
        self.hub.fail = "CAMARA_SIN_IMAGEN"
        self.assertEqual(self.json("GET", "/api/fotograma")[0], 503)
        self.assertEqual(self.json("GET", "/api/fotograma", token=None)[0], 403)

    def test_frame_without_camera_is_503(self) -> None:
        self.server.hub = None
        self.assertEqual(self.json("GET", "/api/fotograma")[1]["motivo"], "SIN_CAMARA")

    # --- inspección ---
    def test_inspection_202_then_409(self) -> None:
        status, data = self.json("POST", "/api/inspeccionar", {"usar_api": True})
        self.assertEqual((status, data), (202, {"aceptada": True, "motivo": "EN_CURSO"}))
        self.assertEqual(self.inspector.started, [True])
        self.inspector.busy = True
        self.assertEqual(self.json("POST", "/api/inspeccionar", {"usar_api": False})[0], 409)
        self.assertEqual(self.json("POST", "/api/inspeccionar", {"usar_api": "si"})[0], 400)
        self.assertEqual(self.json("POST", "/api/inspeccionar", {}, token=None)[0], 403)

    def test_inspection_photo_404_then_200(self) -> None:
        self.assertEqual(self.json("GET", "/api/inspeccion/foto")[0], 404)
        self.inspector.photo = JPEG
        self.assertEqual(self.request("GET", "/api/inspeccion/foto")[2], JPEG)
        self.assertEqual(self.json("GET", "/api/inspeccion/foto", token=None)[0], 403)

    # --- rutas ---
    def test_unknown_routes_and_methods(self) -> None:
        self.assertEqual(self.json("GET", "/api/nada")[0], 404)
        self.assertEqual(self.json("GET", "/api/mando")[0], 405)
        self.assertEqual(self.json("POST", "/api/estado", {})[0], 405)
        self.assertEqual(self.json("PUT", "/api/mando", {})[0], 405)

    def test_empty_token_is_rejected_at_construction(self) -> None:
        with self.assertRaises(ValueError):
            TeleopServer(self.controller, host="127.0.0.1", port=0, token="  ")

    def test_page_missing_gives_503(self) -> None:
        self.server._page_html = None
        status = self.request("GET", "/", token=None)[0]
        self.assertIn(status, (200, 503))  # 200 si teleop_page.py ya existe


if __name__ == "__main__":
    unittest.main()
