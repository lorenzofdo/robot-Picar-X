"""Endurecimiento del servidor del mando: seq, desbordes, token, reserva de conexiones, cierre."""

import http.client
import json
import socket
import time
import unittest

import test_teleop_server as base
from robotica.teleop_server import MIN_TOKEN_LENGTH, TeleopServer


class SeqController(base.FakeController):
    def submit_drive(self, throttle, steering, speed, *, client_id, seq=None):
        return self._do("drive", throttle, steering, speed, client_id, seq)


class ServerBase(unittest.TestCase):
    def setUp(self) -> None:
        self.controller, self.inspector = SeqController(), base.FakeInspector()
        self.server = TeleopServer(self.controller, host="127.0.0.1", port=0, token=base.TOKEN,
                                   hub=base.FakeHub(), inspector=self.inspector, page_html="<html></html>")
        self.server.start()
        self.addCleanup(self.server.stop)

    def post(self, path, body=None, *, raw=None, conn=None):
        host, port = self.server.address
        own = conn or http.client.HTTPConnection(host, port, timeout=5)
        data = raw if raw is not None else json.dumps(body).encode()
        own.request("POST", path, body=data,
                    headers={"X-Panel-Token": base.TOKEN, "Content-Type": "application/json"})
        response = own.getresponse()
        result = response.status, json.loads(response.read())
        if conn is None:
            own.close()
        return result


class NumericParsingTests(ServerBase):
    def test_huge_integer_is_400_not_a_stop(self) -> None:
        raw = (b'{"acelerador": 1' + b"0" * 400 + b', "direccion": 0, "velocidad": 1, "cliente": "a"}')
        status, data = self.post("/api/mando", raw=raw)
        self.assertEqual((status, data["motivo"]), (400, "VALOR_INVALIDO"))
        self.assertEqual(self.controller.calls, [])
        status, data = self.post("/api/camara", raw=b'{"pan": 1' + b"0" * 400 + b', "tilt": 0}')
        self.assertEqual((status, data["motivo"]), (400, "VALOR_INVALIDO"))
        self.assertEqual(self.controller.calls, [])


class SeqTests(ServerBase):
    BODY = {"acelerador": 0.5, "direccion": 0, "velocidad": 1, "cliente": "movil"}

    def test_seq_is_forwarded_when_present(self) -> None:
        self.assertEqual(self.post("/api/mando", {**self.BODY, "seq": 7})[0], 200)
        self.assertEqual(self.controller.calls[-1], ("drive", 0.5, 0.0, 1.0, "movil", 7))

    def test_seq_is_optional(self) -> None:
        self.assertEqual(self.post("/api/mando", self.BODY)[0], 200)
        self.assertEqual(self.controller.calls[-1][-1], None)

    def test_invalid_seq_is_400(self) -> None:
        for bad in (-1, True, 1.5, "3", None, 2 ** 60):
            status, data = self.post("/api/mando", {**self.BODY, "seq": bad})
            self.assertEqual((status, data["motivo"]), (400, "VALOR_INVALIDO"), bad)
        self.assertEqual(self.controller.calls, [])


class TokenTests(unittest.TestCase):
    def test_short_token_is_rejected_by_the_server(self) -> None:
        for token in ("", "  ", "x" * (MIN_TOKEN_LENGTH - 1)):
            with self.assertRaises(ValueError):
                TeleopServer(base.FakeController(), host="127.0.0.1", port=0, token=token)
        server = TeleopServer(base.FakeController(), host="127.0.0.1", port=0, token="x" * MIN_TOKEN_LENGTH)
        server.stop()


class ConnectionReservationTests(ServerBase):
    def test_one_ip_cannot_exhaust_the_slots(self) -> None:
        self.server._httpd.per_ip_limit = 2
        host, port = self.server.address
        held = [socket.create_connection((host, port), timeout=3) for _ in range(2)]
        time.sleep(0.3)
        try:
            extra = socket.create_connection((host, port), timeout=3)
            extra.sendall(b"GET / HTTP/1.1\r\nHost: x\r\n\r\n")
            try:
                answer = extra.recv(100)
            except ConnectionError:  # Windows avisa con un reset en vez de un cierre limpio
                answer = b""
            self.assertEqual(answer, b"")  # cerrada sin atender
            extra.close()
            held.pop().close()
            time.sleep(0.3)
            self.assertEqual(self.post("/api/parada", {})[0], 200)  # la parada vuelve a caber
        finally:
            for sock in held:
                sock.close()

    def test_total_capacity_exceeds_per_ip_limit(self) -> None:
        httpd = self.server._httpd
        self.assertGreater(httpd.total_limit, httpd.per_ip_limit * 3)


class ClosingTests(ServerBase):
    def test_keep_alive_connection_cannot_drive_after_close(self) -> None:
        host, port = self.server.address
        conn = http.client.HTTPConnection(host, port, timeout=5)
        body = {"acelerador": 1, "direccion": 0, "velocidad": 1, "cliente": "a"}
        self.assertEqual(self.post("/api/mando", body, conn=conn)[0], 200)
        self.server.stop()
        status, data = self.post("/api/mando", body, conn=conn)
        self.assertEqual((status, data), (503, {"aceptada": False, "motivo": "CERRADO"}))
        self.assertEqual(len(self.controller.calls), 1)
        self.assertEqual(self.post("/api/camara", {"pan": 1, "tilt": 1}, conn=conn)[1]["motivo"], "CERRADO")
        self.assertEqual(self.post("/api/parada", {}, conn=conn)[0], 200)  # la parada sigue funcionando
        conn.close()


class InspectionCooldownTests(ServerBase):
    def test_cooldown_maps_to_429(self) -> None:
        self.inspector.start = lambda use_api: (False, "ENFRIAMIENTO")
        status, data = self.post("/api/inspeccionar", {"usar_api": True})
        self.assertEqual((status, data), (429, {"aceptada": False, "motivo": "ENFRIAMIENTO"}))


if __name__ == "__main__":
    unittest.main()
