"""App de incidencias: servidor real en 127.0.0.1:0 con archivos temporales."""

import http.client
import json
import os
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path

from robotica.app_store import AppStore
from robotica.app_users import OPERATOR, AppUsers
from robotica.incident_app import IncidentAppServer
from robotica.incident_app_cli import synthetic_jpeg
from robotica.incident_log import IncidentLog
from robotica.zones import load_zones

ROOT = Path(__file__).resolve().parent.parent
NOW = datetime(2026, 12, 1, 10, 0, tzinfo=timezone.utc)


class AppTestCase(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.base = Path(self._tmp.name)
        self.photos = self.base / "capturas"
        self.photos.mkdir()
        self.photo = self.photos / "a.jpg"
        self.photo.write_bytes(synthetic_jpeg())
        zones = load_zones(ROOT / "config" / "zonas.example.json")
        self.log = IncidentLog(self.base / "incidencias.jsonl")
        self.users = AppUsers(self.base / "app_usuarios.json")
        self.tokens = {u: self.users.create(u) for u in ("R1", "R2", OPERATOR)}
        self.state_path = self.base / "robot_estado.json"
        self.store = AppStore(incidents_path=self.log.path, app_path=self.base / "app.jsonl", zones=zones)
        self.app = IncidentAppServer(self.store, self.users, host="127.0.0.1", port=0, zones=zones,
                                     robot_state_path=self.state_path, photo_dirs=[self.photos])
        self.app.start()
        self.inc = self.add_incident()

    def tearDown(self):
        self.app.stop()
        self._tmp.cleanup()

    def add_incident(self, photo=None, assignees=("R1",), **extra) -> str:
        values = dict(decision="INCIDENCIA", confidence=0.9, reason="WASTE", category="plastico",
                      station_id="B", now=NOW, location={"x_cm": 50, "y_cm": 10}, zone="Z1",
                      assignees=assignees, photo=photo or self.photo)
        values.update(extra)
        result = self.log.record(**values)
        self.assertTrue(result.ok, result.reason)
        return result.incident.incident_id

    def call(self, method, path, user=None, body=None, headers=None, raw=None):
        host, port = self.app.address
        conn = http.client.HTTPConnection(host, port, timeout=5)
        hdrs = dict(headers or {})
        if user:
            hdrs["X-App-Token"] = self.tokens[user]
        data = raw
        if body is not None:
            data = json.dumps(body).encode()
        if data is not None:
            hdrs.setdefault("Content-Type", "application/json")
        try:
            conn.request(method, path, body=data, headers=hdrs)
            resp = conn.getresponse()
            return resp.status, resp.read(), resp
        finally:
            conn.close()

    def jcall(self, *args, **kwargs):
        status, payload, _ = self.call(*args, **kwargs)
        return status, json.loads(payload)


class AuthTests(AppTestCase):
    def test_page_is_public_with_csp(self):
        status, payload, resp = self.call("GET", "/")
        self.assertEqual(status, 200)
        self.assertIn(b"<html", payload)
        self.assertIn("default-src 'none'", resp.getheader("Content-Security-Policy"))
        self.assertIsNone(resp.getheader("Access-Control-Allow-Origin"))

    def test_api_without_or_with_bad_token_is_401(self):
        for path in ("/api/yo", "/api/incidencias", "/api/mapa", "/api/foto?id=x", "/api/nada"):
            self.assertEqual(self.call("GET", path)[0], 401, path)
            self.assertEqual(self.call("GET", path, headers={"X-App-Token": "mal"})[0], 401, path)
        self.assertEqual(self.call("POST", "/api/aviso", body={"id": self.inc})[0], 401)

    def test_yo_returns_user_alias_and_operator_flag(self):
        self.assertEqual(self.jcall("GET", "/api/yo", "R1")[1],
                         {"usuario": "R1", "alias": "Responsable A", "es_operador": False})
        self.assertTrue(self.jcall("GET", "/api/yo", OPERATOR)[1]["es_operador"])

    def test_map_has_zones(self):
        data = self.jcall("GET", "/api/mapa", "R1")[1]
        self.assertEqual(data["mapa"]["ancho_cm"], 400)
        self.assertEqual(len(data["zonas"]), 3)

    def test_unknown_route_and_wrong_method(self):
        self.assertEqual(self.call("GET", "/otra")[0], 404)
        self.assertEqual(self.call("PUT", "/api/yo", "R1")[0], 405)
        self.assertEqual(self.call("GET", "/api/aviso", "R1")[0], 405)


class ListTests(AppTestCase):
    def test_list_has_can_and_robot_null_without_file(self):
        data = self.jcall("GET", "/api/incidencias", "R1")[1]
        self.assertEqual(len(data["incidencias"]), 1)
        self.assertTrue(data["incidencias"][0]["can"]["recogida"])
        self.assertIsNone(data["robot"])
        self.assertIn("generado", data)

    def test_robot_state_is_published(self):
        self.state_path.write_text(json.dumps({"x_cm": 10, "y_cm": -5, "rumbo_deg": 90,
                                               "estado": "BUSCANDO", "hora": "t", "secreto": 1}))
        robot = self.jcall("GET", "/api/incidencias", "R1")[1]["robot"]
        self.assertEqual(robot, {"x_cm": 10.0, "y_cm": -5.0, "rumbo_deg": 90.0,
                                 "estado": "BUSCANDO", "hora": "t"})

    def test_invalid_robot_state_is_null(self):
        self.state_path.write_text("{no json")
        self.assertIsNone(self.jcall("GET", "/api/incidencias", "R1")[1]["robot"])
        self.state_path.write_text(json.dumps({"x_cm": "a", "y_cm": 1, "rumbo_deg": 0}))
        self.assertIsNone(self.jcall("GET", "/api/incidencias", "R1")[1]["robot"])

    def test_mias_filters_by_assignee(self):
        other = self.add_incident(assignees=("R2",))
        mine = self.jcall("GET", "/api/incidencias?mias=1", "R1")[1]["incidencias"]
        self.assertEqual([i["incident_id"] for i in mine], [self.inc])
        everyone = self.jcall("GET", "/api/incidencias", "R1")[1]["incidencias"]
        self.assertEqual({i["incident_id"] for i in everyone}, {self.inc, other})
        self.assertEqual(self.jcall("GET", "/api/incidencias?mias=1", OPERATOR)[1]["incidencias"], [])


class SearchMapTests(AppTestCase):
    def setUp(self):
        super().setUp()
        self.map_path = self.base / "robot_mapa.json"

    def valid_map(self):
        return {"width_cm": 400, "height_cm": 300, "cell_cm": 10,
                "cells": [[0, 0, -1], [10, 0, 1], [20, -10, 1]], "target": [30, 5], "blacklist": 2}

    def test_requires_token(self):
        self.map_path.write_text(json.dumps(self.valid_map()))
        self.assertEqual(self.call("GET", "/api/mapa_busqueda")[0], 401)
        self.assertEqual(self.call("GET", "/api/mapa_busqueda", headers={"X-App-Token": "mal"})[0], 401)

    def test_absent_is_404(self):
        self.assertEqual(self.jcall("GET", "/api/mapa_busqueda", "R1")[0], 404)

    def test_valid_map_is_served(self):
        self.map_path.write_text(json.dumps(self.valid_map()))
        status, data = self.jcall("GET", "/api/mapa_busqueda", "R1")
        self.assertEqual(status, 200)
        self.assertEqual(len(data["cells"]), 3)
        self.assertEqual(data["target"], [30.0, 5.0])
        self.assertEqual(data["blacklist"], 2)
        self.assertNotIn("secreto", data)

    def test_null_target_is_valid(self):
        mapa = self.valid_map()
        mapa["target"] = None
        self.map_path.write_text(json.dumps(mapa))
        self.assertIsNone(self.jcall("GET", "/api/mapa_busqueda", "R1")[1]["target"])

    def test_invalid_json_and_types_are_422(self):
        bad = [self.valid_map() | {"cells": [[1, 2, 5]]}, self.valid_map() | {"cells": [[1, 2]]},
               self.valid_map() | {"cell_cm": 0}, self.valid_map() | {"width_cm": "a"},
               self.valid_map() | {"target": [1]}, self.valid_map() | {"blacklist": -1},
               self.valid_map() | {"cells": [[1, 2, True]]}, [1, 2]]
        for content in ["{no json"] + [json.dumps(b) for b in bad]:
            self.map_path.write_text(content)
            self.assertEqual(self.jcall("GET", "/api/mapa_busqueda", "R1")[0], 422, content)

    def test_too_many_cells_and_too_big_file_are_422(self):
        self.map_path.write_text(json.dumps(self.valid_map() | {"cells": [[0, 0, 1]] * 4001}))
        self.assertEqual(self.jcall("GET", "/api/mapa_busqueda", "R1")[0], 422)
        self.map_path.write_text(json.dumps(self.valid_map() | {"relleno": "x" * 70000}))
        self.assertEqual(self.jcall("GET", "/api/mapa_busqueda", "R1")[0], 422)

    def test_typical_large_map_is_served(self):
        cells = [[x * 10, y * 10, 1 if (x + y) % 3 else -1] for x in range(-30, 30) for y in range(-30, 30)]
        self.map_path.write_text(json.dumps(self.valid_map() | {"cells": cells}))
        self.assertEqual(len(self.jcall("GET", "/api/mapa_busqueda", "R1")[1]["cells"]), 3600)

    def test_huge_coordinates_are_422(self):
        for mapa in (self.valid_map() | {"cells": [[1e308, 0, 1]]}, self.valid_map() | {"target": [0, -1e308]}):
            self.map_path.write_text(json.dumps(mapa))
            self.assertEqual(self.jcall("GET", "/api/mapa_busqueda", "R1")[0], 422)

    @unittest.skipUnless(hasattr(os, "mkfifo"), "sin mkfifo (Windows)")
    def test_fifo_map_and_state_do_not_block(self):
        os.mkfifo(self.map_path)
        self.assertEqual(self.jcall("GET", "/api/mapa_busqueda", "R1")[0], 422)
        self.map_path.unlink()
        os.mkfifo(self.state_path)
        self.assertIsNone(self.jcall("GET", "/api/incidencias", "R1")[1]["robot"])

    @unittest.skipUnless(hasattr(os, "O_NOFOLLOW"), "sin O_NOFOLLOW (Windows)")
    def test_symlinked_map_is_rejected(self):
        real = self.base / "otro.json"
        real.write_text(json.dumps(self.valid_map()))
        self.map_path.symlink_to(real)
        self.assertEqual(self.jcall("GET", "/api/mapa_busqueda", "R1")[0], 422)

    def test_directory_as_map_is_422(self):
        self.map_path.mkdir()
        self.assertEqual(self.jcall("GET", "/api/mapa_busqueda", "R1")[0], 422)

    def test_client_cannot_choose_path(self):
        self.map_path.write_text(json.dumps(self.valid_map()))
        self.assertEqual(self.call("GET", "/api/mapa_busqueda?ruta=../../etc/passwd", "R1")[0], 200)

    def test_extended_state_is_published_and_fits(self):
        state = {"x_cm": 10, "y_cm": -5, "rumbo_deg": 90, "estado": "BUSCANDO", "hora": "t",
                 "recuperaciones": 2, "explorado": 0.42, "ultrasonido_degradado": True,
                 "guardian_vetos": 3, "mapa": "robot_mapa.json", "bateria": 7.4, "secreto": 1}
        self.state_path.write_text(json.dumps(state))
        self.assertLess(self.state_path.stat().st_size, 4096)
        robot = self.jcall("GET", "/api/incidencias", "R1")[1]["robot"]
        self.assertEqual(robot["recuperaciones"], 2)
        self.assertEqual(robot["explorado"], 0.42)
        self.assertIs(robot["ultrasonido_degradado"], True)
        self.assertEqual(robot["guardian_vetos"], 3)
        self.assertEqual(robot["mapa"], "robot_mapa.json")
        self.assertEqual(robot["bateria"], 7.4)
        self.assertNotIn("secreto", robot)

    def test_bad_extended_fields_are_dropped(self):
        state = {"x_cm": 1, "y_cm": 1, "rumbo_deg": 0, "recuperaciones": -1, "explorado": 7,
                 "ultrasonido_degradado": "si", "bateria": "x"}
        self.state_path.write_text(json.dumps(state))
        robot = self.jcall("GET", "/api/incidencias", "R1")[1]["robot"]
        for key in ("recuperaciones", "explorado", "ultrasonido_degradado", "bateria"):
            self.assertNotIn(key, robot)


class ActionTests(AppTestCase):
    def test_collect_by_unassigned_is_403(self):
        status, data = self.jcall("POST", "/api/recogida", "R2", {"id": self.inc})
        self.assertEqual((status, data["codigo"]), (403, "PROHIBIDO"))

    def test_operator_cannot_collect_but_can_dismiss_with_note(self):
        self.assertEqual(self.call("POST", "/api/recogida", OPERATOR, {"id": self.inc})[0], 403)
        status, data = self.jcall("POST", "/api/descartar", OPERATOR, {"id": self.inc, "nota": "falso"})
        self.assertEqual((status, data["estado"]), (200, "DESCARTADA"))

    def test_ack_then_collect_then_conflict(self):
        status, data = self.jcall("POST", "/api/aviso", "R2", {"id": self.inc})
        self.assertEqual((status, data["estado"]), (200, "AVISO_RECIBIDO"))
        self.assertEqual(self.call("POST", "/api/aviso", "R2", {"id": self.inc})[0], 409)
        status, data = self.jcall("POST", "/api/recogida", "R1", {"id": self.inc, "nota": "ok"})
        self.assertEqual((status, data["estado"]), (200, "RECOGIDA"))
        self.assertEqual(data["incidencia"]["history"][-1]["by"], "R1")
        self.assertEqual(self.call("POST", "/api/descartar", "R1", {"id": self.inc, "nota": "x"})[0], 409)

    def test_unknown_id_404_and_bad_note_400(self):
        self.assertEqual(self.call("POST", "/api/aviso", "R1", {"id": "INC-no"})[0], 404)
        self.assertEqual(self.call("POST", "/api/recogida", "R1", {"id": self.inc, "nota": "  "})[0], 400)
        self.assertEqual(self.call("POST", "/api/recogida", "R1", {"id": self.inc, "nota": 5})[0], 400)

    def test_missing_or_bad_id_is_400(self):
        self.assertEqual(self.call("POST", "/api/aviso", "R1", {})[0], 400)
        self.assertEqual(self.call("POST", "/api/aviso", "R1", {"id": 7})[0], 400)
        self.assertEqual(self.call("POST", "/api/aviso", "R1", [1])[0], 400)

    def test_invalid_json_and_content_type(self):
        self.assertEqual(self.call("POST", "/api/aviso", "R1", raw=b"{no")[0], 400)
        self.assertEqual(self.call("POST", "/api/aviso", "R1", raw=b"\xff\xfe")[0], 400)
        self.assertEqual(self.call("POST", "/api/aviso", "R1", raw=b"{}",
                                   headers={"Content-Type": "text/plain"})[0], 400)

    def test_big_body_is_413(self):
        big = json.dumps({"id": self.inc, "nota": "a" * 2000}).encode()
        self.assertEqual(self.call("POST", "/api/recogida", "R1", raw=big)[0], 413)
        self.assertEqual(self.store.state_of(self.inc), "NUEVA")


class PhotoTests(AppTestCase):
    def test_photo_is_served(self):
        status, payload, resp = self.call("GET", f"/api/foto?id={self.inc}", "R1")
        self.assertEqual((status, resp.getheader("Content-Type")), (200, "image/jpeg"))
        self.assertEqual(payload, self.photo.read_bytes())

    def test_photo_outside_allowed_dirs_is_404(self):
        outside = self.base / "fuera.jpg"
        outside.write_bytes(synthetic_jpeg())
        inc = self.add_incident(photo=outside)
        self.assertEqual(self.call("GET", f"/api/foto?id={inc}", "R1")[0], 404)

    def test_path_traversal_in_stored_path_is_404(self):
        outside = self.base / "fuera.jpg"
        outside.write_bytes(synthetic_jpeg())
        inc = self.add_incident(photo=self.photos / ".." / "fuera.jpg")
        self.assertEqual(self.call("GET", f"/api/foto?id={inc}", "R1")[0], 404)

    def test_client_cannot_choose_path(self):
        self.assertEqual(self.call("GET", "/api/foto?id=../fuera.jpg", "R1")[0], 404)
        self.assertEqual(self.call("GET", "/api/foto", "R1")[0], 400)
        self.assertEqual(self.call("GET", f"/api/foto?id={self.inc}&id=2", "R1")[0], 400)

    def test_symlink_escaping_dir_is_404(self):
        target = self.base / "secreto.jpg"
        target.write_bytes(synthetic_jpeg())
        link = self.photos / "enlace.jpg"
        try:
            os.symlink(target, link)
        except (OSError, NotImplementedError):
            self.skipTest("sin permiso para crear enlaces simbólicos")
        inc = self.add_incident(photo=link)
        self.assertEqual(self.call("GET", f"/api/foto?id={inc}", "R1")[0], 404)

    def test_non_jpeg_suffix_is_404(self):
        (self.photos / "x.png").write_bytes(synthetic_jpeg())
        text = self.log.path.read_text(encoding="utf-8").replace("a.jpg", "x.png")
        self.log.path.write_text(text, encoding="utf-8")
        self.assertEqual(self.call("GET", f"/api/foto?id={self.inc}", "R1")[0], 404)

    def test_oversize_photo_is_413(self):
        self.photo.write_bytes(synthetic_jpeg() + b"\0" * (3 * 1024 * 1024))
        self.assertEqual(self.call("GET", f"/api/foto?id={self.inc}", "R1")[0], 413)

    def test_missing_photo_file_is_404(self):
        inc = self.add_incident(photo=self.photos / "no_existe.jpg")
        self.assertEqual(self.call("GET", f"/api/foto?id={inc}", "R1")[0], 404)


class PhotoPermissionTests(AppTestCase):
    def test_only_assigned_and_operator_get_the_photo(self):
        self.assertEqual(self.call("GET", f"/api/foto?id={self.inc}", "R1")[0], 200)
        self.assertEqual(self.call("GET", f"/api/foto?id={self.inc}", OPERATOR)[0], 200)
        status, payload, _ = self.call("GET", f"/api/foto?id={self.inc}", "R2")
        self.assertEqual(status, 403)
        self.assertNotIn(b"JFIF", payload)

    def test_unknown_incident_is_404_even_for_unassigned(self):
        self.assertEqual(self.call("GET", "/api/foto?id=INC-no", "R2")[0], 404)

    def test_modified_photo_is_409(self):
        data = bytearray(self.photo.read_bytes())
        data[-5] ^= 0xFF  # mismo tamano, otro contenido
        self.photo.write_bytes(bytes(data))
        self.assertEqual(self.call("GET", f"/api/foto?id={self.inc}", "R1")[0], 409)

    def test_photo_is_opened_nonblocking_and_nofollow(self):
        from unittest import mock
        seen = []
        real = os.open

        def spy(path, flags, *args, **kwargs):
            seen.append(flags)
            return real(path, flags, *args, **kwargs)

        with mock.patch("robotica.incident_app.os.open", side_effect=spy):
            self.assertEqual(self.call("GET", f"/api/foto?id={self.inc}", "R1")[0], 200)
        wanted = getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_NONBLOCK", 0)
        self.assertEqual(seen[0] & wanted, wanted)

    @unittest.skipUnless(hasattr(os, "mkfifo"), "sin FIFO en este SO")
    def test_fifo_photo_does_not_block(self):
        fifo = self.photos / "tuberia.jpg"
        os.mkfifo(fifo)
        inc = self.add_incident(photo=fifo)
        self.assertIn(self.call("GET", f"/api/foto?id={inc}", "R1")[0], (404, 409))


class ViewAndLimitTests(AppTestCase):
    def test_views_hide_photo_path_and_hashes(self):
        item = self.jcall("GET", "/api/incidencias", "R1")[1]["incidencias"][0]
        for hidden in ("photo", "photo_sha256", "model_sha256"):
            self.assertNotIn(hidden, item)
        self.assertIs(item["has_photo"], True)
        self.assertNotIn(str(self.photo).encode(), self.call("GET", "/api/incidencias", "R1")[1])

    def test_default_limit_and_explicit_limit_return_latest_and_flag_more(self):
        ids = [self.inc] + [self.add_incident() for _ in range(4)]
        data = self.jcall("GET", "/api/incidencias?limite=2", "R1")[1]
        self.assertEqual((data["total"], data["limite"], data["hay_mas"]), (5, 2, True))
        self.assertEqual([i["incident_id"] for i in data["incidencias"]], ids[:-3:-1])  # mas recientes primero
        data = self.jcall("GET", "/api/incidencias", "R1")[1]
        self.assertEqual((data["limite"], data["hay_mas"], len(data["incidencias"])), (200, False, 5))

    def test_invalid_limit_is_400_and_huge_limit_is_clamped(self):
        for bad in ("0", "-3", "abc", "1.5"):
            self.assertEqual(self.call("GET", f"/api/incidencias?limite={bad}", "R1")[0], 400, bad)
        data = self.jcall("GET", "/api/incidencias?limite=999999", "R1")[1]
        self.assertEqual(data["limite"], 1000)

    def test_limit_applies_after_mias_filter(self):
        for _ in range(3):
            self.add_incident(assignees=("R2",))
        data = self.jcall("GET", "/api/incidencias?mias=1&limite=1", "R1")[1]
        self.assertEqual((data["total"], data["hay_mas"], len(data["incidencias"])), (1, False, 1))


class RateLimitTests(AppTestCase):
    def setUp(self):
        super().setUp()
        self.app.stop()
        zones = self.store._zones
        self.app = IncidentAppServer(self.store, self.users, host="127.0.0.1", port=0, zones=zones,
                                     robot_state_path=self.state_path, photo_dirs=[self.photos],
                                     max_failed_attempts=3, failed_window_s=60.0)
        self.app.start()

    def test_repeated_bad_tokens_get_429_even_for_a_valid_token_afterwards(self):
        for _ in range(3):
            self.assertEqual(self.call("GET", "/api/yo", headers={"X-App-Token": "mal"})[0], 401)
        self.assertEqual(self.call("GET", "/api/yo", headers={"X-App-Token": "mal"})[0], 429)
        self.assertEqual(self.call("GET", "/api/yo", "R1")[0], 429)

    def test_valid_requests_do_not_count(self):
        for _ in range(10):
            self.assertEqual(self.call("GET", "/api/yo", "R1")[0], 200)

    def test_window_expires(self):
        from robotica.incident_app import FailedAttemptLimiter
        clock = [0.0]
        limiter = FailedAttemptLimiter(2, 60.0, clock=lambda: clock[0])
        limiter.fail("1.2.3.4")
        limiter.fail("1.2.3.4")
        self.assertTrue(limiter.blocked("1.2.3.4"))
        self.assertFalse(limiter.blocked("5.6.7.8"))
        clock[0] = 61.0
        self.assertFalse(limiter.blocked("1.2.3.4"))


class DefaultHostTests(unittest.TestCase):
    def test_server_defaults_to_loopback(self):
        import inspect
        self.assertEqual(inspect.signature(IncidentAppServer.__init__).parameters["host"].default, "127.0.0.1")


if __name__ == "__main__":
    unittest.main()
