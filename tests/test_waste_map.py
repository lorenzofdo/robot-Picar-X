"""Mapa de residuos: plano de la pista, posición en las incidencias y rutas del panel."""
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
import unittest
import urllib.error
import urllib.request
from datetime import datetime, timedelta, timezone
from pathlib import Path

from robotica import track_map as tm
from robotica.control_bus import ControlBus
from robotica.incident_log import IncidentLog
from robotica.simulation import Track
from robotica.stop_arbiter import StopArbiter
from robotica.web_map import WasteMapSource, public_incident
from robotica.web_map_page import MAP_HTML
from robotica.web_panel import build_panel
from robotica.web_panel_page import PAGE_HTML

TOKEN = "clave-mapa"
NOW = datetime(2026, 12, 1, 18, 0, tzinfo=timezone.utc)


def make_jpeg(path, size=1500):
    app0 = b"\xff\xe0" + (2 + size).to_bytes(2, "big") + b"\x00" * size
    sof = b"\xff\xc0" + (11).to_bytes(2, "big") + b"\x08\x00\x10\x00\x10\x01\x01\x11\x00"
    sos = b"\xff\xda" + (8).to_bytes(2, "big") + b"\x01\x01\x00\x00\x3f\x00" + b"\x12\x34\x56"
    Path(path).write_bytes(b"\xff\xd8" + app0 + sof + sos + b"\xff\xd9")


class TrackMapTests(unittest.TestCase):
    def test_default_track_is_the_simulator_track(self):
        track, sim = tm.default_track(), Track()
        self.assertAlmostEqual(track.length_cm, 60 + 60 * math.pi / 3 + 50)
        x, y, heading = track.point_at(60 + 60 * math.pi / 3)
        self.assertAlmostEqual(x, sim.end_xy[0])
        self.assertAlmostEqual(y, sim.end_xy[1])
        self.assertAlmostEqual(heading, 60.0)
        bay = track.bay_pose("BAHIA-1")
        self.assertTrue(sim.in_bay(bay.x_cm, bay.y_cm))
        self.assertLess(max(sim.distance(px, py) for px, py in track.polyline(2)), 1e-6)

    def test_right_curve_goes_to_negative_y(self):
        track = tm.track_from_dict({"tramos": [{"tipo": "curva", "radio_cm": 50, "grados": 90,
                                                "sentido": "derecha"}]})
        x, y, heading = track.point_at(track.length_cm)
        self.assertAlmostEqual((x, y, heading), (50.0, -50.0, -90.0))

    def test_point_is_clamped_to_the_track(self):
        track = tm.default_track()
        self.assertEqual(track.point_at(-10), (0.0, 0.0, 0.0))
        self.assertEqual(track.point_at(10_000), track.point_at(track.length_cm))

    def test_payload_for_the_panel(self):
        data = tm.default_track().to_dict()
        self.assertEqual(data["bahias"][0]["id"], "BAHIA-1")
        self.assertGreater(len(data["linea"]), 10)
        self.assertEqual(data["linea"][0], [0.0, 0.0])

    def test_invalid_tracks_are_rejected(self):
        bad = [
            [],
            {"tramos": []},
            {"tramos": [{"tipo": "zigzag"}]},
            {"tramos": [{"tipo": "recta", "cm": -5}]},
            {"tramos": [{"tipo": "recta", "cm": True}]},
            {"tramos": [{"tipo": "curva", "radio_cm": 50, "grados": 90, "sentido": "arriba"}]},
            {"tramos": [{"tipo": "recta", "cm": 100}], "bahias": [{"id": "B", "cm": 150}]},
            {"tramos": [{"tipo": "recta", "cm": 100}], "bahias": [{"id": "B", "cm": 10}, {"id": "B", "cm": 20}]},
            {"tramos": [{"tipo": "recta", "cm": 1500}, {"tipo": "recta", "cm": 1500}]},
        ]
        for data in bad:
            with self.subTest(data=data), self.assertRaises(ValueError):
                tm.track_from_dict(data)

    def test_load_from_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "pista.json"
            path.write_text(json.dumps({"nombre": "Clase", "tramos": [{"tipo": "recta", "cm": 200}],
                                        "bahias": [{"id": "B1", "cm": 100}, {"id": "B2", "cm": 200}]}))
            track = tm.load_track(path)
        self.assertEqual([bay.bay_id for bay in track.bays], ["B1", "B2"])
        self.assertEqual(track.bay_pose("B2").to_dict()["x_cm"], 200.0)
        self.assertIsNone(track.bay_pose("NO"))

    def test_clean_position(self):
        self.assertEqual(tm.clean_position({"x_cm": 1.234, "y_cm": -2, "source": "bahia", "extra": 1}),
                         {"x_cm": 1.2, "y_cm": -2.0, "source": "bahia"})
        for bad in (None, {}, {"x_cm": 1, "y_cm": 2, "source": "gps"}, {"x_cm": "1", "y_cm": 2, "source": "bahia"},
                    {"x_cm": float("nan"), "y_cm": 2, "source": "bahia"}, {"x_cm": 1e9, "y_cm": 2, "source": "bahia"}):
            self.assertIsNone(tm.clean_position(bad))


class IncidentPositionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.log = IncidentLog(self.dir / "inc.jsonl")

    def record(self, **extra):
        return self.log.record(decision="INCIDENCIA", confidence=0.9, reason="WASTE_DETECTED",
                               station_id="BAHIA-1", now=NOW, category="metal", **extra)

    def test_position_is_saved_and_reloaded(self):
        self.record(position={"x_cm": 137.0, "y_cm": 73.3, "heading_deg": 60, "source": "simulacion"})
        incident = self.log.load().incidents[0]
        self.assertEqual(incident.position, {"x_cm": 137.0, "y_cm": 73.3, "source": "simulacion", "heading_deg": 60.0})

    def test_invalid_or_missing_position_is_none(self):
        self.record(position={"x_cm": "x", "y_cm": 1, "source": "bahia"})
        self.record()
        self.assertEqual([i.position for i in self.log.load().incidents], [None, None])

    def test_old_records_without_position_still_load(self):
        self.record()
        lines = self.log.path.read_text().splitlines()
        old = json.loads(lines[0])
        old.pop("position")
        self.log.path.write_text(json.dumps(old) + "\n")
        self.assertIsNone(self.log.load().incidents[0].position)


class WasteMapSourceTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.photos = self.dir / "fotos"
        self.photos.mkdir()
        self.log = IncidentLog(self.dir / "inc.jsonl")
        self.source = WasteMapSource(track=tm.default_track().to_dict(),
                                     incidents=lambda: [i.to_dict() for i in self.log.load().incidents],
                                     photos_dir=self.photos, log=self.log, clock=lambda: NOW + timedelta(minutes=5))

    def add(self, photo=None, category="vidrio", position=None):
        result = self.log.record(decision="INCIDENCIA", confidence=0.71, reason="WASTE_DETECTED",
                                 station_id="BAHIA-1", now=NOW, category=category, photo=photo,
                                 position=position or {"x_cm": 137.0, "y_cm": 73.3, "source": "bahia"})
        return result.incident.incident_id

    def test_public_fields_have_no_paths_or_hashes(self):
        photo = self.photos / "a.jpg"
        make_jpeg(photo)
        self.add(photo)
        item = self.source.incidents_payload()["incidencias"][0]
        self.assertTrue(item["con_foto"])
        self.assertEqual(item["posicion"], {"x_cm": 137.0, "y_cm": 73.3, "fuente": "bahia"})
        text = json.dumps(item)
        self.assertNotIn(str(self.photos), text)
        self.assertNotIn("sha256", text)

    def test_photo_only_inside_the_photos_folder(self):
        inside = self.photos / "a.jpg"
        make_jpeg(inside)
        ok_id = self.add(inside)
        status, data = self.source.photo_bytes(ok_id)
        self.assertEqual((status, data[:2]), (200, b"\xff\xd8"))
        outside = self.dir / "fuera.jpg"
        make_jpeg(outside)
        out_id = self.add(outside)
        self.assertEqual(self.source.photo_bytes(out_id)[0], 404)
        self.assertEqual(self.source.photo_bytes("../../etc/passwd")[0], 400)
        self.assertEqual(self.source.photo_bytes(None)[0], 400)
        self.assertEqual(self.source.photo_bytes("INC-no-existe")[0], 404)

    @unittest.skipIf(os.name == "nt", "enlaces simbólicos")
    def test_symlink_escaping_the_folder_is_refused(self):
        outside = self.dir / "secreto.jpg"
        make_jpeg(outside)
        link = self.photos / "enlace.jpg"
        link.symlink_to(outside)
        incident_id = self.log.record(decision="INCIDENCIA", confidence=0.8, reason="WASTE_DETECTED",
                                      station_id="BAHIA-1", now=NOW, photo=link).incident.incident_id
        self.assertEqual(self.source.photo_bytes(incident_id)[0], 404)

    def test_close_incident(self):
        incident_id = self.add()
        self.assertEqual(self.source.close_incident({"id": incident_id, "estado": "abierta"})[0], 400)
        self.assertEqual(self.source.close_incident({"id": "x", "estado": "retirada"})[0], 400)
        self.assertEqual(self.source.close_incident([])[0], 400)
        status, data = self.source.close_incident({"id": incident_id, "estado": "retirada", "nota": "la cogí"})
        self.assertEqual((status, data["accepted"]), (200, True))
        self.assertEqual(self.log.load().incidents[0].status, "retirada")
        self.assertEqual(self.source.close_incident({"id": incident_id, "estado": "descartada"})[0], 409)

    def test_csv_neutralises_formulas(self):
        self.add()
        self.log.update_status(self.log.load().incidents[0].incident_id, status="descartada",
                               now=NOW + timedelta(minutes=1), note="=HYPERLINK(\"x\")")
        text = self.source.csv_bytes().decode("utf-8-sig")
        header, row = text.strip().splitlines()
        self.assertTrue(header.startswith("id,hora,estacion,categoria"))
        self.assertIn("'=HYPERLINK", row)
        self.assertIn("137.0", row)

    def test_geojson_only_with_position(self):
        self.add()
        self.log.record(decision="INCIDENCIA", confidence=0.8, reason="LOW_CONFIDENCE", station_id="X", now=NOW)
        data = json.loads(self.source.geojson_bytes())
        self.assertEqual(data["type"], "FeatureCollection")
        self.assertEqual(len(data["features"]), 1)
        self.assertEqual(data["features"][0]["geometry"]["coordinates"], [137.0, 73.3])
        self.assertIn("no son latitud", data["nota"])

    def test_broken_provider_gives_empty_list(self):
        def boom():
            raise ValueError("registro roto")

        source = WasteMapSource(track=None, incidents=boom, photos_dir=self.photos, log=self.log)
        self.assertEqual(source.incidents_payload()["error"], "INCIDENCIAS_NO_DISPONIBLES")
        self.assertEqual(public_incident({})["posicion"], None)


class MapRoutesTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.log = IncidentLog(self.dir / "inc.jsonl")
        self.incident_id = self.log.record(
            decision="INCIDENCIA", confidence=0.9, reason="WASTE_DETECTED", station_id="BAHIA-1", now=NOW,
            category="metal", position={"x_cm": 10, "y_cm": 5, "source": "simulacion"}).incident.incident_id
        source = WasteMapSource(track=tm.default_track().to_dict(),
                                incidents=lambda: [i.to_dict() for i in self.log.load().incidents],
                                photos_dir=self.dir, log=self.log)
        self.base = self._start(source)

    def _start(self, source):
        server = build_panel(ControlBus(arbiter=StopArbiter()), host="127.0.0.1", port=0, token=TOKEN,
                             waste_map=source)
        server.start()
        self.addCleanup(server.stop)
        host, port = server.address
        return f"http://{host}:{port}"

    def request(self, path, *, method="GET", body=None, token=TOKEN, base=None):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request((base or self.base) + path, data=data, method=method)
        if body is not None:
            req.add_header("Content-Type", "application/json")
        if token:
            req.add_header("X-Panel-Token", token)
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, resp.headers.get("Content-Type"), resp.read()
        except urllib.error.HTTPError as error:
            payload = error.read()
            error.close()
            return error.code, error.headers.get("Content-Type"), payload

    def test_page_is_public_but_data_needs_token(self):
        status, ctype, body = self.request("/mapa", token=None)
        self.assertEqual((status, ctype.split(";")[0]), (200, "text/html"))
        self.assertIn(b"Mapa de residuos", body)
        for path in ("/api/mapa", "/api/mapa/incidencias", "/api/mapa/foto?id=x", "/api/mapa/exportar.csv",
                     "/api/mapa/exportar.geojson"):
            self.assertEqual(self.request(path, token=None)[0], 403, path)

    def test_track_and_incidents(self):
        status, _, body = self.request("/api/mapa")
        self.assertEqual(json.loads(body)["pista"]["bahias"][0]["id"], "BAHIA-1")
        status, _, body = self.request("/api/mapa/incidencias")
        item = json.loads(body)["incidencias"][0]
        self.assertEqual((item["id"], item["posicion"]["fuente"]), (self.incident_id, "simulacion"))

    def test_exports(self):
        status, ctype, body = self.request("/api/mapa/exportar.csv")
        self.assertEqual((status, ctype.split(";")[0]), (200, "text/csv"))
        self.assertIn(self.incident_id.encode(), body)
        status, ctype, body = self.request("/api/mapa/exportar.geojson")
        self.assertEqual(json.loads(body)["features"][0]["properties"]["id"], self.incident_id)

    def test_close_from_the_map(self):
        body = {"id": self.incident_id, "estado": "retirada"}
        self.assertEqual(self.request("/api/mapa/estado", method="POST", body=body, token=None)[0], 403)
        status, _, data = self.request("/api/mapa/estado", method="POST", body=body)
        self.assertEqual((status, json.loads(data)["reason"]), (200, "RETIRADA"))
        self.assertEqual(self.log.load().incidents[0].status, "retirada")
        self.assertEqual(self.request("/api/mapa/estado", method="POST", body=body)[0], 409)

    def test_without_map_source_is_503(self):
        base = self._start(None)
        self.assertEqual(self.request("/api/mapa", base=base)[0], 503)
        self.assertEqual(self.request("/api/mapa/estado", method="POST", body={}, base=base)[0], 503)
        self.assertEqual(self.request("/mapa", base=base, token=None)[0], 200)


class MapPageTests(unittest.TestCase):
    def test_pages_include_the_shared_drawing_and_no_placeholders(self):
        for html in (PAGE_HTML, MAP_HTML):
            self.assertIn("function drawMap(", html)
            self.assertNotIn("__MAP_DRAW_JS__", html)
            self.assertNotIn("innerHTML", html)
        self.assertIn("mapa_mini", PAGE_HTML)
        self.assertIn("no env&iacute;a latidos", MAP_HTML)
        self.assertNotIn("/api/latido", MAP_HTML)  # el mapa completo nunca hace de enlace del robot

    @unittest.skipUnless(shutil.which("node"), "sin node")
    def test_javascript_parses(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name, html in (("panel", PAGE_HTML), ("mapa", MAP_HTML)):
                script = re.search(r"<script>(.*)</script>", html, re.S).group(1)
                path = Path(tmp) / f"{name}.js"
                path.write_text(script, encoding="utf-8")
                result = subprocess.run(["node", "--check", str(path)], capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
