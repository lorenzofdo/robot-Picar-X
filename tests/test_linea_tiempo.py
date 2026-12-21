"""Pruebas de tools/linea_tiempo.py con un log sintético que usa los formatos reales."""

import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import linea_tiempo as lt  # noqa: E402

# Formato de mission_cli._log: "[HH:MM:SS.mmm] texto" en stderr (UTC); textos de MissionRunner._event.
LOG = "\n".join([
    "ruido sin marca",
    "[10:00:01.000] START_ACCEPTED:intent-7",
    "[10:00:05.500] STATION_BY_OBSTACLE",
    "[10:00:09.000] STATION_REACHED",
    "[10:00:10.250] LOCAL_DECISION:INCIDENCIA",
    "[10:00:20.000] SAFE_STOPPED:STOPPED:PANEL",
    "[10:00:30.000] SAFE_STOPPED:STOPPED:LINK_LOST",
    "[10:00:31.000] START_REJECTED:x:LINK_UNAVAILABLE",
]) + "\n"

SNAPSHOT = {"events": [
    {"t": "2026-12-01T10:00:01.200+00:00", "event": "START_ACCEPTED:intent-7"},
    {"t": "2026-12-01T10:00:04+00:00", "event": "OBSTACLE_HOLD"},
    {"t": "2026-12-01T10:00:08Z", "event": "RESUMED"},
    {"t": "2026-12-01T10:00:11+00:00", "event": "API:UNAVAILABLE:TIMEOUT"},
    {"t": "2026-12-01T10:00:12+00:00", "event": "API:AVAILABLE"},
    {"t": "2026-12-01T10:00:20.300+00:00", "event": "STOPPED:PANEL"},
    {"t": "2026-12-01T10:00:15+00:00", "event": "BATTERY_LOW:6.1"},
]}


class LineaTiempoTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="lt")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.log = self.tmp / "ensayo_1_x.log"
        self.log.write_text(LOG, encoding="utf-8")
        self.resumen = self.tmp / "resumen.json"
        self.resumen.write_text(json.dumps(SNAPSHOT), encoding="utf-8")

    def ejecutar(self, *args):
        salida, errores = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(salida), contextlib.redirect_stderr(errores):
            codigo = lt.main(list(args))
        return codigo, salida.getvalue(), errores.getvalue()

    def generar(self, con_resumen=True):
        destino = self.tmp / "t.md"
        args = ["--log", str(self.log), "--inicio-video", "10:00:00", "--salida", str(destino)]
        if con_resumen:
            args += ["--resumen", str(self.resumen)]
        codigo, _, errores = self.ejecutar(*args)
        self.assertEqual(codigo, 0, errores)
        return destino.read_text(encoding="utf-8")

    def filas(self, texto):
        return [[c.strip() for c in l.strip("|").split("|")] for l in texto.splitlines()
                if l.startswith("|") and not l.startswith("|---")][1:]

    def test_log_y_snapshot_dan_los_eventos_con_requisito_y_tiempo_de_video(self):
        filas = self.filas(self.generar())
        por_evento = {f[1]: f for f in filas}
        self.assertEqual(por_evento["START_ACCEPTED:intent-7"][0], "M1")
        self.assertEqual(por_evento["START_ACCEPTED:intent-7"][3], "00:01")
        self.assertEqual(por_evento["OBSTACLE_HOLD"][0], "M2/P2")
        self.assertEqual(por_evento["OBSTACLE_HOLD"][3], "00:04")
        self.assertEqual(por_evento["RESUMED"][0], "M2/P2")
        self.assertEqual(por_evento["RESUMED"][3], "00:08")
        self.assertEqual(por_evento["STATION_REACHED"][0], "P3")
        self.assertEqual(por_evento["STATION_BY_OBSTACLE"][0], "P3")
        self.assertEqual(por_evento["LOCAL_DECISION:INCIDENCIA"][0], "M4")
        self.assertEqual(por_evento["LOCAL_DECISION:INCIDENCIA"][2], "10:00:10.250")
        self.assertEqual(por_evento["API:UNAVAILABLE:TIMEOUT"][0], "M5/API3")
        self.assertEqual(por_evento["API:AVAILABLE"][0], "M5/API3")
        self.assertEqual(por_evento["STOPPED:PANEL"][0], "SEG2")
        self.assertEqual(por_evento["STOPPED:LINK_LOST"][0], "SEG3")
        self.assertEqual(por_evento["STOPPED:LINK_LOST"][3], "00:30")

    def test_ignora_eventos_ajenos_y_no_duplica_log_y_snapshot(self):
        filas = self.filas(self.generar())
        eventos = [f[1] for f in filas]
        self.assertNotIn("BATTERY_LOW:6.1", eventos)
        self.assertNotIn("START_REJECTED:x:LINK_UNAVAILABLE", eventos)
        self.assertEqual(eventos.count("START_ACCEPTED:intent-7"), 1)
        self.assertEqual(eventos.count("STOPPED:PANEL"), 1)

    def test_filas_ordenadas_por_hora(self):
        horas = [f[2] for f in self.filas(self.generar())]
        self.assertEqual(horas, sorted(horas))

    def test_solo_log_sin_resumen(self):
        eventos = [f[1] for f in self.filas(self.generar(con_resumen=False))]
        self.assertIn("START_ACCEPTED:intent-7", eventos)
        self.assertIn("STOPPED:PANEL", eventos)
        self.assertNotIn("RESUMED", eventos)

    def test_hora_anterior_al_inicio_del_video(self):
        destino = self.tmp / "t.md"
        self.ejecutar("--log", str(self.log), "--inicio-video", "10:00:02.5", "--salida", str(destino))
        fila = next(f for f in self.filas(destino.read_text(encoding="utf-8")) if f[1].startswith("START_ACC"))
        self.assertEqual(fila[3], "antes del vídeo")

    def test_errores_de_entrada_devuelven_2(self):
        destino = str(self.tmp / "t.md")
        self.assertEqual(self.ejecutar("--log", str(self.log), "--inicio-video", "25:00:00", "--salida", destino)[0], 2)
        self.assertEqual(self.ejecutar("--log", str(self.log), "--inicio-video", "abc", "--salida", destino)[0], 2)
        self.assertEqual(self.ejecutar("--log", str(self.tmp / "no.log"), "--inicio-video", "10:00:00",
                                       "--salida", destino)[0], 2)
        malo = self.tmp / "malo.json"
        malo.write_text("{no json", encoding="utf-8")
        codigo, _, errores = self.ejecutar("--log", str(self.log), "--resumen", str(malo),
                                           "--inicio-video", "10:00:00", "--salida", destino)
        self.assertEqual(codigo, 2)
        self.assertIn("Error", errores)

    def test_resumen_sin_events_avisa_pero_sigue(self):
        self.resumen.write_text(json.dumps({"mission_id": "m"}), encoding="utf-8")
        destino = self.tmp / "t.md"
        codigo, _, errores = self.ejecutar("--log", str(self.log), "--resumen", str(self.resumen),
                                           "--inicio-video", "10:00:00", "--salida", str(destino))
        self.assertEqual(codigo, 0)
        self.assertIn("AVISO", errores)

    def test_texto_con_barra_vertical_no_rompe_la_tabla(self):
        self.resumen.write_text(json.dumps({"events": [
            {"t": "2026-12-01T10:00:11+00:00", "event": "API:UNAVAILABLE:a|b"}]}), encoding="utf-8")
        texto = self.generar()
        self.assertIn("API:UNAVAILABLE:a/b", texto)


if __name__ == "__main__":
    unittest.main()
