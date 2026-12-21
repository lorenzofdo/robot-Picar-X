"""Pruebas de tools/resumen_ensayos.py (sin hardware)."""

from __future__ import annotations

import csv
import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import resumen_ensayos as res  # noqa: E402


def linea_ronda(k, total, outcome="ROUTE_COMPLETED", elapsed=10.0, local_ms=120.0, api_ms=800.0):
    return json.dumps({
        "tool": "mission", "ronda": k, "rondas": total, "outcome": outcome,
        "final": {
            "mission_phase": "DONE", "stop_source": "OBSTACLE", "stop_reason": "caja", "elapsed_s": elapsed,
            "local_decision": "INCIDENCIA", "local_category": "plastic", "local_confidence": 0.93,
            "local_latency_ms": local_ms, "local_photos": 2, "api_state": "AVAILABLE",
            "api_report": {"latency_ms": api_ms, "reason": "ok", "riesgo": "bajo"},
            "distance_cm": 18.5, "station_hold_s": 3.0, "last_event": "STATION_DONE",
        },
    })


class ResumenEnsayosTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.csv = self.dir / "datos" / "ensayos.csv"

    def log(self, nombre, lineas):
        ruta = self.dir / nombre
        ruta.write_text("\n".join(lineas) + "\n", encoding="utf-8")
        return ruta

    def anotar(self, ruta, ensayo="1", tipo="suelo", persona="Ana", notas="", commit="abc1234"):
        return res.anotar(self.csv, ruta, ensayo, tipo, persona, notas, commit=commit)

    def filas(self):
        return res.leer_filas(self.csv)

    def test_una_ronda_escribe_todos_los_campos(self):
        ruta = self.log("a.log", ["arranque", linea_ronda(1, 1), "fin"])
        self.assertEqual(self.anotar(ruta, notas="prueba"), 1)
        fila = self.filas()[0]
        self.assertEqual(fila["outcome"], "ROUTE_COMPLETED")
        self.assertEqual(fila["ronda"], "1")
        self.assertEqual(fila["api_latency_ms"], "800")
        self.assertEqual(fila["api_riesgo"], "bajo")
        self.assertEqual(fila["station_hold_s"], "3")
        self.assertEqual(fila["last_event"], "STATION_DONE")
        self.assertEqual(fila["commit"], "abc1234")
        self.assertEqual(fila["notas"], "prueba")
        self.assertTrue(self.csv.read_bytes().startswith(b"\xef\xbb\xbf"))

    def test_tres_rondas_tres_filas_y_append_sin_segundo_bom(self):
        ruta = self.log("b.log", [linea_ronda(k, 3) for k in (1, 2, 3)])
        self.assertEqual(self.anotar(ruta), 3)
        self.anotar(ruta, ensayo="2")
        self.assertEqual([f["ronda"] for f in self.filas()], ["1", "2", "3"] * 2)
        self.assertEqual(self.csv.read_bytes().count(b"\xef\xbb\xbf"), 1)

    def test_log_sin_json_da_sin_resumen(self):
        ruta = self.log("c.log", ["Traceback...", "{no es json", '{"tool": "otra"}'])
        err = io.StringIO()
        with redirect_stderr(err):
            self.assertEqual(self.anotar(ruta), 1)
        self.assertIn("no dejó resumen", err.getvalue())
        self.assertIn(str(ruta), err.getvalue())
        fila = self.filas()[0]
        self.assertEqual(fila["outcome"], "SIN_RESUMEN")
        self.assertEqual(fila["elapsed_s"], "")

    def test_log_inexistente_es_error(self):
        with self.assertRaises(res.ErrorEnsayo):
            self.anotar(self.dir / "no.log")

    def test_proteccion_de_formulas(self):
        ruta = self.log("d.log", [linea_ronda(1, 1)])
        self.anotar(ruta, persona="=CMD()", notas="+1")
        with self.csv.open(encoding="utf-8-sig", newline="") as fh:
            crudo = list(csv.reader(fh))[1]
        self.assertIn("'=CMD()", crudo)
        self.assertIn("'+1", crudo)

    def test_tipo_invalido(self):
        ruta = self.log("e.log", [linea_ronda(1, 1)])
        with self.assertRaises(res.ErrorEnsayo):
            self.anotar(ruta, tipo="aire")

    def test_tabla_y_estadisticas(self):
        self.anotar(self.log("f.log", [linea_ronda(1, 2, elapsed=10, local_ms=100, api_ms=500),
                                       linea_ronda(2, 2, outcome="MISSION_COMPLETE", elapsed=20, local_ms=200, api_ms=700)]))
        self.anotar(self.log("g.log", ["nada"]), ensayo="2")
        salida = res.tabla_markdown(self.filas())
        self.assertIn("- Ensayos: 2 (3 rondas)", salida)
        self.assertIn("Éxitos (ROUTE_COMPLETED/MISSION_COMPLETE): 2 de 3", salida)
        self.assertIn("media 15 / mín 10 / máx 20 (n=2)", salida)
        self.assertIn("media 150 / mín 100 / máx 200 (n=2)", salida)
        self.assertIn("media 600 / mín 500 / máx 700 (n=2)", salida)
        self.assertIn("SIN_RESUMEN", salida)

    def test_tabla_desprotege_y_escapa_barras(self):
        fila = {c: "" for c in res.CABECERA}
        fila.update(ensayo="1", outcome="X", persona="'=A|B")
        salida = res.tabla_markdown([fila])
        self.assertIn("=A/B", salida)
        self.assertIn("sin datos", salida)

    def test_cabecera_distinta_no_escribe(self):
        self.csv.parent.mkdir(parents=True)
        original = "a,b,c\n1,2,3\n"
        self.csv.write_text(original, encoding="utf-8-sig")
        with self.assertRaises(res.ErrorEnsayo):
            self.anotar(self.log("i.log", [linea_ronda(1, 1)]))
        self.assertEqual(self.csv.read_text(encoding="utf-8-sig"), original)

    def test_cabecera_igual_con_bom_permite_anexar(self):
        self.anotar(self.log("j.log", [linea_ronda(1, 1)]))
        self.assertEqual(self.anotar(self.log("k.log", [linea_ronda(1, 1)]), ensayo="2"), 1)
        self.assertEqual(len(self.filas()), 2)

    def test_linea_con_prefijo_antes_del_json(self):
        compacta = linea_ronda(1, 1).replace('"tool": "mission"', '"tool":"mission"')
        ruta = self.log("l.log", ["[12:00:01] INFO " + linea_ronda(1, 2),
                                  "salida: " + compacta.replace('"ronda": 1', '"ronda": 2')])
        self.assertEqual(self.anotar(ruta), 2)
        self.assertEqual([f["outcome"] for f in self.filas()], ["ROUTE_COMPLETED"] * 2)

    def test_tabla_no_fusiona_sesiones_con_mismo_numero(self):
        fila = {c: "" for c in res.CABECERA}
        a = {**fila, "ensayo": "1", "outcome": "X", "fecha_hora_utc": "2026-01-01T10:00:00Z"}
        b = {**fila, "ensayo": "1", "outcome": "X", "fecha_hora_utc": "2026-01-02T10:00:00Z"}
        self.assertIn("- Ensayos: 2 (2 rondas)", res.tabla_markdown([a, b]))
        self.assertIn("- Ensayos: 1 (2 rondas)", res.tabla_markdown([a, dict(a)]))

    def test_cli_anotar_y_tabla(self):
        ruta = self.log("h.log", [linea_ronda(1, 1)])
        out = io.StringIO()
        with redirect_stdout(out):
            codigo = res.main(["anotar", "--log", str(ruta), "--ensayo", "7", "--tipo", "banco",
                               "--persona", "Luis", "--notas=-x", "--commit", "abc1234",
                               "--archivo", str(self.csv)])
        self.assertEqual(codigo, 0)
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(res.main(["tabla", "--archivo", str(self.csv)]), 0)
        self.assertIn("| 7 | 1 | banco | Luis | ROUTE_COMPLETED", out.getvalue())

    def test_cli_tabla_sin_archivo_da_2(self):
        with redirect_stderr(io.StringIO()):
            self.assertEqual(res.main(["tabla", "--archivo", str(self.dir / "no.csv")]), 2)



class TipoLineaTests(unittest.TestCase):
    def test_tipo_linea_aceptado(self):
        import resumen_ensayos
        self.assertIn("linea", resumen_ensayos.TIPOS)


if __name__ == "__main__":
    unittest.main()
