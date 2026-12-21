import csv
import json
import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robotica import floor_reference as floor
from robotica.local_inference import LocalInferenceResult

NL = chr(10)
ROOT = Path(__file__).resolve().parents[1]
HEADER = "id,archivo,etiqueta_humana,objeto,iluminacion,distancia_cm,autor_alias,opinion_api\n"


def tool():
    spec = importlib.util.spec_from_file_location("validar_modelo_escenas", ROOT / "tools" / "validar_modelo_escenas.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def result(label, confidence, reason=None, latency=20.0):
    ok = label == "sin_residuo"
    return LocalInferenceResult(
        "OK" if ok else "INCIDENCIA", confidence, latency,
        reason or ("CLASSIFIED" if ok else "WASTE_DETECTED"), {label: confidence}, "sha", label, True)


class FakeModel:
    """Decide por nombre de archivo; guarda las rutas pedidas (sin modelo real ni red)."""

    def __init__(self, table):
        self.table, self.calls = table, []

    def __call__(self, path):
        self.calls.append(Path(path).name)
        value = self.table[Path(path).name]
        if isinstance(value, Exception):
            raise value
        return value


class ValidarModeloTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        self.addCleanup(self.tmp.cleanup)

    def write(self, rows, header=HEADER, images=True):
        for row in rows:
            if images and row.split(",")[1] != "falta.jpg":
                (self.dir / row.split(",")[1]).write_bytes(b"x")
        path = self.dir / "ref.csv"
        path.write_text(header + "\n".join(rows) + "\n", encoding="utf-8")
        return path

    def run_tool(self, rows, table, **kw):
        t = tool()
        refs = t.read_reference(self.write(rows))
        model = FakeModel(table)
        return t, t.evaluate(refs, self.dir, model, **kw), model

    def test_matriz_y_metricas(self):
        rows = ["1,a.jpg,OK,,n,30,x,", "2,b.jpg,OK,,n,30,x,", "3,c.jpg,INCIDENCIA,botella,n,30,x,",
                "4,d.jpg,INCIDENCIA,caja,n,30,x,", "5,e.jpg,INCIDENCIA,lata,n,30,x,"]
        table = {"a.jpg": result("sin_residuo", .95), "b.jpg": result("carton_papel", .9),
                 "c.jpg": result("plastico", .9), "d.jpg": result("sin_residuo", .9),
                 "e.jpg": result("metal", .5, "LOW_CONFIDENCE")}
        t, results, _ = self.run_tool(rows, table)
        s = t.summarize(results)
        self.assertEqual(s["matriz"], {"tn": 1, "fp": 1, "fn": 1, "tp": 2})
        self.assertAlmostEqual(s["precision"], 2 / 3)
        self.assertAlmostEqual(s["recall"], 2 / 3)
        self.assertAlmostEqual(s["f1"], 2 / 3)
        self.assertEqual(s["falsos_ok"], 1)
        self.assertEqual(s["tasa_falso_incidencia_suelo_limpio"], 0.5)
        self.assertEqual(s["no_evaluadas"], 0)

    def test_usa_la_decision_real_de_la_mision(self):
        # Una foto con confianza baja es INCIDENCIA aunque la clase sea sin_residuo.
        t, results, _ = self.run_tool(["1,a.jpg,OK,,n,30,x,"], {"a.jpg": result("sin_residuo", .5, "LOW_CONFIDENCE")})
        self.assertEqual(results[0].decision, "INCIDENCIA")
        self.assertFalse(results[0].acierto)

    def test_sin_division_por_cero(self):
        t, results, _ = self.run_tool(["1,a.jpg,OK,,n,30,x,"], {"a.jpg": result("sin_residuo", .9)})
        s = t.summarize(results)
        self.assertIsNone(s["precision"])
        self.assertIsNone(s["recall"])
        self.assertIsNone(s["f1"])
        self.assertEqual(s["tasa_falso_incidencia_suelo_limpio"], 0.0)

    def test_percentiles_de_latencia(self):
        rows = [f"{i},{i}.jpg,OK,,n,30,x," for i in range(1, 21)]
        table = {f"{i}.jpg": result("sin_residuo", .9, latency=float(i)) for i in range(1, 21)}
        t, results, _ = self.run_tool(rows, table)
        lat = t.summarize(results)["latencia_ms"]
        # se descarta la primera muestra (1.0): quedan 2..20 (n=19)
        self.assertEqual((lat["p50"], lat["p95"], lat["n"]), (11.0, 20.0, 19))

    def test_latencia_con_una_sola_muestra_es_nd(self):
        t, results, _ = self.run_tool(["1,a.jpg,OK,,n,30,x,"], {"a.jpg": result("sin_residuo", .9)})
        self.assertIsNone(t.summarize(results)["latencia_ms"])

    def test_fallo_del_modelo_se_conserva_y_no_aborta(self):
        rows = ["1,a.jpg,INCIDENCIA,x,n,30,x,", "2,b.jpg,OK,,n,30,x,"]
        table = {"a.jpg": RuntimeError("boom"), "b.jpg": result("sin_residuo", .9)}
        t, results, _ = self.run_tool(rows, table)
        self.assertEqual(len(results), 2)
        self.assertEqual(results[1].decision, "OK")
        report = t.markdown_report(t.summarize(results), results)
        self.assertIn("FALLOS", report)
        self.assertIn("a.jpg", report)

    def test_imagen_ausente_va_a_no_evaluadas(self):
        t = tool()
        refs = t.read_reference(self.write(["1,falta.jpg,OK,,n,30,x,"]))
        model = FakeModel({})
        results = t.evaluate(refs, self.dir, model)
        s = t.summarize(results)
        self.assertEqual(s["no_evaluadas"], 1)
        self.assertEqual(sum(s["matriz"].values()), 0)
        self.assertEqual(model.calls, [])
        self.assertIn("falta.jpg", t.markdown_report(s, results))

    def test_discrepancia_api_es_aparte_y_no_cambia_metricas(self):
        rows = ["1,a.jpg,INCIDENCIA,x,n,30,x,OK", "2,b.jpg,OK,,n,30,x,"]
        table = {"a.jpg": result("plastico", .9), "b.jpg": result("sin_residuo", .9)}
        t, results, _ = self.run_tool(rows, table)
        s = t.summarize(results)
        self.assertEqual(s["matriz"], {"tn": 1, "fp": 0, "fn": 0, "tp": 1})
        self.assertEqual(s["discrepancias_api"]["con_opinion"], 1)
        self.assertEqual(s["discrepancias_api"]["distinta_de_local"], 1)
        self.assertEqual(s["discrepancias_api"]["distinta_de_humana"], 1)
        self.assertIn("indicio", t.markdown_report(s, results).lower())

    def test_csv_invalido(self):
        t = tool()
        with self.assertRaises(ValueError):
            t.read_reference(self.write(["1,a.jpg,TAL VEZ,,n,30,x,"]))
        with self.assertRaises(ValueError):
            t.read_reference(self.write(["1,a.jpg,OK,,n,30,x,", "1,b.jpg,OK,,n,30,x,"]))
        with self.assertRaises(ValueError):
            t.read_reference(self.write(["1,a.jpg,OK"], header="id,archivo,etiqueta_humana\n"))
        with self.assertRaises(ValueError):
            t.read_reference(self.write(["1,../a.jpg,OK,,n,30,x,"]))

    def test_main_escribe_salidas_sin_red(self):
        ref = self.write(["1,a.jpg,OK,,n,30,x,", "2,b.jpg,INCIDENCIA,x,n,30,x,"])
        out_dir = self.dir / "salida"
        table = {"a.jpg": result("carton_papel", .9), "b.jpg": result("plastico", .9)}
        lines = []
        code = tool().main(["--referencia", str(ref), "--imagenes", str(self.dir), "--salida", str(out_dir)],
                           classify=FakeModel(table), out=lines.append)
        self.assertEqual(code, 0)
        self.assertTrue((out_dir / "informe.md").is_file())
        self.assertTrue((out_dir / "resumen.json").is_file())
        with (out_dir / "por_imagen.csv").open(encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual([r["acierto"] for r in rows], ["NO", "SI"])
        self.assertEqual(rows[0]["decision"], "INCIDENCIA")
        self.assertEqual(rows[0]["clase"], "carton_papel")
        self.assertIn("FALLOS", (out_dir / "informe.md").read_text(encoding="utf-8"))

    def test_main_error_de_uso(self):
        code = tool().main(["--referencia", str(self.dir / "no.csv"), "--imagenes", str(self.dir)],
                           classify=FakeModel({}), out=lambda _: None)
        self.assertEqual(code, 2)


class InformeAutosuficienteTests(ValidarModeloTests):
    def run_main(self, rows, table, extra=(), **kw):
        ref = self.write(rows)
        out_dir = self.dir / "salida"
        lines = []
        code = tool().main(["--referencia", str(ref), "--imagenes", str(self.dir), "--salida", str(out_dir), *extra],
                           out=lines.append, **kw)
        return code, out_dir, ref, NL.join(lines)

    def suelo(self):
        grid = ((6.0,) * len(floor.FEATURES),) * (floor.GRID[0] * floor.GRID[1])
        return floor.save_reference(floor.FloorReference(grid, grid, floor.MIN_THRESHOLD, 10), self.dir)

    def test_combinacion_registra_falsos_ok_y_reutiliza_inferencia(self):
        import hashlib
        path = self.suelo()
        (self.dir / "metadata.json").write_text('{"umbral_validado": 0.8}', encoding="utf-8")
        model = FakeModel({"a.jpg": result("metal", .4, "LOW_CONFIDENCE"), "b.jpg": result("sin_residuo", .9)})
        with patch.object(floor, "score_image", side_effect=[floor.FloorScore(1, 3, (0, 0), 0),
                                                             floor.FloorScore(8, 3, (0, 1), 2)]):
            code, out_dir, _, report = self.run_main(
                ["1,a.jpg,INCIDENCIA,lata,n,30,x,", "2,b.jpg,INCIDENCIA,caja,n,30,x,"], {},
                ["--modelo-dir", str(self.dir), "--referencia-suelo", str(self.dir)], classify=model)
        self.assertEqual(code, 0)
        self.assertEqual(model.calls, ["a.jpg", "b.jpg"])
        summary = json.loads((out_dir / "resumen.json").read_text(encoding="utf-8"))
        self.assertEqual(summary["metadatos"]["confianza_minima"], .8)
        self.assertEqual(summary["metadatos"]["referencia_suelo"],
                         {"sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "umbral": 3, "fotos": 10})
        self.assertEqual(summary["falsos_ok"], 1)
        self.assertEqual(summary["falsos_ok_introducidos"], 1)
        self.assertEqual(summary["falsos_ok_corregidos"], 1)
        self.assertIn("Falsos OK introducidos", report)
        with (out_dir / "por_imagen.csv").open(encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual([(r["decision_modelo"], r["decision"]) for r in rows],
                         [("INCIDENCIA", "OK"), ("OK", "INCIDENCIA")])

    def test_fallo_de_puntuacion_no_permite_un_ok_y_se_registra(self):
        model = FakeModel({"a.jpg": result("sin_residuo", .9), "b.jpg": result("sin_residuo", .9)})
        with patch.object(floor, "score_image", side_effect=OSError("bad")):
            code, out_dir, _, report = self.run_main(
                ["1,a.jpg,OK,,n,30,x,", "2,b.jpg,INCIDENCIA,lata,n,30,x,"], {},
                ["--referencia-suelo", str(self.suelo())], classify=model)
        self.assertEqual(code, 0)
        s = json.loads((out_dir / "resumen.json").read_text(encoding="utf-8"))
        self.assertEqual(s["exactitud"], 0.5)
        self.assertEqual(s["fallos_tecnicos"], 2)
        self.assertEqual(s["falsos_ok_modelo"], 1)
        self.assertEqual(s["falsos_ok_corregidos"], 0)
        self.assertIn("FLOOR_REFERENCE_INVALID", report)
        self.assertIn("OSError", report)
        self.assertFalse(tool()._cumple(s))

    def test_referencia_rota_aborta_antes_del_modelo(self):
        model = FakeModel({})
        code, out_dir, _, _ = self.run_main(["1,a.jpg,OK,,n,30,x,"], {},
                                            ["--referencia-suelo", str(self.dir)], classify=model)
        self.assertEqual(code, 2)
        self.assertEqual(model.calls, [])
        self.assertFalse(out_dir.exists())

    def test_suelo_real_sobre_imagen_sintetica_respeta_veto_del_modelo(self):
        try:
            import numpy
            from PIL import Image
        except ImportError:
            self.skipTest("necesita numpy y Pillow")
        clean = Image.new("RGB", floor.SIZE, (110, 110, 110))
        clean.save(self.dir / "a.jpg")
        clean.save(self.dir / "b.jpg")
        ref = self.write(["1,a.jpg,OK,,n,30,x,", "2,b.jpg,INCIDENCIA,lata,n,30,x,"], images=False)
        t = tool()
        model = FakeModel({"a.jpg": result("metal", .4, "LOW_CONFIDENCE"), "b.jpg": result("metal", .96)})
        results = t.evaluate(t.read_reference(ref), self.dir, model,
                             reference=floor.build_reference([clean] * floor.MIN_IMAGES))
        self.assertEqual([r.decision for r in results], ["OK", "INCIDENCIA"])
        self.assertTrue(all(not r.technical_failure and r.floor_score == 0 for r in results))

    def test_no_cumple_si_no_hay_ambas_clases_o_faltan_imagenes(self):
        model = FakeModel({"a.jpg": result("metal", .9), "b.jpg": result("sin_residuo", .9)})
        rows = ["1,a.jpg,INCIDENCIA,x,n,30,x,"]
        for extra in ([], ["2,b.jpg,OK,,n,30,x,", "3,falta.jpg,OK,,n,30,x,"]):
            _, out_dir, _, _ = self.run_main(rows + extra, {}, classify=model)
            self.assertFalse(tool()._cumple(json.loads((out_dir / "resumen.json").read_text(encoding="utf-8"))))

    def test_informe_incluye_sha_umbrales_csv_fecha(self):
        import hashlib
        code, out_dir, ref, text = self.run_main(
            ["1,a.jpg,OK,,n,30,x,"], {}, ["--confianza-minima", "0.8", "--umbral-oscuridad", "40"],
            classify=FakeModel({"a.jpg": result("sin_residuo", .95)}))
        meta = json.loads((out_dir / "resumen.json").read_text(encoding="utf-8"))["metadatos"]
        self.assertEqual(meta["modelo_sha256"], "sha")
        self.assertEqual(meta["confianza_minima"], 0.8)
        self.assertEqual(meta["umbral_oscuridad"], 40.0)
        self.assertEqual(meta["csv_sha256"], hashlib.sha256(ref.read_bytes()).hexdigest())
        self.assertRegex(meta["fecha_utc"], r"^\d{4}-\d\d-\d\dT")
        report = (out_dir / "informe.md").read_text(encoding="utf-8")
        for needle in ("sha", meta["csv_sha256"], "0.8", "40", meta["fecha_utc"], "sin la primera"):
            self.assertIn(needle, report)

    def test_calentamiento_antes_de_medir_y_su_carga_va_aparte(self):
        events = []

        class Warm:
            load_ms, inference_ms = 800.0, 300.0

        def warm(model_dir):
            events.append("warm")
            return Warm()

        def make(model_dir, **kw):
            def classify(path):
                events.append("classify")
                return result("sin_residuo", .9)
            return classify
        code, out_dir, _, _ = self.run_main(["1,a.jpg,OK,,n,30,x,"], {}, warmup=warm, make_classifier=make)
        self.assertEqual(events, ["warm", "classify"])
        meta = json.loads((out_dir / "resumen.json").read_text(encoding="utf-8"))["metadatos"]
        self.assertEqual(meta["calentamiento"], {"carga_ms": 800.0, "primera_inferencia_ms": 300.0})

    def test_calentamiento_no_cambia_la_decision(self):
        def make(model_dir, **kw):
            return lambda path: result("sin_residuo", .5, "LOW_CONFIDENCE")
        code, out_dir, _, _ = self.run_main(["1,a.jpg,OK,,n,30,x,"], {}, warmup=lambda d: None, make_classifier=make)
        summary = json.loads((out_dir / "resumen.json").read_text(encoding="utf-8"))
        self.assertEqual(summary["matriz"]["fp"], 1)

    def make_run(self, name, table, sha):
        rows = ["1,a.jpg,OK,,n,30,x,", "2,b.jpg,INCIDENCIA,x,n,30,x,"]
        ref = self.write(rows)
        out_dir = self.dir / name
        res = {k: LocalInferenceResult(v.decision, v.confidence, v.latency_ms, v.reason, v.scores, sha,
                                       v.category, True) for k, v in table.items()}
        tool().main(["--referencia", str(ref), "--imagenes", str(self.dir), "--salida", str(out_dir)],
                    classify=FakeModel(res), out=lambda _: None)
        return out_dir

    def test_comparar_genera_tabla_v1_v2(self):
        v1 = self.make_run("v1", {"a.jpg": result("plastico", .9), "b.jpg": result("sin_residuo", .9)}, "1540eb0e" + "0" * 56)
        v2 = self.make_run("v2", {"a.jpg": result("sin_residuo", .9), "b.jpg": result("plastico", .9)}, "abcd1234" + "0" * 56)
        lines = []
        code = tool().main(["--comparar", str(v1), str(v2), "--salida", str(self.dir / "cmp")], out=lines.append)
        self.assertEqual(code, 0)
        text = NL.join(lines)
        self.assertIn("| Modelo | Fotos OK / INC | Falsos OK | Falsas INCIDENCIA en limpio | "
                      "Precisión / Recall / F1 | p50 / p95 | Estado |", text)
        self.assertIn("v1 (`1540eb0e…`)", text)
        self.assertIn("v2 (`abcd1234…`)", text)
        self.assertIn("| 1 / 1 |", text)
        self.assertIn("NO CUMPLE", text)  # v1 tiene un falso OK y un falso INCIDENCIA
        self.assertIn("CUMPLE", text.split("v2 (")[1])
        self.assertTrue((self.dir / "cmp" / "comparacion.md").is_file())

    def test_comparar_avisa_si_el_csv_de_validacion_difiere(self):
        v1 = self.make_run("v1", {"a.jpg": result("sin_residuo", .9), "b.jpg": result("plastico", .9)}, "s1")
        v2 = self.make_run("v2", {"a.jpg": result("sin_residuo", .9), "b.jpg": result("plastico", .9)}, "s2")
        path = v2 / "resumen.json"
        data = json.loads(path.read_text(encoding="utf-8"))
        data["metadatos"]["csv_sha256"] = "otro"
        path.write_text(json.dumps(data), encoding="utf-8")
        lines = []
        tool().main(["--comparar", str(v1), str(v2)], out=lines.append)
        self.assertIn("AVISO", NL.join(lines))

    def test_comparar_con_carpeta_sin_resumen_es_error_de_uso(self):
        code = tool().main(["--comparar", str(self.dir), str(self.dir)], out=lambda _: None)
        self.assertEqual(code, 2)


if __name__ == "__main__":
    unittest.main()
