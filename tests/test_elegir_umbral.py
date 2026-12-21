"""tools/elegir_umbral.py: barrido de umbral sobre la validacion con un clasificador falso."""
import hashlib
import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path

from robotica.local_inference import LocalInferenceResult

ROOT = Path(__file__).resolve().parents[1]
HEADER = "id,archivo,etiqueta_humana,objeto,iluminacion,distancia_cm,autor_alias,opinion_api\n"


def tool():
    spec = importlib.util.spec_from_file_location("elegir_umbral", ROOT / "tools" / "elegir_umbral.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def result(label, confidence, reason=None):
    ok = label == "sin_residuo"
    return LocalInferenceResult("OK" if ok else "INCIDENCIA", confidence, 10.0,
                                reason or ("CLASSIFIED" if ok else "WASTE_DETECTED"),
                                {label: confidence}, "sha-modelo", label, True)


class Fake:
    def __init__(self, table):
        self.table, self.calls, self.min_confidences = table, [], []

    def __call__(self, path):
        self.calls.append(Path(path).name)
        return self.table[Path(path).name]


class ElegirUmbralTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.images = self.dir / "validacion"
        self.images.mkdir()
        self.model = self.dir / "modelo"
        self.model.mkdir()
        (self.model / "metadata.json").write_text(json.dumps({"clases": ["a"], "semilla": 42}), encoding="utf-8")
        self.manifest = self.dir / "manifest.json"
        self.manifest.write_text(json.dumps({"archivos": [{"ruta": "x", "sha256": "0" * 64}]}), encoding="utf-8")

    def build(self, clean, inc):
        """clean/inc: listas de (clase, confianza). Devuelve (csv, tabla)."""
        rows, table = [], {}
        for kind, items in (("OK", clean), ("INCIDENCIA", inc)):
            for i, (label, conf) in enumerate(items):
                name = f"{kind[:2].lower()}_{i:02d}.jpg"
                (self.images / name).write_bytes(name.encode())
                rows.append(f"{len(rows) + 1},{name},{kind},x,n,30,x,")
                table[name] = result(label, conf)
        csv_path = self.dir / "ref.csv"
        csv_path.write_text(HEADER + "\n".join(rows) + "\n", encoding="utf-8")
        return csv_path, table

    def run_tool(self, csv_path, table, *extra):
        fake, lines = Fake(table), []
        code = tool().main(["--referencia", str(csv_path), "--imagenes", str(self.images),
                            "--modelo-dir", str(self.model), "--manifest", str(self.manifest), *extra],
                           classify=fake, out=lines.append)
        return code, fake, "\n".join(lines)

    def metadata(self):
        return json.loads((self.model / "metadata.json").read_text(encoding="utf-8"))

    def test_elige_el_umbral_minimo_que_cumple_y_lo_escribe_en_metadata(self):
        clean = [("sin_residuo", .95)] * 10
        inc = [("plastico", .9)] * 9 + [("sin_residuo", .70)]  # falso OK mientras umbral <= 0.70
        csv_path, table = self.build(clean, inc)
        code, fake, text = self.run_tool(csv_path, table)
        self.assertEqual(code, 0)
        meta = self.metadata()
        self.assertEqual(meta["umbral_validado"], 0.71)
        self.assertEqual(meta["sha256_validacion"], hashlib.sha256(csv_path.read_bytes()).hexdigest())
        self.assertEqual(meta["semilla"], 42)  # lo anterior se conserva
        self.assertIn("0.71", text)

    def test_una_inferencia_por_imagen_y_barrido_050_a_099(self):
        csv_path, table = self.build([("sin_residuo", .95)] * 10, [("plastico", .9)] * 10)
        _, fake, _ = self.run_tool(csv_path, table)
        self.assertEqual(len(fake.calls), 20)
        self.assertEqual(len(set(fake.calls)), 20)
        thresholds = tool().thresholds()
        self.assertEqual((thresholds[0], thresholds[-1], len(thresholds)), (0.50, 0.99, 50))
        self.assertEqual(thresholds[1], 0.51)

    def test_sin_umbral_valido_sale_con_codigo_distinto_de_cero_y_no_toca_metadata(self):
        clean = [("sin_residuo", .95)] * 10
        inc = [("plastico", .9)] * 9 + [("sin_residuo", .97)]
        csv_path, table = self.build(clean, inc)
        before = self.metadata()
        code, _, text = self.run_tool(csv_path, table)
        self.assertNotEqual(code, 0)
        self.assertIn("Ningún umbral", text)
        self.assertEqual(self.metadata(), before)

    def test_elige_el_minimo_cuando_todo_cumple_desde_050(self):
        # 2 de 10 limpias con confianza .6: falsa INCIDENCIA 20 % para umbral > .6 -> solo vale <= .6
        clean = [("sin_residuo", .95)] * 8 + [("sin_residuo", .6)] * 2
        inc = [("plastico", .9)] * 10
        csv_path, table = self.build(clean, inc)
        code, _, _ = self.run_tool(csv_path, table)
        self.assertEqual(code, 0)
        self.assertEqual(self.metadata()["umbral_validado"], 0.5)

    def test_se_niega_si_la_validacion_contiene_fotos_de_entrenamiento(self):
        csv_path, table = self.build([("sin_residuo", .95)] * 10, [("plastico", .9)] * 10)
        stolen = hashlib.sha256((self.images / "ok_03.jpg").read_bytes()).hexdigest()
        self.manifest.write_text(json.dumps({"archivos": [{"ruta": "sin_residuo/x.jpg", "sha256": stolen}]}),
                                 encoding="utf-8")
        before = self.metadata()
        code, fake, text = self.run_tool(csv_path, table)
        self.assertEqual(code, 2)
        self.assertIn("ok_03.jpg", text)
        self.assertEqual(fake.calls, [])
        self.assertEqual(self.metadata(), before)

    def test_exige_manifest_salvo_opcion_explicita(self):
        csv_path, table = self.build([("sin_residuo", .95)] * 10, [("plastico", .9)] * 10)
        self.manifest.unlink()
        fake, lines = Fake(table), []
        args = ["--referencia", str(csv_path), "--imagenes", str(self.images), "--modelo-dir", str(self.model)]
        self.assertEqual(tool().main(args, classify=fake, out=lines.append), 2)
        self.assertEqual(tool().main(args + ["--sin-manifest"], classify=fake, out=lines.append), 0)
        self.assertIn("AVISO", "\n".join(lines))

    def test_imagen_ausente_es_error_de_uso(self):
        csv_path, table = self.build([("sin_residuo", .95)] * 10, [("plastico", .9)] * 10)
        (self.images / "ok_00.jpg").unlink()
        code, _, text = self.run_tool(csv_path, table)
        self.assertEqual(code, 2)
        self.assertIn("ok_00.jpg", text)

    def test_fallo_tecnico_cuenta_como_incidencia_siempre(self):
        clean = [("sin_residuo", .95)] * 9 + [("sin_residuo", .95)]
        csv_path, table = self.build(clean, [("plastico", .9)] * 10)
        table["ok_00.jpg"] = LocalInferenceResult("INCIDENCIA", 0.0, 0.0, "IMAGEN_OSCURA", {}, "s")
        code, _, _ = self.run_tool(csv_path, table)  # 1 de 10 limpias falla: 10 % = limite
        self.assertEqual(code, 0)

    def test_metadata_ausente_es_error_de_uso(self):
        csv_path, table = self.build([("sin_residuo", .95)] * 10, [("plastico", .9)] * 10)
        (self.model / "metadata.json").unlink()
        code, fake, _ = self.run_tool(csv_path, table)
        self.assertEqual(code, 2)
        self.assertEqual(fake.calls, [])

    def test_escribe_el_barrido_si_se_pide_salida(self):
        csv_path, table = self.build([("sin_residuo", .95)] * 10, [("plastico", .9)] * 10)
        self.run_tool(csv_path, table, "--salida", str(self.dir / "out"))
        lines = (self.dir / "out" / "barrido_umbral.csv").read_text(encoding="utf-8").splitlines()
        self.assertEqual(len(lines), 51)


if __name__ == "__main__":
    unittest.main()
