"""Flujo v2: rutas por defecto, calentamiento del modelo y CSV de ejemplo."""
import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path

from robotica import infer_image_cli, local_inference, real_photo_eval

ROOT = Path(__file__).resolve().parents[1]


def load_tool(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class RutaPorDefectoTests(unittest.TestCase):
    def test_todas_apuntan_a_models_actual(self):
        esperado = ROOT / "models" / "actual"
        self.assertEqual(load_tool("validar_modelo_escenas").DEFAULT_MODEL_DIR, esperado)
        self.assertEqual(infer_image_cli.DEFAULT_MODEL_DIR, esperado)
        self.assertEqual(real_photo_eval.DEFAULT_MODEL_DIR, esperado)


class CalentamientoTests(unittest.TestCase):
    def test_devuelve_carga_e_inferencia_por_separado_y_usa_imagen_sintetica(self):
        calls = []

        class Fake:
            def classify(self, path):
                calls.append(("classify", Path(path).read_bytes()))
                return {"sin_residuo": 0.9, "plastico": 0.1}

        ticks = iter([0.0, 0.5, 0.5, 0.52])  # carga 500 ms, inferencia 20 ms

        def loader(model_dir):
            calls.append(("load", str(model_dir)))
            return Fake()

        warm = local_inference.warm_up(
            "m", loader=loader, image_writer=lambda p: Path(p).write_bytes(b"sintetica"),
            clock=lambda: next(ticks))
        self.assertEqual(warm.load_ms, 500.0)
        self.assertAlmostEqual(warm.inference_ms, 20.0)
        self.assertEqual(calls, [("load", "m"), ("classify", b"sintetica")])

    def test_fallo_del_modelo_no_lanza(self):
        def loader(_):
            raise RuntimeError("roto")
        warm = local_inference.warm_up("m", loader=loader, image_writer=lambda p: None)
        self.assertIsNone(warm)

    def test_no_cambia_la_decision(self):
        class Fake:
            model_sha256 = "s"

            def classify(self, path):
                return {"sin_residuo": 0.4, "plastico": 0.6}
        r = local_inference._decide({"sin_residuo": 0.4, "plastico": 0.6}, 0.7, 1.0, "s")
        self.assertEqual((r.decision, r.reason), ("INCIDENCIA", "LOW_CONFIDENCE"))


class EjemploReferenciaTests(unittest.TestCase):
    def test_ejemplo_pasa_read_reference_y_usa_distancias_del_protocolo(self):
        v = load_tool("validar_modelo_escenas")
        path = ROOT / "data" / "validacion" / "referencia_humana.example.csv"
        refs = v.read_reference(path)
        self.assertTrue({r.distancia_cm for r in refs} <= {"20", "30", "40"})
        header = path.read_text(encoding="utf-8").splitlines()[0].split(",")
        self.assertIn("clase", header)


if __name__ == "__main__":
    unittest.main()
