import importlib.util
from pathlib import Path
import unittest

from robotica.camera_grabber import Frame


def tool():
    spec = importlib.util.spec_from_file_location("light_eval", Path("tools/evaluar_iluminacion.py"))
    module = importlib.util.module_from_spec(spec); __import__("sys").modules[spec.name] = module; spec.loader.exec_module(module); return module


class LightTests(unittest.TestCase):
    def test_generates_variants_and_reports_vision_outcomes(self):
        frame = Frame(24, 24, bytes([120, 120, 120]) * 576)
        result = tool().evaluate(frame, [frame])
        self.assertIn("brillo_mas", result["variants"])
        self.assertEqual(result["samples"], 1)


PPM_HEADER = b"P6\n24 24\n255\n"


class LightCliTests(unittest.TestCase):
    def test_main_without_images_folder_exits_nonzero(self):
        import contextlib, io
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as directory:
            err = io.StringIO()
            out = Path(directory) / "salida.json"
            with contextlib.redirect_stderr(err):
                code = tool().main(["--salida", str(out), "--imagenes", str(Path(directory) / "no_existe")])
            self.assertNotEqual(code, 0)
            self.assertFalse(out.exists())
            self.assertIn("no hay imágenes", err.getvalue())

    def test_main_evaluates_ppm_folder(self):
        import json
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as directory:
            folder = Path(directory) / "fotos"
            folder.mkdir()
            for name in ("a.ppm", "b.ppm"):
                (folder / name).write_bytes(PPM_HEADER + bytes([120, 120, 120]) * 576)
            out = Path(directory) / "salida.json"
            code = tool().main(["--salida", str(out), "--imagenes", str(folder)])
            self.assertEqual(code, 0)
            self.assertEqual(json.loads(out.read_text(encoding="utf-8"))["samples"], 2)
