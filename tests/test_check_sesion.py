import importlib.util
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest



def collect(root: Path, disk_free: int, **kwargs):
    spec = importlib.util.spec_from_file_location("check_sesion", Path("tools/check_sesion.py"))
    module = importlib.util.module_from_spec(spec); sys.modules[spec.name] = module; spec.loader.exec_module(module)
    return module.collect(root, disk_free=disk_free, **kwargs)


class SessionCheckTests(unittest.TestCase):
    def test_reports_missing_required_local_artifacts_without_reading_secrets(self):
        with TemporaryDirectory() as directory:
            checks = {item.name: item for item in collect(Path(directory), disk_free=1024**3)}
            self.assertEqual(checks["modelo"].status, "FALLO")
            self.assertEqual(checks["disco"].status, "OK")

    def test_busca_el_modelo_en_models_actual_como_la_busqueda(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "models" / "actual").mkdir(parents=True)
            (root / "models" / "actual" / "model.tflite").write_bytes(b"x")
            (root / "models" / "actual" / "labels.txt").write_text("lata", encoding="utf-8")
            checks = {item.name: item for item in collect(root, disk_free=1024**3)}
            self.assertEqual(checks["modelo"].status, "OK")
            self.assertEqual(checks["etiquetas"].status, "OK")

    def test_admite_otra_carpeta_de_modelo(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "otro").mkdir()
            (root / "otro" / "model.tflite").write_bytes(b"x")
            checks = {item.name: item for item in collect(root, disk_free=1024**3, model_dir=Path("otro"))}
            self.assertEqual(checks["modelo"].status, "OK")
            self.assertEqual(checks["etiquetas"].status, "FALLO")
