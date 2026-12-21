"""tools/preparar_dataset_v2.py con un dataset sintetico y sin entrenar de verdad."""
import hashlib
import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path

from test_capturar_escenas import fill_protocol, load

ROOT = Path(__file__).resolve().parents[1]
NL = chr(10)


def prep_tool():
    spec = importlib.util.spec_from_file_location("preparar_dataset_v2", ROOT / "tools" / "preparar_dataset_v2.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class PrepararDatasetTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.capt = load("capturar_escenas")
        self.tool = prep_tool()
        self.log, self.commands = [], []
        self.base = self.root / "base"
        for clase in ("plastico", "carton_papel"):
            (self.base / clase).mkdir(parents=True)
            for i in range(3):
                (self.base / clase / f"realwaste_{clase}_{i}.jpg").write_bytes(f"base {clase} {i}".encode())
        fill_protocol(self.capt, self.root / "entrenamiento", "entrenamiento")
        fill_protocol(self.capt, self.root / "validacion", "validacion", group_prefix="v")
        self.salida = self.root / "v2"

    def runner(self, code=0):
        def run(command):
            self.commands.append(list(command))
            return code
        return run

    def run_tool(self, *extra, runner=None, tf=True):
        return self.tool.main(
            ["--base", str(self.base), "--propias", str(self.root / "entrenamiento"), "--salida", str(self.salida),
             *extra], out=self.log.append, runner=runner or self.runner(), has_tensorflow=lambda: tf)

    def text(self):
        return NL.join(self.log)

    def test_fusiona_en_carpeta_nueva_sin_tocar_el_origen(self):
        before = sorted(p.name for p in self.base.rglob("*.jpg"))
        self.assertEqual(self.run_tool(), 0)
        dataset = self.salida / "dataset"
        self.assertEqual(len(list((dataset / "sin_residuo").glob("*.jpg"))), 40)
        self.assertEqual(len(list((dataset / "plastico").glob("realwaste_*.jpg"))), 3)
        self.assertEqual(sorted(p.name for p in self.base.rglob("*.jpg")), before)

    def test_manifest_con_recuentos_sha_y_hash_del_conjunto(self):
        self.run_tool()
        manifest = json.loads((self.salida / "manifest.json").read_text(encoding="utf-8"))
        self.assertEqual(manifest["clases"]["sin_residuo"]["fotos"], 40)
        self.assertEqual(manifest["clases"]["sin_residuo"]["grupos"]["sin_residuo:zona-0"], 10)
        self.assertEqual(manifest["clases"]["carton_papel"]["fotos"], 3)
        self.assertEqual(manifest["clases"]["plastico"]["fotos"], 63)
        entry = next(e for e in manifest["archivos"] if e["ruta"].startswith("carton_papel/"))
        path = self.salida / "dataset" / entry["ruta"]
        self.assertEqual(entry["sha256"], hashlib.sha256(path.read_bytes()).hexdigest())
        self.assertEqual(entry["origen"], "base")
        self.assertEqual(sum(e["origen"] == "propias" for e in manifest["archivos"]), 100)
        lines = sorted(f"{e['ruta']}:{e['sha256']}" for e in manifest["archivos"])
        self.assertEqual(manifest["sha256_conjunto"], hashlib.sha256(NL.join(lines).encode()).hexdigest())
        self.assertEqual(manifest["semilla"], 42)

    def test_lanza_el_entrenamiento_con_los_flags_reales(self):
        self.run_tool()
        self.assertEqual(len(self.commands), 1)
        command = self.commands[0]
        self.assertTrue(command[1].endswith("train_mobilenet.py"))
        real_flags = self.tool.train_flags()
        used = [c for c in command if c.startswith("--")]
        self.assertTrue({"--dataset", "--salida", "--semilla", "--int8"} <= set(used))
        self.assertTrue(set(used) <= real_flags, set(used) - real_flags)
        self.assertEqual(command[command.index("--semilla") + 1], "42")
        self.assertEqual(Path(command[command.index("--dataset") + 1]), self.salida / "dataset")
        self.assertEqual(Path(command[command.index("--salida") + 1]), self.salida / "modelo")

    def test_flag_inexistente_en_el_entrenador_aborta(self):
        original = self.tool.train_flags
        self.tool.train_flags = lambda: {"--dataset", "--salida"}
        self.addCleanup(setattr, self.tool, "train_flags", original)
        self.assertEqual(self.run_tool(), 2)
        self.assertEqual(self.commands, [])
        self.assertIn("--semilla", self.text())

    def test_protocolo_incompleto_falla_sin_crear_nada(self):
        csv_path = self.root / "entrenamiento" / "referencia_humana.csv"
        lines = csv_path.read_text(encoding="utf-8").splitlines()
        csv_path.write_text(NL.join(l for l in lines if "inc_obj-4_" not in l) + NL, encoding="utf-8")
        self.assertEqual(self.run_tool(), 2)
        self.assertIn("protocolo", self.text())
        self.assertFalse(self.salida.exists())
        self.assertEqual(self.commands, [])

    def test_foto_de_validacion_dentro_del_dataset_falla_y_limpia(self):
        stolen = next((self.root / "validacion").glob("inc_*.jpg"))
        (self.base / "plastico" / "realwaste_robada.jpg").write_bytes(stolen.read_bytes())
        self.assertEqual(self.run_tool(), 2)
        self.assertIn(stolen.name, self.text())
        self.assertFalse(self.salida.exists())
        self.assertEqual(self.commands, [])

    def test_grupo_de_validacion_dentro_del_dataset_falla(self):
        for photo in (self.root / "validacion").glob("*.jpg"):  # mismos grupos que entrenamiento, otras fotos
            photo.unlink()
        shutil_root = self.root / "validacion"
        for child in list(shutil_root.iterdir()):
            child.unlink()
        fill_protocol(self.capt, shutil_root, "validacion")  # sin prefijo: grupos zona-N y obj-N compartidos
        for photo in shutil_root.glob("*.jpg"):
            photo.write_bytes(b"otra foto " + photo.name.encode())
        self.assertEqual(self.run_tool(), 2)
        self.assertIn("grupo", self.text())
        self.assertFalse(self.salida.exists())

    def test_salida_existente_no_se_sobrescribe(self):
        self.salida.mkdir()
        (self.salida / "mio.txt").write_text("importante", encoding="utf-8")
        self.assertEqual(self.run_tool(), 2)
        self.assertEqual((self.salida / "mio.txt").read_text(encoding="utf-8"), "importante")

    def test_dice_que_se_ejecuta_en_el_portatil_y_falla_sin_tensorflow(self):
        self.assertEqual(self.run_tool(tf=False), 2)
        self.assertIn("portátil", self.text().lower())
        self.assertIn("TensorFlow", self.text())
        self.assertEqual(self.commands, [])
        self.assertFalse(self.salida.exists())

    def test_sin_entrenar_prepara_sin_tensorflow(self):
        self.assertEqual(self.run_tool("--sin-entrenar", tf=False), 0)
        self.assertTrue((self.salida / "manifest.json").is_file())
        self.assertEqual(self.commands, [])

    def test_codigo_de_error_del_entrenamiento_se_propaga(self):
        self.assertEqual(self.run_tool(runner=self.runner(7)), 7)

    def test_imprime_los_siguientes_pasos(self):
        self.run_tool()
        self.assertIn("elegir_umbral.py", self.text())
        self.assertIn("instalar_modelo.sh", self.text())

    def test_comprobaciones_del_dataset(self):
        dataset = self.root / "solo"
        (dataset / "plastico").mkdir(parents=True)
        for i in range(2):
            (dataset / "plastico" / f"plastico_g{i}_20261210T101500_01.jpg").write_bytes(b"x%d" % i)
        (dataset / "metal").mkdir()
        (dataset / "metal" / "metal_g0_20261210T101500_01.jpg").write_bytes(b"m")
        problems = self.tool.check_dataset(dataset, self.root / "validacion")
        joined = NL.join(problems)
        self.assertIn("sin_residuo", joined)
        self.assertIn("metal", joined)
        self.assertNotIn("plastico tiene", joined)


if __name__ == "__main__":
    unittest.main()
