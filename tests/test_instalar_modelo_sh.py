"""scripts/instalar_modelo.sh (y tools/verificar_modelo.py). Los tests .sh corren en Linux/WSL."""
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "instalar_modelo.sh"
LABELS = "sin_residuo\ncarton_papel\nplastico\n"


def make_model(folder: Path, payload=b"modelo-v2", labels=LABELS, with_threshold=True, corrupt=False) -> str:
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "model.tflite").write_bytes(payload)
    (folder / "labels.txt").write_text(labels, encoding="utf-8")
    sha = hashlib.sha256(payload).hexdigest()
    meta = {"clases": [l for l in labels.split() if l], "archivos": {"model.tflite": {"sha256": "0" * 64 if corrupt else sha}}}
    if with_threshold:
        meta["umbral_validado"] = 0.8
    (folder / "metadata.json").write_text(json.dumps(meta), encoding="utf-8")
    return sha


class VerificarModeloTests(unittest.TestCase):
    def test_int8_renombrado_solo_con_huella_explicita(self):
        sys.path.insert(0, str(ROOT / "tools"))
        import verificar_modelo as vm
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            sha = make_model(folder, corrupt=True)
            path = folder / "metadata.json"
            meta = json.loads(path.read_text())
            meta["archivos"]["otro.bin"] = {"sha256": sha}
            path.write_text(json.dumps(meta))
            with self.assertRaises(vm.ModelFolderError):
                vm.verify_model_dir(folder)
            meta["archivos"]["model_int8.tflite"] = {"sha256": sha}
            path.write_text(json.dumps(meta))
            self.assertEqual(vm.verify_model_dir(folder)[0], sha)

    def test_modulo_valida_sha_y_etiquetas(self):
        sys.path.insert(0, str(ROOT / "tools"))
        import verificar_modelo as vm
        with tempfile.TemporaryDirectory() as tmp:
            sha = make_model(Path(tmp) / "ok")
            self.assertEqual(vm.verify_model_dir(Path(tmp) / "ok")[0], sha)
            make_model(Path(tmp) / "mal", corrupt=True)
            with self.assertRaises(vm.ModelFolderError):
                vm.verify_model_dir(Path(tmp) / "mal")
            for bad in ("plastico\n", "sin_residuo\nraro\n", "sin_residuo\nsin_residuo\n", "plastico\nmetal\n"):
                make_model(Path(tmp) / "l", labels=bad)
                with self.assertRaises(vm.ModelFolderError, msg=bad):
                    vm.verify_model_dir(Path(tmp) / "l")


@unittest.skipIf(sys.platform == "win32", "los tests .sh se ejecutan en WSL/Linux")
class InstalarModeloShTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.models = self.root / "models"
        self.models.mkdir()
        self.src = self.root / "salida"
        self.sha = make_model(self.src)

    def run_sh(self, *args, env=None):
        full_env = dict(os.environ, **(env or {}))
        return subprocess.run(["sh", str(SCRIPT), "--models-dir", str(self.models), *args], capture_output=True,
                              text=True, timeout=60, env=full_env, check=False)

    def current_sha(self):
        return hashlib.sha256((self.models / "actual" / "model.tflite").read_bytes()).hexdigest()

    def test_instala_en_vN_cambia_actual_e_imprime_el_sha(self):
        r = self.run_sh(str(self.src), "--version", "v2")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue((self.models / "v2" / "model.tflite").is_file())
        self.assertTrue((self.models / "actual").is_symlink())
        self.assertEqual(self.current_sha(), self.sha)
        self.assertIn(self.sha, r.stdout)

    def test_no_sobrescribe_una_version_existente(self):
        self.run_sh(str(self.src), "--version", "v2")
        other = self.root / "otro"
        make_model(other, payload=b"otro modelo")
        r = self.run_sh(str(other), "--version", "v2")
        self.assertNotEqual(r.returncode, 0)
        self.assertEqual(hashlib.sha256((self.models / "v2" / "model.tflite").read_bytes()).hexdigest(), self.sha)

    def test_sha_que_no_coincide_no_instala_nada(self):
        bad = self.root / "malo"
        make_model(bad, corrupt=True)
        r = self.run_sh(str(bad), "--version", "v2")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("SHA-256", r.stderr)
        self.assertEqual(sorted(p.name for p in self.models.iterdir()), [])

    def test_labels_invalidas_no_instalan(self):
        for bad in ("plastico\nmetal\n", "sin_residuo\nraro\n"):
            folder = self.root / "l"
            make_model(folder, labels=bad)
            self.assertNotEqual(self.run_sh(str(folder), "--version", "v2").returncode, 0, bad)
        self.assertEqual(sorted(p.name for p in self.models.iterdir()), [])

    def test_version_automatica_conserva_la_anterior_y_revertir_vuelve(self):
        self.run_sh(str(self.src))
        second = self.root / "dos"
        sha2 = make_model(second, payload=b"modelo-v3")
        r = self.run_sh(str(second))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue((self.models / "v2").is_dir() and (self.models / "v3").is_dir())
        self.assertEqual(self.current_sha(), sha2)
        r = self.run_sh("--revertir")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.current_sha(), self.sha)
        self.assertIn(self.sha, r.stdout)
        self.run_sh("--revertir")  # revertir de nuevo vuelve a la otra
        self.assertEqual(self.current_sha(), sha2)

    def test_actual_heredado_como_carpeta_se_conserva_como_v1_y_se_puede_revertir(self):
        legacy = self.models / "actual"
        legacy.mkdir()
        (legacy / "model.tflite").write_bytes(b"viejo")
        r = self.run_sh(str(self.src))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual((self.models / "v1" / "model.tflite").read_bytes(), b"viejo")
        self.assertEqual(self.current_sha(), self.sha)
        self.assertEqual(self.run_sh("--revertir").returncode, 0)
        self.assertEqual((self.models / "actual" / "model.tflite").read_bytes(), b"viejo")

    def test_revertir_sin_version_anterior_falla(self):
        self.run_sh(str(self.src), "--version", "v2")
        r = self.run_sh("--revertir")
        self.assertNotEqual(r.returncode, 0)
        self.assertEqual(self.current_sha(), self.sha)

    def test_modo_copia_cuando_no_hay_enlaces(self):
        env = {"UAX_SIN_ENLACES": "1"}
        r = self.run_sh(str(self.src), "--version", "v2", env=env)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertFalse((self.models / "actual").is_symlink())
        self.assertEqual(self.current_sha(), self.sha)
        second = self.root / "dos"
        make_model(second, payload=b"modelo-v3")
        self.assertEqual(self.run_sh(str(second), "--version", "v3", env=env).returncode, 0)
        self.assertEqual(self.run_sh("--revertir", env=env).returncode, 0)
        self.assertEqual(self.current_sha(), self.sha)
        self.assertTrue((self.models / "v3").is_dir())

    def test_avisa_si_el_modelo_no_tiene_umbral_validado(self):
        folder = self.root / "sinumbral"
        make_model(folder, with_threshold=False)
        r = self.run_sh(str(folder), "--version", "v2")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("umbral", r.stderr)

    def test_uso_incorrecto(self):
        self.assertNotEqual(self.run_sh().returncode, 0)
        self.assertNotEqual(self.run_sh(str(self.root / "no-existe")).returncode, 0)
        self.assertNotEqual(self.run_sh(str(self.src), "--version", "../x").returncode, 0)


if __name__ == "__main__":
    unittest.main()
