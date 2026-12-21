"""scripts/mando.sh carga datos/sesion.env (Python de la IA, API) y el modelo instalado (solo POSIX)."""

import os
import shutil
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SH = shutil.which("sh")
POSIX = os.name == "posix" and SH is not None

FAKE_PYTHON = """#!/bin/sh
echo "ARGS $*"
echo "API_KEY=${UAX_API_KEY:-}"
"""


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class MandoScriptTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp, True)
        (self.tmp / "scripts").mkdir()
        shutil.copy(ROOT / "scripts" / "mando.sh", self.tmp / "scripts" / "mando.sh")
        (self.tmp / "src").mkdir()
        self.fake = self.tmp / "fake_python"
        self.fake.write_text(FAKE_PYTHON, encoding="utf-8", newline="\n")
        self.fake.chmod(self.fake.stat().st_mode | stat.S_IXUSR)
        (self.tmp / "datos").mkdir()

    def write_env(self) -> None:
        (self.tmp / "datos" / "sesion.env").write_text(
            f"UAX_PYTHON={self.fake}\nUAX_API_KEY=clave-falsa\n", encoding="utf-8", newline="\n")

    def install_model(self) -> None:
        model_dir = self.tmp / "models" / "actual"
        model_dir.mkdir(parents=True)
        (model_dir / "model.tflite").write_bytes(b"x")

    def run_mando(self, *args: str) -> str:
        env = {k: v for k, v in os.environ.items() if not k.startswith("UAX_")}
        env["UAX_PYTHON"] = str(self.fake)  # por si sesion.env no existe
        done = subprocess.run([SH, str(self.tmp / "scripts" / "mando.sh"), *args], env=env,
                              capture_output=True, text=True, timeout=20, check=False)
        self.assertEqual(done.returncode, 0, done.stderr)
        return done.stdout + done.stderr

    def test_session_env_is_loaded(self) -> None:
        self.write_env()
        out = self.run_mando("--ultrasonido", "D2:D3")
        self.assertIn("API_KEY=clave-falsa", out)

    def test_installed_model_is_used_by_default(self) -> None:
        self.write_env()
        self.install_model()
        out = self.run_mando("--ultrasonido", "D2:D3")
        self.assertIn(f"--modelo-dir {self.tmp / 'models' / 'actual'}", out)

    def test_explicit_model_dir_is_kept(self) -> None:
        self.write_env()
        self.install_model()
        out = self.run_mando("--ultrasonido", "D2:D3", "--modelo-dir", "otro")
        self.assertEqual(out.count("--modelo-dir"), 1)
        self.assertIn("--modelo-dir otro", out)

    def test_simulation_ignores_session_and_model(self) -> None:
        self.write_env()
        self.install_model()
        out = self.run_mando("--simulado")
        self.assertIn("API_KEY=\n", out)
        self.assertNotIn("--modelo-dir", out)

    def test_missing_session_env_warns(self) -> None:
        out = self.run_mando("--ultrasonido", "D2:D3")
        self.assertIn("falta", out)
        self.assertIn("sesion.env", out)


if __name__ == "__main__":
    unittest.main()
