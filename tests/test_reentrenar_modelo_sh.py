"""scripts/reentrenar_modelo.sh: envoltorio fino de tools/preparar_dataset_v2.py (WSL/Linux)."""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "reentrenar_modelo.sh"


@unittest.skipIf(sys.platform == "win32", "los tests .sh se ejecutan en WSL/Linux")
class ReentrenarShTests(unittest.TestCase):
    def run_sh(self, *args, **env):
        return subprocess.run(["sh", str(SCRIPT), *args], capture_output=True, text=True, timeout=60, check=False,
                              env=dict(os.environ, **env))

    def test_se_niega_en_la_pi_y_dice_que_es_del_portatil(self):
        r = self.run_sh("--base", "x", UAX_ARQUITECTURA="aarch64")
        self.assertEqual(r.returncode, 2)
        self.assertIn("PORTÁTIL", r.stderr)
        self.assertIn("TensorFlow", r.stderr)

    def test_pasa_los_argumentos_a_preparar_dataset_v2(self):
        with tempfile.TemporaryDirectory() as tmp:
            stub = Path(tmp) / "py"
            stub.write_text('#!/bin/sh\necho "$@"\n', encoding="utf-8")
            stub.chmod(0o755)
            r = self.run_sh("--base", "b", "--salida", "s", UAX_PYTHON=str(stub), UAX_ARQUITECTURA="x86_64")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("preparar_dataset_v2.py --base b --salida s", r.stdout)

    def test_sin_argumentos_obligatorios_falla_con_el_uso_de_la_herramienta(self):
        r = self.run_sh(UAX_ARQUITECTURA="x86_64", UAX_PYTHON=sys.executable)
        self.assertEqual(r.returncode, 2)
        self.assertIn("--base", r.stderr)


if __name__ == "__main__":
    unittest.main()
