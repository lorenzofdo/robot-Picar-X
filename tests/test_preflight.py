"""Pruebas del lanzador de lectura, sin acceder a actuadores.

Comprueban que el lanzador encuentra el módulo y funciona desde otra carpeta y
con rutas con espacios. No validan las lecturas de una Raspberry real: fuera
de la Pi la mayoría de valores salen como DESCONOCIDO, y eso es lo esperado.
"""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(os.name == "posix" and shutil.which("sh") and shutil.which("python3"),
                     "requiere sh y python3 nativos de POSIX")
class PreflightTests(unittest.TestCase):
    def run_launcher(self, extra_env=None):
        tmp = tempfile.TemporaryDirectory(prefix="robot pruebas ")
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "proyecto con espacios y d'apóstrofo"
        (root / "scripts").mkdir(parents=True)
        shutil.copy2(ROOT / "scripts" / "preflight.sh", root / "scripts")
        shutil.copytree(ROOT / "src", root / "src", ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        env = os.environ.copy()
        env.pop("PYTHONPATH", None)
        env.update(extra_env or {})
        result = subprocess.run(
            ["sh", str(root / "scripts" / "preflight.sh")],
            cwd=tmp.name, env=env, capture_output=True, text=True, timeout=30,
        )
        return root, result

    def test_launcher_works_from_other_directory_and_unusual_path(self):
        root, result = self.run_launcher()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Diagnóstico informativo de la Raspberry", result.stdout)
        self.assertIn("no autoriza movimiento", result.stdout)
        self.assertNotIn("No module named", result.stderr)
        self.assertFalse(list(root.rglob("__pycache__")))

    def test_launcher_ignores_external_python_customizations(self):
        # Simula código ajeno que Python cargaría al arrancar: un sitecustomize.py
        # en una carpeta añadida mediante PYTHONPATH. Sin aislamiento, se ejecuta.
        with tempfile.TemporaryDirectory() as foreign:
            marker = Path(foreign) / "cargado.txt"
            (Path(foreign) / "sitecustomize.py").write_text(
                f"open({str(marker)!r}, 'w').write('sitecustomize')\n", encoding="utf-8")
            _, result = self.run_launcher({"PYTHONPATH": foreign})
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertFalse(marker.exists(), "el lanzador cargó código ajeno al arrancar")

    def test_test_runner_ignores_external_python_customizations(self):
        # Copia test.sh junto a una prueba trivial (no la suite real, para no
        # lanzarse a sí misma) y comprueba que un sitecustomize ajeno no se carga.
        with tempfile.TemporaryDirectory(prefix="lanzador pruebas ") as tmp, \
             tempfile.TemporaryDirectory() as foreign:
            root = Path(tmp)
            (root / "scripts").mkdir()
            (root / "src").mkdir()
            (root / "tests").mkdir()
            shutil.copy2(ROOT / "scripts" / "test.sh", root / "scripts")
            (root / "tests" / "test_trivial.py").write_text(
                "import unittest\n\nclass T(unittest.TestCase):\n"
                "    def test_ok(self):\n        self.assertTrue(True)\n", encoding="utf-8")
            marker = Path(foreign) / "cargado.txt"
            (Path(foreign) / "sitecustomize.py").write_text(
                f"open({str(marker)!r}, 'w').write('sitecustomize')\n", encoding="utf-8")
            env = os.environ.copy()
            env["PYTHONPATH"] = foreign
            result = subprocess.run(["sh", str(root / "scripts" / "test.sh")], cwd="/",
                                    env=env, capture_output=True, text=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("Ran 1 test", result.stderr)
            self.assertFalse(marker.exists(), "test.sh cargó código ajeno al arrancar")

    @unittest.skipUnless(Path("/proc/meminfo").exists(), "requiere /proc/meminfo de Linux")
    def test_memory_is_read_on_linux(self):
        _, result = self.run_launcher()
        self.assertRegex(result.stdout, r"Memoria total del sistema: \d+ kB")


if __name__ == "__main__":
    unittest.main()
