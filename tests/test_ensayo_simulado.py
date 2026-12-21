"""El ensayo simulado apunta a pruebas que existen (si se renombra una, falla aquí y no el martes)."""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "ensayo_simulado.sh"


def _points() -> list[tuple[str, str]]:
    text = SCRIPT.read_text(encoding="utf-8")
    block = re.search(r"PUNTOS='\n(.*?)\n'", text, re.S).group(1)
    return [tuple(line.split("|", 1)) for line in block.splitlines() if line.strip()]


class EnsayoSimuladoTest(unittest.TestCase):
    def test_every_point_names_an_existing_test(self) -> None:
        points = _points()
        self.assertGreaterEqual(len(points), 20)
        for label, test_id in points:
            with self.subTest(punto=label):
                module, cls, method = test_id.split(".")
                source = (ROOT / "tests" / f"{module}.py").read_text(encoding="utf-8")
                self.assertRegex(source, rf"class {cls}\b")
                self.assertRegex(source, rf"def {method}\(")

    def test_covers_the_tuesday_safety_points(self) -> None:
        labels = " ".join(label for label, _ in _points())
        for must in ("PARADA", "Pérdida de enlace", "REANUDAR", "Obstáculo", "Atasco", "Referencia de suelo", "API"):
            self.assertIn(must, labels)

    @unittest.skipUnless(shutil.which("sh"), "necesita sh")
    def test_syntax(self) -> None:
        subprocess.run(["sh", "-n", str(SCRIPT)], check=True)

    @unittest.skipIf(os.name != "posix" or not shutil.which("timeout"), "necesita sh y timeout en POSIX")
    def test_expands_tilde_from_session_file_without_sourcing_it(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "scripts").mkdir()
            (root / "datos").mkdir()
            script = root / "scripts" / SCRIPT.name
            shutil.copyfile(SCRIPT, script)
            python = root / "python de prueba"
            python.write_text("#!/bin/sh\necho prueba\n", encoding="utf-8")
            python.chmod(0o700)
            home = os.environ.get("HOME") or str(Path.home())
            python_from_home = os.path.relpath(python, home)
            (root / "datos" / "sesion.env").write_text(
                f'UAX_PYTHON="~/{python_from_home}"\n$(touch no-ejecutar)\n', encoding="utf-8")
            proc = subprocess.run(["sh", str(script)], env=dict(os.environ, UAX_PYTHON=""),
                                  capture_output=True, text=True, timeout=30)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn(f"{len(_points())} de {len(_points())} puntos PASAN", proc.stdout)
            self.assertFalse((root / "no-ejecutar").exists())


if __name__ == "__main__":
    unittest.main()
