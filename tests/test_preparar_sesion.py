"""Pruebas de preparar_sesion.sh: la URL del panel con ?clave= solo va a una terminal."""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SH = shutil.which("sh")
POSIX = os.name == "posix" and SH is not None

ENV_FALSO = dict(
    GIT_CMD="false", TIMEDATECTL_CMD="no-existe-1", PINCTRL_CMD="no-existe-2",
    VCGENCMD_CMD="no-existe-3", QRENCODE_CMD="no-existe-4", HOSTNAME_CMD="echo 10.0.0.9",
    SYSTEMCTL_CMD="false")


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class UrlPanelTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="prep")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.repo = self.tmp / "repo"
        for sub in ("scripts", "datos"):
            (self.repo / sub).mkdir(parents=True)
        shutil.copy(ROOT / "scripts" / "preparar_sesion.sh", self.repo / "scripts")
        shutil.copy(ROOT / "sesion.env.example", self.repo)
        (self.repo / "datos" / "sesion.env").write_text("UAX_PANEL_TOKEN=tokSecreto123\n", encoding="utf-8")
        self.env = {**os.environ, **ENV_FALSO,
                    "SENSORS_SH": str(self.tmp / "no.sh"), "RUN_DIR": str(self.tmp / "run"),
                    "VENV_PY": str(self.tmp / "nopy"), "MODEL_FILE": str(self.tmp / "nomodel"),
                    "EXTERNAL_SH": str(self.tmp / "no.sh"), "CALIBRACION_JSON": str(self.tmp / "no.json")}
        self.cmd = [SH, str(self.repo / "scripts" / "preparar_sesion.sh")]

    def test_sin_terminal_no_imprime_el_token(self):
        res = subprocess.run(self.cmd, input="", capture_output=True, text=True, env=self.env,
                             cwd=self.tmp, timeout=60)
        self.assertIn("http://10.0.0.9:8080/", res.stdout)
        self.assertNotIn("tokSecreto123", res.stdout + res.stderr)
        self.assertNotIn("8080/?clave=", res.stdout)
        self.assertIn("no es una terminal", res.stdout)

    def test_con_terminal_imprime_la_url_con_clave(self):
        import pty
        maestro, esclavo = pty.openpty()
        try:
            proc = subprocess.Popen(self.cmd, stdin=subprocess.DEVNULL, stdout=esclavo,
                                    stderr=subprocess.DEVNULL, env=self.env, cwd=self.tmp)
            os.close(esclavo)
            esclavo = None
            trozos = []
            while True:
                try:
                    dato = os.read(maestro, 4096)
                except OSError:
                    break
                if not dato:
                    break
                trozos.append(dato)
            proc.wait(timeout=60)
        finally:
            if esclavo is not None:
                os.close(esclavo)
            os.close(maestro)
        salida = b"".join(trozos).decode("utf-8", "replace")
        self.assertIn("http://10.0.0.9:8080/?clave=tokSecreto123", salida)


if __name__ == "__main__":
    unittest.main()
