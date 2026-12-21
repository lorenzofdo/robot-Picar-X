"""Pruebas de recoger_evidencias.sh con PATH reducido (solo POSIX)."""

import os
import shutil
import subprocess
import tarfile
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "recoger_evidencias.sh"
SH = shutil.which("sh")
POSIX = os.name == "posix" and SH is not None
TOOLS = ("date", "mkdir", "cat", "tr", "head", "rm", "ls", "find", "grep",
         "mktemp", "tar", "gzip", "du", "cut", "wc", "dirname", "uname", "df", "sed")


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class RecogerEvidenciasTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="evid ")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.bin = self.tmp / "bin"
        self.bin.mkdir()
        for tool in TOOLS:
            real = shutil.which(tool)
            if real:
                (self.bin / tool).symlink_to(real)
        self.repo = self.tmp / "repo"
        (self.repo / "scripts").mkdir(parents=True)
        shutil.copy(SCRIPT, self.repo / "scripts" / SCRIPT.name)
        self.salida = self.tmp / "salida"

    def run_script(self, *args):
        env = {"PATH": str(self.bin), "TMPDIR": str(self.tmp)}
        return subprocess.run(
            [SH, str(self.repo / "scripts" / SCRIPT.name), *args],
            capture_output=True, text=True, env=env, cwd=self.tmp,
        )

    def test_sistema_crea_resumen_aunque_falten_comandos(self):
        res = self.run_script("sistema", "--salida", str(self.salida))
        self.assertEqual(res.returncode, 0, res.stderr)
        carpetas = list(self.salida.glob("*-sistema"))
        self.assertEqual(len(carpetas), 1)
        resumen = (carpetas[0] / "RESUMEN.txt").read_text()
        self.assertIn("FALLO", resumen)  # git, free, ip... no están en el PATH
        self.assertIn("OMITIDO", resumen)  # vcgencmd, pinctrl...
        uname = (carpetas[0] / "uname.txt").read_text()
        self.assertEqual(uname.splitlines()[0], "$ uname -a")

    def test_empaquetar_excluye_tflite_y_secretos(self):
        (self.repo / "datos").mkdir()
        (self.repo / "datos" / "incidencias.jsonl").write_text("{}\n")
        (self.repo / "datos" / "secreto.txt").write_text("UAX_API_KEY=abc\n")
        (self.repo / "datos" / "modelo.tflite").write_bytes(b"x")
        (self.repo / "mediciones_1.csv").write_text("a,b\n")
        (self.repo / "calibracion_grises.json").write_text("{}")
        (self.repo / "capturas" / "mision").mkdir(parents=True)
        (self.repo / "capturas" / "mision" / "f.jpg").write_bytes(b"\xff\xd8")
        previa = self.salida / "20260101-000000-sistema"
        previa.mkdir(parents=True)
        (previa / "RESUMEN.txt").write_text("OK\n")
        res = self.run_script("empaquetar", "--salida", str(self.salida),
                              "--nombre", "prueba")
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("AVISO", res.stderr)
        self.assertIn("scp admin@raspberrypi.local:", res.stdout)
        paquetes = list(self.salida.glob("prueba-*.tar.gz"))
        self.assertEqual(len(paquetes), 1)
        with tarfile.open(paquetes[0]) as tar:
            nombres = tar.getnames()
            texto = tar.extractfile("datos/secreto.txt").read().decode()
        self.assertIn("datos/incidencias.jsonl", nombres)
        self.assertIn("mediciones_1.csv", nombres)
        self.assertIn("calibracion_grises.json", nombres)
        self.assertIn("capturas/mision/f.jpg", nombres)
        self.assertTrue(any(n.endswith("20260101-000000-sistema/RESUMEN.txt")
                            for n in nombres))
        self.assertFalse(any(n.endswith(".tflite") for n in nombres))
        # El log con clave se incluye censurado, no se pierde ni se filtra.
        self.assertIn("datos/secreto.txt", nombres)
        self.assertIn("UAX_API_KEY=CENSURADO", texto)
        self.assertNotIn("abc", texto)

    def _empaquetar(self):
        res = self.run_script("empaquetar", "--salida", str(self.salida),
                              "--nombre", "prueba")
        paquetes = list(self.salida.glob("prueba-*.tar.gz"))
        nombres = []
        if paquetes:
            with tarfile.open(paquetes[0]) as tar:
                nombres = tar.getnames()
        return res, nombres

    def test_empaquetar_excluye_sesion_env_env_y_usuarios_aunque_no_tengan_claves(self):
        datos = self.repo / "datos"
        datos.mkdir()
        (datos / "incidencias.jsonl").write_text("{}\n")
        (datos / "sesion.env").write_text("BOTON_ARGS=x\n")
        (datos / "otro.env").write_text("A=1\n")
        (datos / "app_usuarios.json").write_text('{"ana": "abc"}')
        res, nombres = self._empaquetar()
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("datos/incidencias.jsonl", nombres)
        for prohibido in ("sesion.env", "otro.env", "app_usuarios.json"):
            self.assertFalse(any(n.endswith(prohibido) for n in nombres), prohibido)

    def test_empaquetar_excluye_valores_literales_del_token_y_la_clave(self):
        datos = self.repo / "datos"
        datos.mkdir()
        (datos / "sesion.env").write_text(
            'UAX_PANEL_TOKEN="tokenpanel123456"\nUAX_API_KEY=claveapi98765432\n')
        (datos / "ok.txt").write_text("nada\n")
        (datos / "log_panel.txt").write_text("abrí con tokenpanel123456 en el móvil\n")
        (datos / "log_api.txt").write_text("Authorization: claveapi98765432\n")
        res, nombres = self._empaquetar()
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("datos/ok.txt", nombres)
        self.assertNotIn("datos/log_panel.txt", nombres)
        self.assertNotIn("datos/log_api.txt", nombres)
        self.assertNotIn("tokenpanel123456", res.stderr + res.stdout)

    def test_empaquetar_token_corto_no_excluye_todo(self):
        datos = self.repo / "datos"
        datos.mkdir()
        (datos / "sesion.env").write_text("UAX_PANEL_TOKEN=\nUAX_API_KEY=k\n")
        (datos / "ok.txt").write_text("k k k\n")
        res, nombres = self._empaquetar()
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("datos/ok.txt", nombres)

    def test_empaquetar_excluye_claves_de_google_y_openai(self):
        datos = self.repo / "datos"
        datos.mkdir()
        (datos / "ok.txt").write_text("sk-corto AIzacorto\n")
        (datos / "google.txt").write_text("key=AIza" + "B" * 30 + "\n")
        (datos / "openai.txt").write_text("sk-" + "a1" * 15 + "\n")
        res, nombres = self._empaquetar()
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("datos/ok.txt", nombres)
        self.assertNotIn("datos/google.txt", nombres)
        self.assertNotIn("datos/openai.txt", nombres)

    def test_empaquetar_vacio_conserva_codigo_1_y_borra_la_lista(self):
        res, _ = self._empaquetar()
        self.assertEqual(res.returncode, 1, res.stderr)
        self.assertEqual(list(self.tmp.glob("evidencias.*")), [])

    def test_modo_desconocido_falla(self):
        res = self.run_script("volar")
        self.assertEqual(res.returncode, 2)

    def test_ayuda(self):
        res = self.run_script("--help")
        self.assertEqual(res.returncode, 0)
        self.assertIn("empaquetar", res.stdout)


if __name__ == "__main__":
    unittest.main()
