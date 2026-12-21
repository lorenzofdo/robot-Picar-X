"""Pruebas de sesion_correcciones.sh con comandos falsos en PATH (solo POSIX)."""

import csv
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "sesion_correcciones.sh"
POSIX = os.name == "posix" and shutil.which("sh") is not None
DIA = "2026-12-10"

FAKES = {
    "git": '''#!/bin/sh
case "$*" in
  *rev-parse*) echo abc123def ;;
  *status*) [ -n "$FAKE_DIRTY" ] && echo " M src/x.py" ;;
  *diff*) echo " 1 file changed" ;;
esac
exit 0
''',
    "pinctrl": '#!/bin/sh\necho "pinctrl $*" >> "$FAKE_CALLS"\necho "5: op dh pn | hi // GPIO5"\necho "23: ip pd | lo"\necho "24: ip pd | lo"\n',
    "systemctl": '#!/bin/sh\ncase "$1" in is-enabled) echo disabled;; is-active) echo ${FAKE_ACTIVE:-inactive}; [ "${FAKE_ACTIVE:-inactive}" = active ];; esac\n',
    "timedatectl": '#!/bin/sh\necho "System clock synchronized: ${FAKE_SYNC:-yes}"\n',
    "sudo": '#!/bin/sh\nexec "$@"\n',
    "vcgencmd": '#!/bin/sh\necho "throttled=0x0"\n',
    "pgrep": '#!/bin/sh\n[ -n "$FAKE_ALIVE" ] && echo 999999\nexit 0\n',
    "journalctl": '#!/bin/sh\necho "journal $*"\n',
}


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class SesionCorreccionesTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="ses ")
        self.addCleanup(tmp.cleanup)
        self.tree = Path(tmp.name) / "repo"
        (self.tree / "scripts").mkdir(parents=True)
        (self.tree / "deploy" / "supervisor").mkdir(parents=True)
        shutil.copy(SCRIPT, self.tree / "scripts" / SCRIPT.name)
        (self.tree / "deploy" / "supervisor" / "a.sh").write_text("echo a\n")
        self.inst = Path(tmp.name) / "inst"
        self.inst.mkdir()
        (self.inst / "a.sh").write_text("echo a\n")
        self.envfile = Path(tmp.name) / "uax-robot"
        self.envfile.write_text("UAX_PANEL_TOKEN=SECRETO123\nRESET_PIN=5\nLOOP_INTERVAL=0.05\n")
        bindir = Path(tmp.name) / "bin"
        bindir.mkdir()
        for name, body in FAKES.items():
            f = bindir / name
            f.write_text(body)
            f.chmod(0o755)
        self.env = dict(os.environ, PATH=f"{bindir}:{os.environ['PATH']}",
                        UAX_INSTALL_DIR=str(self.inst), UAX_ENV_FILE=str(self.envfile),
                        UAX_JOURNAL_DIR=str(Path(tmp.name)), FAKE_CALLS=str(Path(tmp.name) / "c"),
                        FAKE_DIRTY="", FAKE_ALIVE="", FAKE_ACTIVE="active")
        os.environ.pop("FAKE_DIRTY", None)

    def run_sub(self, args, stdin="", **env):
        e = dict(self.env, **env)
        return subprocess.run(["sh", str(self.tree / "scripts" / SCRIPT.name), *args],
                              input=stdin, text=True, capture_output=True, env=e, timeout=60)

    def sis(self, name):
        return (self.tree / "sesiones" / DIA / "sistema" / name).read_text()

    def test_preparar_ok_crea_carpetas_y_no_guarda_token(self):
        r = self.run_sub(["preparar", "--dia", DIA])
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        for d in ("sistema", "banco", "modelo", "panel", "video"):
            self.assertTrue((self.tree / "sesiones" / DIA / d).is_dir())
        self.assertIn("abc123def", self.sis("git_head.txt"))
        self.assertIn("COINCIDEN", self.sis("sha256_supervisor.txt"))
        self.assertNotIn("NO COINCIDEN", self.sis("sha256_supervisor.txt"))
        claves = self.sis("uax_robot_claves.txt")
        self.assertIn("RESET_PIN=5", claves)
        self.assertNotIn("SECRETO123", claves)
        self.assertIn("is-active=active", self.sis("systemd.txt"))
        self.assertIn("ip pd", self.sis("pinctrl.txt"))
        self.assertIn("throttled", self.sis("throttled.txt"))

    def test_preparar_avisa_arbol_sucio_hash_distinto_reset_hold_y_reloj(self):
        (self.inst / "a.sh").write_text("echo distinto\n")
        self.envfile.write_text("RESET_HOLD=1\n")
        r = self.run_sub(["preparar", "--dia", DIA], FAKE_DIRTY="1", FAKE_SYNC="no")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("NO COINCIDEN — no empezar", self.sis("sha256_supervisor.txt"))
        res = self.sis("resumen.txt")
        self.assertIn("MODIFICADO", res)
        self.assertIn("AVISO GRAVE", res)
        self.assertIn("NO sincronizado", res)

    def test_preparar_sin_comandos_anota_no_disponible_sin_abortar(self):
        for n in ("pinctrl", "systemctl", "vcgencmd", "timedatectl"):
            os.remove(Path(self.env["PATH"].split(":")[0]) / n)
        # PATH mínimo: solo los falsos restantes y utilidades básicas del sistema
        r = self.run_sub(["preparar", "--dia", DIA])
        self.assertIn(r.returncode, (0, 1), r.stderr)
        if shutil.which("pinctrl", path=os.environ["PATH"]) is None:
            self.assertIn("no disponible", self.sis("pinctrl.txt"))
            self.assertIn("no disponible", self.sis("throttled.txt"))

    def test_preparar_rechaza_dia_invalido(self):
        self.assertEqual(self.run_sub(["preparar", "--dia", "mañana"]).returncode, 2)
        self.assertEqual(self.run_sub(["preparar"]).returncode, 2)

    def ensayo(self, accion, stdin, **env):
        return self.run_sub(["ensayo", "--dia", DIA, "--id", "E2", "--rep", "1", "--accion", accion], stdin, **env)

    def rows(self):
        with open(self.tree / "sesiones" / DIA / "banco" / "ensayos_banco.csv", newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))

    def test_ensayo_pasa(self):
        r = self.ensayo("kill -9", "\n1,5\nN\nN\nv1.mp4\nsin novedad\n")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        row = self.rows()[0]
        self.assertEqual(row["resultado"], "PASA")
        self.assertEqual(row["sha"], "abc123def")
        self.assertEqual(row["arbol"], "LIMPIO")
        self.assertEqual(row["supervisor"], "activo")
        self.assertEqual(row["proceso_vivo"], "N")
        self.assertIn("23: ip pd", row["gpio_5_23_24"])
        self.assertEqual(row["t_parada_s"], "1.5")

    def test_ensayo_no_pasa_por_umbrales_y_movimiento(self):
        self.ensayo("kill -9", "\n2.5\nN\nN\n\n\n")             # > 2 s
        self.ensayo("BOTON USR", "\n0.8\nN\nN\n\n\n")          # > 0,5 s
        self.ensayo("BOTON USR", "\n0.4\nN\nN\n\n\n")          # pasa
        self.ensayo("kill -9", "\n0.1\nS\nN\n\n\n")            # movimiento
        self.ensayo("kill -9", "\n0.1\nN\nS\n\n\n")            # interruptor
        self.assertEqual([r["resultado"] for r in self.rows()],
                         ["NO PASA", "NO PASA", "PASA", "NO PASA", "NO PASA"])

    def test_ensayo_valida_entradas_y_tree_sucio_y_proceso_vivo(self):
        r = self.ensayo("PARADA", "\n-1\nabc\n0.2\nquizá\nn\ns\n\n\"nota\", con coma\n", FAKE_DIRTY="1", FAKE_ALIVE="1")
        self.assertEqual(r.returncode, 0, r.stderr)
        row = self.rows()[0]
        self.assertEqual(row["arbol"], "MODIFICADO")
        self.assertEqual(row["proceso_vivo"], "S")
        self.assertEqual(row["interruptor_usado"], "S")
        self.assertEqual(row["notas"], '"nota", con coma')
        self.assertEqual(row["resultado"], "NO PASA")

    def test_ensayo_argumentos_invalidos(self):
        self.assertEqual(self.run_sub(["ensayo", "--dia", DIA, "--id", "E9", "--rep", "1", "--accion", "x"]).returncode, 2)
        self.assertEqual(self.run_sub(["ensayo", "--dia", DIA, "--id", "E1", "--rep", "0", "--accion", "x"]).returncode, 2)

    def test_recoger_copia_solo_lo_reciente_y_nunca_secretos(self):
        d = self.tree / "datos"
        for rel in ("ensayos/e1.json", "ensayos/sesion.env", "telemetria/t_panel_intervalos.jsonl",
                    "telemetria/viejo.jsonl", "misiones/m1/informe.html", "misiones/m1/foto.jpg",
                    "misiones/m1/api_key.txt", "incidencias/i.json", "informes_api.jsonl",
                    "ensayos/ensayo_20261130-153000.json", "telemetria/tel_20261130-181000.jsonl",
                    "ensayos/ensayo_20261130-093000.json", "ensayos/modelo.onnx"):
            f = d / rel
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_text("x")
        old = 1_600_000_000
        for rel in ("telemetria/viejo.jsonl", "ensayos/ensayo_20261130-153000.json",
                    "telemetria/tel_20261130-181000.jsonl", "ensayos/ensayo_20261130-093000.json"):
            os.utime(d / rel, (old, old))
        r = self.run_sub(["recoger", "--dia", DIA, "--desde", "2021-01-01T00:00"])
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        base = self.tree / "sesiones" / DIA
        got = {str(p.relative_to(base)) for p in base.rglob("*") if p.is_file()}
        self.assertIn("datos/ensayos/e1.json", got)
        self.assertIn("datos/telemetria/t_panel_intervalos.jsonl", got)
        self.assertIn("datos/misiones/m1/informe.html", got)
        self.assertIn("datos/informes_api.jsonl", got)
        self.assertIn("datos/incidencias/i.json", got)
        self.assertIn("sistema/journal_uax-supervisor.txt", got)
        self.assertNotIn("datos/misiones/m1/foto.jpg", got)
        for malo in ("sesion.env", "api_key.txt", "modelo.onnx"):
            self.assertFalse(any(g.endswith(malo) for g in got), malo)
        self.assertIn("h3_30nov_tarde/datos/ensayos/ensayo_20261130-153000.json", got)
        self.assertIn("h3_30nov_tarde/datos/telemetria/tel_20261130-181000.jsonl", got)
        self.assertFalse(any("093000" in g and "h3_30nov" in g for g in got))
        self.assertNotIn("datos/ensayos/ensayo_20261130-093000.json", got)
        self.assertNotIn("datos/telemetria/viejo.jsonl", got)

    def test_recoger_desde_invalido(self):
        self.assertEqual(self.run_sub(["recoger", "--dia", DIA, "--desde", "ayer"]).returncode, 2)


if __name__ == "__main__":
    unittest.main()
