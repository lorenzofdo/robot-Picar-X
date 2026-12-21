"""Pruebas de arranque_h4.sh, url_fija.sh, install_services.sh --arranque-h4 y uax-h4.service (POSIX)."""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ARRANQUE = ROOT / "scripts" / "arranque_h4.sh"
URL_FIJA = ROOT / "scripts" / "url_fija.sh"
INSTALL = ROOT / "scripts" / "install_services.sh"
UNIT = ROOT / "deploy" / "systemd" / "uax-h4.service"
POSIX = os.name == "posix" and shutil.which("sh") is not None
SECRET = "TOKEN-SECRETO-123"
API_KEY = "CLAVE-API-XYZ"

SESION = f"""UAX_PANEL_TOKEN={SECRET}
UAX_PYTHON=/home/admin/uax-venv/bin/python
SERVO_ARGS="--servo-direccion P2 --servo-verificado"
BOTON_ARGS=--boton-usr
PUERTO_PANEL=8081
CAMARA_ARGS="--camara-suelo --pan-pin P0 --tilt-pin P2 --camara-verificada"
UAX_API_PROVIDER=openai
UAX_API_MODEL=m
UAX_API_KEY={API_KEY}
"""


class StaticTests(unittest.TestCase):
    def test_unit_is_lf_conflicts_and_hardened_like_mision(self):
        raw = UNIT.read_bytes()
        self.assertNotIn(b"\r", raw)
        text = raw.decode("utf-8")
        for directive in ("Conflicts=uax-mision.service", "After=uax-supervisor.service",
                          "Wants=uax-supervisor.service", "Restart=on-success", "RestartSec=",
                          "WatchdogSec=1s", "Type=notify", "NoNewPrivileges=yes",
                          "--disparar-si-anomalo CONTROL_EXIT"):
            self.assertIn(directive, text)
        self.assertNotIn("\n[Install]\nWantedBy=multi-user.target\nEnableDefault", text)
        mision = (ROOT / "deploy" / "systemd" / "uax-mision.service").read_text(encoding="utf-8")
        self.assertIn("Conflicts=uax-h4.service", mision)

    def test_syntax_of_all_scripts(self):
        if not POSIX:
            self.skipTest("requiere sh")
        for script in (ARRANQUE, URL_FIJA, INSTALL):
            result = subprocess.run(["sh", "-n", str(script)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class ArranqueTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="uax h4 ")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.sesion = self.tmp / "sesion.env"
        self.sesion.write_text(SESION)
        self.calib = self.tmp / "calibracion_grises.json"
        self.calib.write_text("{}")
        self.ref = self.tmp / "ref"
        self.ensayos = self.tmp / "ensayos"
        self.mission = self.tmp / "mission.sh"
        self.argout = self.tmp / "args.txt"
        self.mission.write_text(
            '#!/bin/sh\nprintf "%s\\n" "$@" > "$ARGOUT"\n'
            'echo "token=${UAX_PANEL_TOKEN:-} key=${UAX_API_KEY:-}" > "$ARGOUT.env"\n'
            'echo "${UAX_PYTHON:-}" > "$ARGOUT.python"\n')

    def run_h4(self, *args, extra_env=None):
        env = os.environ.copy()
        for name in ("UAX_PANEL_TOKEN", "UAX_API_KEY"):
            env.pop(name, None)
        env.update({"SESION_ENV": str(self.sesion), "MISSION_SH": str(self.mission),
                    "CALIBRACION_JSON": str(self.calib), "REFERENCIA_DIR": str(self.ref),
                    "ENSAYOS_DIR": str(self.ensayos), "ARGOUT": str(self.argout)})
        env.update(extra_env or {})
        return subprocess.run(["sh", str(ARRANQUE), *args], env=env, capture_output=True,
                              text=True, timeout=30, cwd=self.tmp)

    def test_uax_python_con_virgulilla_se_expande(self):
        self.sesion.write_text(SESION.replace("UAX_PYTHON=/home/admin/uax-venv/bin/python",
                                              "UAX_PYTHON=~/uax-venv/bin/python"))
        result = self.run_h4("--confirmo", extra_env={"HOME": "/home/prueba"})
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((self.tmp / "args.txt.python").read_text().strip(), "/home/prueba/uax-venv/bin/python")

    def test_bahia_de_sesion_env_llega_al_comando(self):
        self.sesion.write_text(SESION + "BAHIA_MODO=cruce\nBAHIA_CONFIRMACION_S=0.1\n")
        result = self.run_h4("--simular")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--bahia-modo cruce --bahia-confirmacion-s 0.1", result.stdout)

    def test_bahia_invalida_aborta(self):
        self.sesion.write_text(SESION + "BAHIA_MODO=banda\n")
        self.assertEqual(self.run_h4("--simular").returncode, 2)

    def test_sin_bahia_no_se_pasa_nada(self):
        result = self.run_h4("--simular")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("--bahia", result.stdout)

    def test_requires_confirmation(self):
        self.assertEqual(self.run_h4().returncode, 2)

    def test_builds_line_mode_command_without_printing_secrets(self):
        result = self.run_h4("--simular")
        self.assertEqual(result.returncode, 0, result.stderr)
        out = result.stdout
        for part in ("--ultrasonido D2:D3", "--modo linea", "--grises A0,A1,A2", "--servo-verificado",
                     "--boton-usr", "--camara-suelo --pan-pin P0 --tilt-pin P2", "--api-externa",
                     "--panel-puerto 8081", "--cableado-verificado", "--zona-despejada-confirmada",
                     "--interruptor-hat-accesible", "--avance-fisico-supervisado", "--exigir-estacion",
                     "--modelo-dir models/actual"):
            self.assertIn(part, out)
        self.assertNotIn("--modo esperar", out)
        self.assertNotIn("--referencia-suelo", out)
        for text in (result.stdout, result.stderr):
            self.assertNotIn(SECRET, text)
            self.assertNotIn(API_KEY, text)
        self.assertFalse(self.ensayos.exists())

    def test_reference_added_when_present_and_api_omitted_without_provider(self):
        self.ref.mkdir()
        (self.ref / "referencia.json").write_text("{}")
        self.sesion.write_text(SESION.replace("UAX_API_PROVIDER=openai\n", ""))
        out = self.run_h4("--simular").stdout
        self.assertIn(f"--referencia-suelo {self.ref}", out)
        self.assertNotIn("--api-externa", out)

    def test_requires_servo_verificado(self):
        self.sesion.write_text(SESION.replace(" --servo-verificado", ""))
        result = self.run_h4("--confirmo")
        self.assertEqual(result.returncode, 1)
        self.assertIn("--servo-verificado", result.stderr)
        self.assertFalse(self.argout.exists())

    def test_requires_calibration_and_token(self):
        self.calib.unlink()
        self.assertEqual(self.run_h4("--confirmo").returncode, 1)
        self.calib.write_text("{}")
        self.sesion.write_text(SESION.replace(f"UAX_PANEL_TOKEN={SECRET}\n", ""))
        self.assertEqual(self.run_h4("--confirmo").returncode, 1)

    def test_launches_mission_logs_and_exports_secrets_only_to_it(self):
        result = self.run_h4("--confirmo")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--modo\nlinea", self.argout.read_text())
        self.assertEqual((self.argout.parent / "args.txt.env").read_text().strip(),
                         f"token={SECRET} key={API_KEY}")
        logs = list(self.ensayos.glob("ensayo_h4auto_*.log"))
        self.assertEqual(len(logs), 1)
        content = logs[0].read_text()
        self.assertIn("esperando INICIO", content)
        self.assertNotIn(SECRET, content)
        self.assertNotIn(API_KEY, content)
        self.assertEqual(oct(logs[0].stat().st_mode & 0o777), "0o600")


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class UrlFijaTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="uax url ")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.sesion = self.tmp / "sesion.env"
        self.sesion.write_text(SESION)
        self.calls = self.tmp / "calls.txt"
        self.calls.write_text("")
        for name, body in (
            ("hostnamectl", '#!/bin/sh\necho "hostnamectl $*" >> "$FAKE_CALLS"\n'),
            ("systemctl", '#!/bin/sh\necho "systemctl $*" >> "$FAKE_CALLS"\nexit "${FAKE_AVAHI_RC:-0}"\n'),
            ("hostname", "#!/bin/sh\necho uax-robot\n"),
            ("qrencode", '#!/bin/sh\necho "qr $*" >> "$FAKE_CALLS"\n'),
        ):
            path = self.tmp / name
            path.write_text(body)
            path.chmod(0o755)

    def run_url(self, *args, tty=False, **extra):
        env = os.environ.copy()
        env.update({"SESION_ENV": str(self.sesion), "FAKE_CALLS": str(self.calls), "SUDO": "",
                    "HOSTNAMECTL": str(self.tmp / "hostnamectl"), "SYSTEMCTL": str(self.tmp / "systemctl"),
                    "HOSTNAME_CMD": str(self.tmp / "hostname"), "QRENCODE_CMD": str(self.tmp / "qrencode")})
        if tty:
            env["URL_FIJA_FORZAR_TERMINAL"] = "1"
        env.update(extra)
        return subprocess.run(["sh", str(URL_FIJA), *args], env=env, capture_output=True,
                              text=True, timeout=30)

    def test_requires_confirmation(self):
        self.assertEqual(self.run_url().returncode, 2)

    def test_without_terminal_never_prints_token(self):
        result = self.run_url("--confirmo")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn(SECRET, result.stdout + result.stderr)
        self.assertIn("http://uax-robot.local:8081/", result.stdout)
        self.assertNotIn("qr ", self.calls.read_text())

    def test_terminal_shows_url_and_qr(self):
        result = self.run_url("--confirmo", tty=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(f"http://uax-robot.local:8081/?clave={SECRET}", result.stdout)
        self.assertIn("qr -t ANSIUTF8", self.calls.read_text())

    def test_sets_hostname_only_when_asked_and_validates(self):
        self.run_url("--confirmo")
        self.assertNotIn("hostnamectl", self.calls.read_text())
        for bad in ("Mal Nombre", "-x", "a;b", "x-"):
            self.assertEqual(self.run_url("--confirmo", "--hostname", bad).returncode, 2, bad)
        result = self.run_url("--confirmo", "--hostname", "uax-robot")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("hostnamectl set-hostname uax-robot", self.calls.read_text())

    def test_warns_when_avahi_inactive(self):
        result = self.run_url("--confirmo", FAKE_AVAHI_RC="3")
        self.assertIn("avahi-daemon NO está activo", result.stderr)
        self.assertNotIn("enable --now avahi-daemon\n", self.calls.read_text())


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class InstallH4Tests(unittest.TestCase):
    def run_install(self, *args):
        with tempfile.TemporaryDirectory(prefix="uax inst ") as tmp:
            env = os.environ.copy()
            env.pop("SUDO_USER", None)
            env["DEFAULTS_FILE"] = str(Path(tmp) / "defaults")
            return subprocess.run(["sh", str(INSTALL), "--simular", "--grupo", "robots", *args],
                                  env=env, capture_output=True, text=True, timeout=30)

    def test_default_install_does_not_include_h4(self):
        result = self.run_install()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("uax-h4", result.stdout)

    def test_h4_installed_but_not_enabled_by_default(self):
        result = self.run_install("--arranque-h4")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("uax-h4.service", result.stdout)
        self.assertNotIn(" enable ", result.stdout)
        self.assertIn("NO habilitado", result.stdout)

    def test_h4_enable_needs_explicit_flag_and_disables_mision(self):
        result = self.run_install("--arranque-h4", "--habilitar-h4")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("enable uax-h4.service", result.stdout)
        self.assertIn("disable uax-mision.service", result.stdout)
        self.assertNotIn("enable uax-mcu-hold", result.stdout)
        self.assertEqual(self.run_install("--habilitar-h4").returncode, 2)


if __name__ == "__main__":
    unittest.main()
