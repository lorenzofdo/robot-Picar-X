"""Casos del 14-dic (agente C): TERMINAR en el panel, avisos de API y hora, disco, uax-h4 y evidencias."""

import json
import os
import re
import shutil
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

from robotica import control_bus
from robotica.control_bus import ControlBus
from robotica.stop_arbiter import StopArbiter
from robotica.web_panel import build_panel
from robotica.web_panel_page import PAGE_HTML

from test_web_panel_h4plus import TOKEN, FakeCommandBus, _Base

ROOT = Path(__file__).resolve().parents[1]
SH = shutil.which("sh")
POSIX = os.name == "posix" and SH is not None
NODE = shutil.which("node")


def _script() -> str:
    match = re.search(r"<script>(.*?)</script>", PAGE_HTML, re.S)
    assert match is not None
    return match.group(1)


def _js_function(script: str, name: str) -> str:
    start = script.index("\nfunction " + name + "(") + 1
    first_line = script[start:script.index("\n", start)]
    if first_line.count("{") == first_line.count("}"):
        return first_line
    return script[start:script.index("\n}\n", start) + 2]


def _js_var(script: str, name: str) -> str:
    start = script.index("\nvar " + name) + 1
    end = script.index(";\n", start) + 1
    return script[start:end]


def ejecutable(ruta: Path, texto: str) -> Path:
    ruta.write_text("#!/bin/sh\n" + texto, encoding="utf-8", newline="\n")
    ruta.chmod(ruta.stat().st_mode | stat.S_IXUSR)
    return ruta


def df_falso(carpeta: Path, libre_kib: int) -> Path:
    return ejecutable(carpeta / f"df_{libre_kib}",
                      "echo 'Filesystem 1024-blocks Used Available Capacity Mounted on'\n"
                      f"echo '/dev/falso 9999999 1 {libre_kib} 1% /'\n")


# ------------------------------------------------------------------ panel: ruta /api/terminar
class TerminarRouteTests(_Base):
    def test_terminar_reaches_bus_as_terminar_command(self) -> None:
        status, data, _ = self.request("POST", "/api/terminar", body={"id": "terminar-1"}, client="m1")
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(data), {"accepted": True, "reason": "COMMAND_QUEUED"})
        self.assertEqual(self.bus.commands, [("TERMINAR", "terminar-1")])

    def test_terminar_needs_token(self) -> None:
        for token in (None, "mala"):
            self.assertEqual(self.request("POST", "/api/terminar", body={"id": "a"}, token=token)[0], 403)
        self.assertEqual(self.bus.commands, [])

    def test_only_the_controller_may_finish(self) -> None:
        self.assertEqual(self.request("POST", "/api/inicio", body={"id": "i1"}, client="dueno")[0], 200)
        status, data, _ = self.request("POST", "/api/terminar", body={"id": "t1"}, client="otro")
        self.assertEqual(status, 400)
        self.assertEqual(json.loads(data)["reason"], "OTHER_CONTROLLER")
        self.assertEqual(self.request("POST", "/api/terminar", body={"id": "t2"}, client="dueno")[0], 200)
        self.assertEqual(self.bus.commands, [("TERMINAR", "t2")])

    def test_get_is_405_and_bad_body_rejected(self) -> None:
        self.assertEqual(self.request("GET", "/api/terminar")[0], 405)
        self.assertEqual(self.request("POST", "/api/terminar", raw=b"no json")[0], 400)
        self.assertEqual(self.bus.commands, [])


@unittest.skipUnless("TERMINAR" in control_bus.COMMAND_KINDS, "control_bus aún sin TERMINAR (agente A)")
class TerminarRealBusTests(_Base):
    bus_factory = staticmethod(lambda: ControlBus(arbiter=StopArbiter()))

    def test_real_bus_queues_terminar(self) -> None:
        status, data, _ = self.request("POST", "/api/terminar", body={"id": "terminar-real"}, client="m1")
        self.assertEqual(status, 200, data)
        self.assertTrue(json.loads(data)["accepted"])


class TerminarPanelUnitTests(unittest.TestCase):
    def test_route_is_command_with_control(self) -> None:
        from robotica import web_panel
        self.assertEqual(web_panel._COMMAND_ROUTES["/api/terminar"], ("TERMINAR", True))
        self.assertIn("/api/terminar", web_panel._POST_ROUTES)

    def test_panel_can_be_built_with_fake_bus(self) -> None:
        server = build_panel(FakeCommandBus(), host="127.0.0.1", port=0, token=TOKEN)
        server.start()
        server.stop()


# ------------------------------------------------------------------ panel: página
class PaginaCasosTests(unittest.TestCase):
    def test_terminar_button_hidden_by_default_and_gated_by_can_finish(self) -> None:
        self.assertRegex(PAGE_HTML, r'<button id="terminar" type="button" hidden>')
        self.assertIn('s.can_finish !== true', PAGE_HTML)
        self.assertIn('"/api/terminar", "FIN DE PRUEBA"', PAGE_HTML)
        terminar_click = PAGE_HTML[PAGE_HTML.index('$("terminar").addEventListener'):]
        # Confirmación de dos toques (no bloquea los latidos como window.confirm) antes de enviar.
        self.assertLess(terminar_click.index("confirmTap"), terminar_click.index("/api/terminar"))
        self.assertNotIn("window.confirm", PAGE_HTML)

    def test_rejection_texts_present(self) -> None:
        for reason in ("MISSION_NOT_FINISHED", "MISSION_ENDED", "NO_LINE_UNDER_ROBOT"):
            self.assertIn(reason + ":", PAGE_HTML)

    def test_warning_elements_and_no_html_injection(self) -> None:
        self.assertRegex(PAGE_HTML, r'id="api_previa"[^>]*\bhidden\b')
        self.assertRegex(PAGE_HTML, r'id="reloj_aviso"[^>]*\bhidden\b')
        self.assertNotIn("innerHTML", PAGE_HTML)
        self.assertNotIn("insertAdjacentHTML", PAGE_HTML)

    @unittest.skipUnless(NODE, "node no disponible")
    def test_script_passes_node_check(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "panel.js"
            target.write_text(_script(), encoding="utf-8")
            res = subprocess.run([NODE, "--check", str(target)], capture_output=True, text=True, timeout=30)
        self.assertEqual(res.returncode, 0, res.stderr)


HARNESS = r"""
"use strict";
var els = {};
function $(id) { return els[id] || (els[id] = { hidden: false, disabled: false, textContent: "", className: "" }); }
var document = { hidden: false };
__FUNCS__
var out = {};
renderPreflight({ sello: { api_preflight: { ok: false, reason: "CUOTA_AGOTADA", at: "x" } } });
out.pfBad = [$("api_previa").hidden, $("api_previa").textContent];
renderPreflight({ sello: { api_preflight: { ok: true, reason: "OK" } } });
out.pfOk = $("api_previa").hidden;
renderPreflight({});
out.pfNone = $("api_previa").hidden;
renderClock({ server_time: new Date(Date.now() + 120000).toISOString(), sello: { reloj: { ntp_sincronizado: false } } });
out.clkBad = [$("reloj_aviso").hidden, $("reloj_aviso").textContent];
renderClock({ server_time: new Date(Date.now() - 10000).toISOString() });
out.clkOk = $("reloj_aviso").hidden;
renderClock({});
out.clkNone = $("reloj_aviso").hidden;
renderButtons({ can_finish: true, progress: { phase: "FIN" } });
out.btnOn = [$("terminar").hidden, $("terminar").disabled];
renderButtons({ progress: { phase: "EN_RUTA" } });
out.btnOff = [$("terminar").hidden, $("terminar").disabled];
rememberIntent("terminar-1", "TERMINAR");
rememberIntent("s1", "INICIO");
watchRejections({ events: [{ t: "", event: "COMMAND_REJECTED:terminar-1:MISSION_NOT_FINISHED" }] });
out.rejTerm = $("msg").textContent;
watchRejections({ events: [{ t: "", event: "START_REJECTED:s1:MISSION_ENDED" }] });
out.rejEnd = $("msg").textContent;
watchRejections({ events: [{ t: "", event: "START_REJECTED:ajeno:NO_LINE_UNDER_ROBOT" }] });
out.rejForeign = $("msg").textContent;
rememberIntent("s2", "INICIO");
watchRejections({ events: [{ t: "", event: "START_REJECTED:s2:NO_LINE_UNDER_ROBOT" }] });
out.rejLine = $("msg").textContent;
console.log(JSON.stringify(out));
"""


@unittest.skipUnless(NODE, "node no disponible")
class PaginaCasosNodeTests(unittest.TestCase):
    """Ejecuta en node las funciones nuevas con un DOM mínimo falso."""

    @classmethod
    def setUpClass(cls) -> None:
        script = _script()
        parts = [_js_function(script, n) for n in (
            "put", "show", "obj", "arr", "renderPreflight", "renderClock", "renderButtons",
            "rememberIntent", "watchRejections", "rejectText")]
        parts += [_js_var(script, n) for n in (
            "PREFLIGHT_HELP", "CLOCK_LIMIT_S", "myIntents", "CMD_HELP", "REJECT_HELP")]
        parts.append("var manualPaused = false, stoppedNow = false, runningNow = false;")
        parts.append("function setLabel(b, main) { b.textContent = main; }")  # rótulo de botón (sin DOM real)
        code = HARNESS.replace("__FUNCS__", "\n".join(parts))
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "harness.js"
            target.write_text(code, encoding="utf-8")
            res = subprocess.run([NODE, str(target)], capture_output=True, text=True, encoding="utf-8", timeout=30)
        if res.returncode != 0:
            raise AssertionError(res.stderr)
        cls.out = json.loads(res.stdout)

    def test_preflight_warning_only_when_ok_is_false(self) -> None:
        hidden, text = self.out["pfBad"]
        self.assertFalse(hidden)
        self.assertIn("CUOTA_AGOTADA", text)
        self.assertTrue(self.out["pfOk"])
        self.assertTrue(self.out["pfNone"])

    def test_clock_warning_above_60_s(self) -> None:
        hidden, text = self.out["clkBad"]
        self.assertFalse(hidden)
        self.assertIn("por delante", text)
        self.assertIn("NTP", text)
        self.assertTrue(self.out["clkOk"])
        self.assertTrue(self.out["clkNone"])

    def test_terminar_visible_only_with_can_finish(self) -> None:
        self.assertEqual(self.out["btnOn"], [False, False])
        self.assertEqual(self.out["btnOff"], [True, True])

    def test_async_rejections_of_own_intents_are_explained(self) -> None:
        self.assertIn("TERMINAR rechazado (MISSION_NOT_FINISHED)", self.out["rejTerm"])
        self.assertIn("PARADA", self.out["rejTerm"])
        self.assertIn("INICIO RECHAZADO (MISSION_ENDED)", self.out["rejEnd"])
        self.assertEqual(self.out["rejForeign"], self.out["rejEnd"])  # id ajeno: no se toca el mensaje
        self.assertIn("INICIO RECHAZADO (NO_LINE_UNDER_ROBOT)", self.out["rejLine"])


# ------------------------------------------------------------------ scripts
class ScriptsSintaxisTests(unittest.TestCase):
    @unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
    def test_sh_n(self) -> None:
        for nombre in ("recoger_evidencias", "ensayo_mision", "preparar_sesion", "arranque_h4"):
            res = subprocess.run([SH, "-n", str(ROOT / "scripts" / f"{nombre}.sh")], capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, (nombre, res.stderr))

    def test_recoger_evidencias_documents_usb_and_journal(self) -> None:
        texto = (ROOT / "scripts" / "recoger_evidencias.sh").read_text(encoding="utf-8")
        for fragmento in ("--salida /media/<usuario>/<USB>", "sync",
                          "journalctl -b -u uax-supervisor -u uax-mcu-hold -u uax-h4 --no-pager",
                          "journalctl --list-boots", "uax-h4.service"):
            self.assertIn(fragmento, texto)


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class EnsayoYArranqueTests(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory(prefix="casosC_")  # sin espacios: los *_CMD inyectables se expanden sin comillas
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.repo = self.tmp / "repo"
        (self.repo / "scripts").mkdir(parents=True)
        for nombre in ("ensayo_mision", "arranque_h4", "preparar_sesion"):
            shutil.copy(ROOT / "scripts" / f"{nombre}.sh", self.repo / "scripts")
        self.fakes = self.tmp / "fakes"
        self.fakes.mkdir()
        self.h4_activo = ejecutable(self.fakes / "sysctl_activo",
                                    'case "$*" in *uax-h4*) echo active ;; *) echo inactive; exit 3 ;; esac\n')
        self.h4_inactivo = ejecutable(self.fakes / "sysctl_inactivo", "echo inactive\nexit 3\n")

    def correr(self, nombre, *args, **env):
        entorno = {**os.environ, **{k: str(v) for k, v in env.items()}}
        return subprocess.run([SH, str(self.repo / "scripts" / f"{nombre}.sh"), *args], input="",
                              capture_output=True, text=True, env=entorno, cwd=self.tmp, timeout=60)

    def test_ensayo_fails_clearly_when_uax_h4_active(self) -> None:
        res = self.correr("ensayo_mision", "--ensayo", "1", "--persona", "Ana",
                          SYSTEMCTL_CMD=self.h4_activo, DF_CMD=df_falso(self.fakes, 10_000_000))
        self.assertEqual(res.returncode, 1, res.stderr)
        self.assertIn("uax-h4 está ACTIVO", res.stderr)
        self.assertIn("sudo systemctl disable --now uax-h4", res.stderr)

    def test_ensayo_disk_full_below_100_mib(self) -> None:
        res = self.correr("ensayo_mision", "--ensayo", "1", "--persona", "Ana",
                          SYSTEMCTL_CMD=self.h4_inactivo, DF_CMD=df_falso(self.fakes, 50 * 1024))
        self.assertEqual(res.returncode, 1, res.stderr)
        self.assertIn("DISK_FULL", res.stderr)
        self.assertIn("50 MiB", res.stderr)

    def test_ensayo_warns_below_300_mib_and_continues(self) -> None:
        res = self.correr("ensayo_mision", "--ensayo", "1", "--persona", "Ana",
                          SYSTEMCTL_CMD=self.h4_inactivo, DF_CMD=df_falso(self.fakes, 200 * 1024))
        self.assertIn("AVISO: quedan solo 200 MiB", res.stderr)
        self.assertNotIn("DISK_FULL", res.stderr)
        self.assertIn("sesion.env", res.stderr)  # sigue hasta la siguiente comprobación

    def test_ensayo_without_df_only_warns(self) -> None:
        res = self.correr("ensayo_mision", "--ensayo", "1", "--persona", "Ana",
                          SYSTEMCTL_CMD=self.h4_inactivo, DF_CMD="no-existe-df")
        self.assertIn("no se pudo comprobar el espacio libre", res.stderr)
        self.assertNotIn("DISK_FULL", res.stderr)

    def _arranque_env(self, libre_kib):
        sesion = self.tmp / "sesion.env"
        sesion.write_text('UAX_PANEL_TOKEN=tok-prueba-123\nSERVO_ARGS="--servo-direccion P2 --servo-verificado"\n',
                          encoding="utf-8")
        (self.repo / "cal.json").write_text("{}", encoding="utf-8")
        return dict(SESION_ENV=sesion, CALIBRACION_JSON="cal.json", DF_CMD=df_falso(self.fakes, libre_kib))

    def test_arranque_h4_disk_full(self) -> None:
        res = self.correr("arranque_h4", "--simular", **self._arranque_env(10 * 1024))
        self.assertEqual(res.returncode, 1, res.stdout + res.stderr)
        self.assertIn("DISK_FULL", res.stderr)
        self.assertNotIn("mission.sh", res.stdout)

    def test_arranque_h4_ok_with_space(self) -> None:
        res = self.correr("arranque_h4", "--simular", **self._arranque_env(10_000_000))
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("--modo linea", res.stdout)
        self.assertNotIn("AVISO: quedan", res.stderr)

    def _preparar(self, systemctl):
        (self.repo / "datos").mkdir(exist_ok=True)
        shutil.copy(ROOT / "sesion.env.example", self.repo)
        (self.repo / "datos" / "sesion.env").write_text("UAX_PANEL_TOKEN=tokSecreto123\n", encoding="utf-8")
        return self.correr(
            "preparar_sesion", GIT_CMD="false", TIMEDATECTL_CMD="no-existe-1", PINCTRL_CMD="no-existe-2",
            VCGENCMD_CMD="no-existe-3", QRENCODE_CMD="no-existe-4", HOSTNAME_CMD="echo 10.0.0.9",
            SYSTEMCTL_CMD=systemctl, SENSORS_SH=self.tmp / "no.sh", RUN_DIR=self.tmp / "run",
            VENV_PY=self.tmp / "nopy", MODEL_FILE=self.tmp / "nomodel", EXTERNAL_SH=self.tmp / "no.sh",
            CALIBRACION_JSON=self.tmp / "no.json")

    def test_preparar_sesion_flags_uax_h4_active(self) -> None:
        res = self._preparar(self.h4_activo)
        self.assertIn("! uax-h4 ACTIVO", res.stdout)  # aviso, no fallo: el arranque automático es opcional
        self.assertIn("sudo systemctl disable --now uax-h4", res.stdout)

    def test_preparar_sesion_ok_line_when_uax_h4_inactive(self) -> None:
        res = self._preparar(self.h4_inactivo)
        self.assertIn("uax-h4 no activo", res.stdout)
        self.assertNotIn("uax-h4 ACTIVO", res.stdout)


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class RecogerEvidenciasJournalTests(unittest.TestCase):
    TOOLS = ("date", "mkdir", "cat", "tr", "head", "rm", "ls", "find", "grep",
             "mktemp", "tar", "gzip", "du", "cut", "wc", "dirname", "uname", "df", "sed")

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory(prefix="evidC ")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.bin = self.tmp / "bin"
        self.bin.mkdir()
        for tool in self.TOOLS:
            real = shutil.which(tool)
            if real:
                (self.bin / tool).symlink_to(real)
        self.llamadas = self.tmp / "llamadas.txt"
        ejecutable(self.bin / "journalctl", f'echo "journalctl $*" >> "{self.llamadas}"\necho "linea de journal"\n')
        ejecutable(self.bin / "systemctl", f'echo "systemctl $*" >> "{self.llamadas}"\necho active\n')
        self.repo = self.tmp / "repo"
        (self.repo / "scripts").mkdir(parents=True)
        shutil.copy(ROOT / "scripts" / "recoger_evidencias.sh", self.repo / "scripts")
        self.salida = self.tmp / "salida"

    def correr(self, *args):
        return subprocess.run([SH, str(self.repo / "scripts" / "recoger_evidencias.sh"), *args],
                              capture_output=True, text=True, cwd=self.tmp, timeout=60,
                              env={"PATH": str(self.bin), "TMPDIR": str(self.tmp)})

    def test_sistema_saves_journal_boots_and_uax_h4_state(self) -> None:
        res = self.correr("sistema", "--salida", str(self.salida))
        self.assertEqual(res.returncode, 0, res.stderr)
        carpeta = next(self.salida.glob("*-sistema"))
        self.assertTrue(carpeta.joinpath("journal-servicios.txt").read_text().startswith(
            "$ journalctl -b -u uax-supervisor -u uax-mcu-hold -u uax-h4 --no-pager"))
        self.assertIn("--list-boots", carpeta.joinpath("journal-arranques.txt").read_text())
        llamadas = self.llamadas.read_text()
        self.assertIn("systemctl is-active uax-supervisor.service uax-mcu-hold.service uax-h4.service", llamadas)
        self.assertIn("OK     journal-servicios", carpeta.joinpath("RESUMEN.txt").read_text())

    def test_empaquetar_includes_journal_snapshot(self) -> None:
        res = self.correr("empaquetar", "--salida", str(self.salida), "--nombre", "prueba")
        self.assertEqual(res.returncode, 0, res.stderr)
        import tarfile
        paquete = next(self.salida.glob("prueba-*.tar.gz"))
        with tarfile.open(paquete) as tar:
            nombres = tar.getnames()
        self.assertTrue(any(n.endswith("-journal/journal-servicios.txt") for n in nombres), nombres)
        self.assertTrue(any(n.endswith("-journal/journal-arranques.txt") for n in nombres), nombres)
        self.assertNotIn("sync hecho", res.stdout)  # solo en /media o /mnt


if __name__ == "__main__":
    unittest.main()
