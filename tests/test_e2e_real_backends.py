"""Misión en MODO REAL (sin ``--simulado``) sobre un ``robot_hat`` y unos comandos externos FALSOS.

El modo simulado se salta los backends reales; aquí se ejercita el camino real completo de
``scripts/mission.sh``: ``RobotHatV4MotionBackend`` (Motor/PWM/Pin), ``RobotHatV4SteeringBackend``
(Servo), ``RobotHatV4ReadOnlyBackend`` (Ultrasonic), batería, ``rpicam-still``, IA local
(``ai_edge_litert`` falso) y ``pinctrl`` (botón USR), con el panel real por HTTP.

Cómo se inyecta el fake (decisión)
----------------------------------
``scripts/mission.sh`` lanza ``$UAX_PYTHON -I -B``: ``-I`` ignora PYTHONPATH y el site de usuario,
pero SÍ respeta un venv. Es el mecanismo de producción (``UAX_PYTHON=~/uax-venv/bin/python``,
venv con ``--system-site-packages``), así que la prueba crea un venv temporal igual, sin pip, y
le añade un ``.pth`` que antepone ``tests/fakes`` a ``sys.path``. Así se prueba el lanzador tal
cual, sin tocar ``mission.sh`` y sin depender de PYTHONPATH (que ni se define).
Si faltan numpy o Pillow, el mismo ``.pth`` añade ``tests/fakes/ia_stubs`` (stubs mínimos)
para que ``vision_model`` pueda cargar el ``ai_edge_litert`` falso.

Los scripts de ``tests/fakes/bin`` y ``scripts/mission.sh`` se copian a un directorio temporal con
finales de línea LF y permisos de ejecución (la copia de trabajo de Windows tiene CRLF y NTFS
no guarda el bit de ejecución). Solo POSIX; se omite con ``E2E_SKIP=1``.

Los eventos (``t`` = CLOCK_MONOTONIC) se leen del JSONL de ``FAKE_ROBOT_HAT_LOG``.
"""

from __future__ import annotations

import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

try:
    from test_e2e_mision import HEARTBEAT_S, TOKEN, PanelClient, free_port
except ImportError:  # ejecutado como paquete (python -m unittest tests.test_e2e_real_backends)
    from tests.test_e2e_mision import HEARTBEAT_S, TOKEN, PanelClient, free_port

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))
FAKES = ROOT / "tests" / "fakes"
POSIX = os.name == "posix"
CASE_TIMEOUT_S = 60.0
LIGHT_SHOT = (640, 480)  # mission_cli.LIGHT_CHECK_RESOLUTION: foto de prueba de luz
STARTUP_TIMEOUT_S = 25.0
STOP_BUDGET_S = 0.5
LINK_LOSS_BUDGET_S = 2.5
FORWARD_PERCENT = 30.0  # --velocidad por defecto 0,30
BOX_ARGS = ["--duracion-s", "20", "--estacion-por-obstaculo", "1"]
LONG_ENV = {"FAKE_BOX_CM": "1000"}  # camino largo y libre: el robot sigue en marcha
LONG_ARGS = ["--duracion-s", "30"]

_shared: dict = {}


def setUpModule() -> None:
    if not POSIX:
        raise unittest.SkipTest("solo POSIX (mission.sh, venv y señales)")
    if os.environ.get("E2E_SKIP") == "1":
        raise unittest.SkipTest("E2E_SKIP=1")
    base = Path(tempfile.mkdtemp(prefix="e2e-real-"))
    _shared["base"] = base
    try:
        _prepare_shared(base)
    except (OSError, subprocess.CalledProcessError) as error:
        shutil.rmtree(base, ignore_errors=True)
        raise unittest.SkipTest(f"no se pudo preparar el venv/los falsos: {error}") from error


def tearDownModule() -> None:
    base = _shared.pop("base", None)
    if base is not None:
        shutil.rmtree(base, ignore_errors=True)


def _copy_lf(source: Path, target: Path, executable: bool) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(source.read_bytes().replace(b"\r\n", b"\n"))
    target.chmod(0o755 if executable else 0o644)


def _prepare_shared(base: Path) -> None:
    bin_dir = base / "bin"
    for script in (FAKES / "bin").iterdir():
        if script.is_file():
            _copy_lf(script, bin_dir / script.name, executable=True)
    project = base / "proj"  # scripts/ en LF y src/ enlazado: mission.sh deduce el proyecto de su ruta
    _copy_lf(ROOT / "scripts" / "mission.sh", project / "scripts" / "mission.sh", executable=False)
    (project / "src").symlink_to(ROOT / "src", target_is_directory=True)
    venv = base / "venv"
    subprocess.run([sys.executable, "-m", "venv", "--system-site-packages", "--without-pip", str(venv)],
                   check=True, capture_output=True, timeout=120)
    site = next((venv / "lib").glob("python*/site-packages"))
    stubs = FAKES / "ia_stubs"
    (site / "fakes-robot.pth").write_text(
        f"import sys; sys.path.insert(0, {str(FAKES)!r})\n"
        "import importlib.util as _u, sys; "
        f"sys.path.insert(0, {str(stubs)!r}) if (_u.find_spec('numpy') is None or _u.find_spec('PIL') is None) else None\n",
        encoding="utf-8")
    model = base / "model"
    model.mkdir()
    (model / "model.tflite").write_bytes(b"MODELO-FALSO-TFLITE")
    from robotica.waste_classes import WASTE_CLASSES  # noqa: PLC0415

    (model / "labels.txt").write_text("\n".join(WASTE_CLASSES) + "\n", encoding="utf-8")
    _shared.update(bin=bin_dir, mission=project / "scripts" / "mission.sh", python=venv / "bin" / "python",
                   model=model)


class FakeRobotCase(unittest.TestCase):
    """Lanza ``sh mission.sh`` en modo real y expone el registro de llamadas del hardware falso."""

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory(prefix="e2e-real-case-")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.proc: subprocess.Popen | None = None
        self.client: PanelClient | None = None
        self._watchdog: threading.Timer | None = None
        self.addCleanup(self._cleanup)
        self.log_path = self.tmp / "fake_calls.jsonl"
        (self.tmp / "run" / "ctl").mkdir(parents=True)  # lo crea root en la Pi

    # ---- ciclo de vida ----------------------------------------------------
    def launch(self, extra: list[str], env_extra: dict | None = None, *, with_model: bool = True) -> PanelClient:
        port = free_port()
        env = {k: v for k, v in os.environ.items() if not k.startswith(("UAX_", "FAKE_")) and k != "PYTHONPATH"}
        env.update({
            "PATH": f"{_shared['bin']}{os.pathsep}{os.environ.get('PATH', '')}",
            "UAX_PYTHON": str(_shared["python"]), "UAX_PANEL_TOKEN": TOKEN, "UAX_RUN_DIR": str(self.tmp / "run"),
            "FAKE_ROBOT_HAT_LOG": str(self.log_path), "PYTHONUNBUFFERED": "1",
        })
        env.update(env_extra or {})
        command = ["sh", str(_shared["mission"]), "--ultrasonido", "D2:D3", "--modo", "esperar",
                   "--cableado-verificado", "--zona-despejada-confirmada", "--interruptor-hat-accesible",
                   "--avance-fisico-supervisado", "--sin-supervisor-autorizado-por", "PRUEBA",
                   "--panel-host", "127.0.0.1", "--panel-puerto", str(port), "--sin-parada-teclado"]
        if with_model:
            command += ["--modelo-dir", str(_shared["model"])]
        command += extra
        self.out_path, self.err_path = self.tmp / "stdout.txt", self.tmp / "stderr.txt"
        self._out, self._err = self.out_path.open("wb"), self.err_path.open("wb")
        self.proc = subprocess.Popen(command, cwd=self.tmp, env=env, stdin=subprocess.DEVNULL,
                                     stdout=self._out, stderr=self._err)
        self._watchdog = threading.Timer(CASE_TIMEOUT_S, self._kill)
        self._watchdog.daemon = True
        self._watchdog.start()
        self.client = PanelClient(port)
        self.wait_for(lambda s: True, "el panel responda", STARTUP_TIMEOUT_S)
        return self.client

    def _kill(self) -> None:
        if self.proc is not None and self.proc.poll() is None:
            self.proc.kill()

    def _cleanup(self) -> None:
        if self._watchdog is not None:
            self._watchdog.cancel()
        if self.client is not None:
            self.client.close()
        self.finish()

    def finish(self, grace_s: float = 15.0) -> int | None:
        proc = self.proc
        if proc is None:
            return None
        if proc.poll() is None:
            proc.terminate()  # SIGTERM = parada ordenada
            try:
                proc.wait(timeout=grace_s)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=10)
        for handle in (self._out, self._err):
            if not handle.closed:
                handle.close()
        self.proc = None
        return proc.returncode

    def output(self) -> tuple[str, str]:
        return (self.out_path.read_text(encoding="utf-8", errors="replace"),
                self.err_path.read_text(encoding="utf-8", errors="replace"))

    # ---- esperas y registro ------------------------------------------------
    def wait_for(self, predicate, what: str, timeout: float = 20.0, poll_s: float = 0.04) -> dict:
        deadline = time.monotonic() + timeout
        last: dict = {}
        while time.monotonic() < deadline:
            if self.proc is not None and self.proc.poll() is not None:
                self.fail(f"el proceso terminó (código {self.proc.returncode}) esperando {what}\n"
                          + self._diagnostic(last))
            try:
                last = self.client.state()
            except (OSError, ValueError):
                time.sleep(poll_s)
                continue
            if predicate(last):
                return last
            time.sleep(poll_s)
        self.fail(f"tiempo agotado esperando {what}\n" + self._diagnostic(last))

    def wait_for_log(self, predicate, what: str, timeout: float = 20.0) -> dict:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for event in self.events():
                if predicate(event):
                    return event
            if self.proc is not None and self.proc.poll() is not None:
                break
            time.sleep(0.03)
        self.fail(f"tiempo agotado esperando en el registro: {what}\n" + self._diagnostic({}))

    def _diagnostic(self, last: dict) -> str:
        keys = ("mission_phase", "phase_label", "stop_source", "stop_reason", "final_state", "last_event")
        try:
            out, err = self.output()
        except OSError:
            out = err = ""
        return (f"último estado: { {k: last.get(k) for k in keys} }\nstderr (cola):\n{err[-2000:]}\n"
                f"stdout (cola):\n{out[-500:]}")

    def inspection_shots(self) -> list[dict]:
        """Fotos de inspección; excluye la foto de prueba de luz (640x480, con el robot esperando INICIO)."""
        return [e for e in self.events("rpicam-still") if (e.get("width"), e.get("height")) != LIGHT_SHOT]

    def light_shots(self) -> list[dict]:
        return [e for e in self.events("rpicam-still") if (e.get("width"), e.get("height")) == LIGHT_SHOT]

    def events(self, source: str | None = None, name: str | None = None) -> list[dict]:
        if not self.log_path.exists():
            return []
        found = []
        for line in self.log_path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            event = json.loads(line)
            if (source is None or event["src"] == source) and (name is None or event["ev"] == name):
                found.append(event)
        return found

    def speeds(self, pwm: str) -> list[dict]:
        return [e for e in self.events("robot_hat", "motor.speed") if e["pwm"] == pwm]

    def start_mission(self, client: PanelClient, intent: str) -> None:
        client.start_heartbeats()
        self.wait_for(lambda s: s.get("panel_heartbeat_age_s") is not None, "el primer latido")
        status, reply = client.post_start(intent)
        self.assertEqual((status, reply.get("accepted")), (200, True), reply)
        self.wait_for(lambda s: s.get("last_event") != "NOT_STARTED" and s.get("elapsed_s") is not None,
                      "que la misión arranque")

    def wait_moving(self) -> None:
        """El robot falso avanza: ambos motores con velocidad distinta de cero."""
        self.wait_for_log(lambda e: e["ev"] == "motor.speed" and e["pwm"] == "P12" and e["value"] != 0,
                          "orden de avance al motor izquierdo")

    def assert_stopped_after(self, since: float, budget_s: float) -> float:
        """Ambos motores reciben speed(0) tras ``since``; devuelve el retardo hasta el último."""
        deadline = time.monotonic() + budget_s + 3.0  # el límite se comprueba con las marcas t, no con esta espera
        while time.monotonic() < deadline and not all(
                any(e["t"] >= since and e["value"] == 0 for e in self.speeds(pwm)) for pwm in ("P12", "P13")):
            time.sleep(0.02)
        delays = []
        for pwm in ("P12", "P13"):
            zeros = [e["t"] for e in self.speeds(pwm) if e["t"] >= since and e["value"] == 0]
            recent = [(round(e["t"], 3), e["value"]) for e in self.speeds(pwm)][-8:]
            self.assertTrue(zeros, f"motor {pwm} no recibió speed(0) tras t={since:.3f}; últimas órdenes: {recent}\n"
                                   f"{self._diagnostic({})}")
            delays.append(zeros[0] - since)
        self.assertLess(max(delays), budget_s, f"retardos de speed(0) por motor: {delays}")
        return max(delays)

    def assert_motors_end_stopped(self) -> None:
        for pwm in ("P12", "P13"):
            speeds = self.speeds(pwm)
            self.assertTrue(speeds, f"el motor {pwm} nunca recibió órdenes")
            self.assertEqual(speeds[-1]["value"], 0.0, f"la última orden del motor {pwm} no es speed(0)")


@unittest.skipIf(not POSIX, "solo POSIX")
class InyeccionDelFakeTests(unittest.TestCase):
    def test_python_con_I_importa_el_fake_por_el_venv(self) -> None:
        code = ("import robot_hat, ai_edge_litert.interpreter, numpy, PIL.Image, sys; "
                "print(robot_hat.__file__); print(sys.flags.isolated)")
        result = subprocess.run([str(_shared["python"]), "-I", "-c", code], capture_output=True, text=True,
                                timeout=30, env={"PATH": os.environ.get("PATH", "")})
        self.assertEqual(result.returncode, 0, result.stderr)
        lines = result.stdout.splitlines()  # por líneas: la ruta puede tener espacios
        self.assertTrue(lines[0].startswith(str(FAKES)), lines[0])
        self.assertEqual(lines[1], "1")


@unittest.skipIf(not POSIX, "solo POSIX")
class MisionRealConFakesTests(FakeRobotCase):
    def test_a_estacion_por_obstaculo_camino_real_completo(self) -> None:
        client = self.launch([*BOX_ARGS, "--parada-boton-hat"])
        self.start_mission(client, "real-a-1")
        final = self.wait_for(lambda s: s.get("final_state") == "BAHIA_LIMPIA", "BAHIA_LIMPIA", 45)
        self.assertEqual((final["local_decision"], final["local_photos"]), ("OK", 3))
        self.finish()

        # Motores: P12/D5 izquierdo (+), P13/D4 derecho (-); ambos al 30 %.
        inits = {(e["pwm"], e["dir"]) for e in self.events("robot_hat", "motor.init")}
        self.assertEqual(inits, {("P12", "D5"), ("P13", "D4")})
        left = [e["value"] for e in self.speeds("P12") if e["value"] != 0]
        right = [e["value"] for e in self.speeds("P13") if e["value"] != 0]
        self.assertTrue(left and right, "no hubo órdenes de avance")
        self.assertTrue(all(abs(v - FORWARD_PERCENT) < 1e-6 for v in left), left)
        self.assertTrue(all(abs(v + FORWARD_PERCENT) < 1e-6 for v in right), right)
        self.assert_motors_end_stopped()
        # Sin --servo-verificado la dirección no existe: ni se construye un Servo.
        self.assertEqual(self.events("robot_hat", "servo.init"), [])
        # Ultrasonido en D2/D3 y distancia decreciente hasta el umbral de parada (25 cm).
        ultra_init = self.events("robot_hat", "ultrasonic.init")
        self.assertEqual({(e["trig"], e["echo"]) for e in ultra_init}, {("D2", "D3")})
        reads = [e["cm"] for e in self.events("robot_hat", "ultrasonic.read")]
        self.assertGreater(reads[0], 90.0)
        self.assertLessEqual(min(reads), 25.0)
        self.assertGreaterEqual(min(reads), 5.0)
        # Bahía por obstáculo: speed(0) en ambos motores ANTES de la primera foto.
        shots = self.inspection_shots()
        self.assertEqual(len(shots), 3)
        for shot in shots:
            self.assertEqual((shot["width"], shot["height"]), (1296, 972))
        for pwm in ("P12", "P13"):
            before = [e for e in self.speeds(pwm) if e["t"] < shots[0]["t"]]
            self.assertEqual(before[-1]["value"], 0.0, f"{pwm} no estaba parado al hacer la primera foto")
        self.assertEqual(len(list((self.tmp / "capturas" / "mision").glob("mision-*.jpg"))), 3)
        # La foto de prueba de luz se hace esperando INICIO, antes de mover nada, y no
        # deja archivo en la carpeta de evidencias (ya comprobado arriba: solo 3 fotos).
        light = self.light_shots()
        self.assertTrue(light, "no se comprobó la luz antes de empezar")
        first_move = min(e["t"] for pwm in ("P12", "P13") for e in self.speeds(pwm) if e["value"] != 0)
        self.assertLess(light[0]["t"], first_move)
        self.assertGreaterEqual(len(self.events("ai_edge_litert", "invoke")), 3)
        self.assertTrue(self.events("robot_hat", "battery"), "no se leyó la batería")
        # Botón USR: solo lecturas "get 25"; jamás "set".
        pin_calls = [e["argv"] for e in self.events("pinctrl")]
        self.assertTrue(pin_calls)
        self.assertEqual(set(pin_calls), {"get 25"})
        out, err = self.output()
        self.assertNotIn(TOKEN, out + err)

    def test_b_parada_por_panel_speed_cero_en_menos_de_medio_segundo(self) -> None:
        client = self.launch(LONG_ARGS, LONG_ENV)
        self.start_mission(client, "real-b-1")
        self.wait_moving()
        self.wait_for_log(lambda e: e["ev"] == "ultrasonic.read" and e["cm"] < 990, "avance (distancia baja)")
        before = time.monotonic()
        status, reply = client.stop_request()
        self.assertEqual((status, reply.get("accepted"), reply.get("reason")), (200, True, "STOP_LATCHED"))
        delay = self.assert_stopped_after(before, STOP_BUDGET_S)
        print(f"\n[e2e-real] PARADA por panel -> speed(0) en ambos motores: {delay * 1000:.0f} ms", file=sys.stderr)
        stopped = self.wait_for(lambda s: s.get("stop_applied_ms") is not None, "stop_applied_ms")
        self.assertEqual(stopped["stop_source"], "PANEL")
        time.sleep(0.4)
        later = [e for pwm in ("P12", "P13") for e in self.speeds(pwm) if e["t"] > before + delay + 0.05]
        self.assertTrue(all(e["value"] == 0 for e in later), "hubo órdenes de avance tras la parada")
        self.assertEqual(self.inspection_shots(), [], "una parada no debe disparar la inspección")

    def test_c_perdida_de_latido_ordena_speed_cero(self) -> None:
        client = self.launch(LONG_ARGS, LONG_ENV)
        self.start_mission(client, "real-c-1")
        self.wait_moving()
        client.stop_heartbeats()
        time.sleep(HEARTBEAT_S * 1.5)  # deja terminar un latido en vuelo
        last_beat = client.last_heartbeat_done
        self.assertIsNotNone(last_beat)
        stopped = self.wait_for(lambda s: s.get("stop_latched"), "la parada por pérdida de enlace", 6)
        self.assertEqual(stopped["stop_source"], "LINK_LOST")
        delay = self.assert_stopped_after(last_beat, LINK_LOSS_BUDGET_S)
        print(f"\n[e2e-real] pérdida de latido -> speed(0): {delay:.2f} s", file=sys.stderr)

    def test_d_sigterm_en_marcha_termina_con_speed_cero(self) -> None:
        client = self.launch(LONG_ARGS, LONG_ENV)
        self.start_mission(client, "real-d-1")
        self.wait_moving()
        code = self.finish(grace_s=10)  # SIGTERM
        self.assertEqual(code, 0)
        self.assert_motors_end_stopped()
        lines = [line for line in self.output()[0].splitlines() if line.strip().startswith("{")]
        self.assertTrue(lines)
        self.assertTrue(json.loads(lines[-1])["outcome"].startswith("STOPPED:"))

    def test_e_boton_usr_pulsado_para_el_robot(self) -> None:
        level_file = self.tmp / "nivel_usr"
        level_file.write_text("hi", encoding="ascii")
        client = self.launch([*LONG_ARGS, "--parada-boton-hat"],
                             {**LONG_ENV, "FAKE_PINCTRL_LEVEL_FILE": str(level_file)})
        self.start_mission(client, "real-e-1")
        self.wait_moving()
        pressed = time.monotonic()
        level_file.write_text("lo", encoding="ascii")
        stopped = self.wait_for(lambda s: s.get("stop_latched"), "la parada por el botón USR", 5)
        self.assertEqual(stopped["stop_source"], "HAT_BUTTON")
        self.assert_stopped_after(pressed, STOP_BUDGET_S + 0.3)  # sondeo 50 ms x 2 lecturas + vuelta del bucle
        self.assertEqual({e["argv"] for e in self.events("pinctrl")}, {"get 25"})

    def test_f_servo_verificado_p1_invertido_con_offset(self) -> None:
        client = self.launch(["--modo", "sortear", "--servo-verificado", "--servo-direccion", "P1",
                              "--invertir-direccion", "--offset-direccion", "3", *LONG_ARGS],
                             {"FAKE_BOX_CM": "100"})
        self.start_mission(client, "real-f-1")
        # Esquiva a la izquierda: dirección lógica -20; invertida y con offset 3 -> Servo.angle(23.0).
        self.wait_for_log(lambda e: e["ev"] == "servo.angle" and e["angle"] == 23.0, "ángulo 23,0 hacia P1")
        client.stop_request()
        self.wait_for(lambda s: s.get("stop_applied_ms") is not None, "stop_applied_ms")
        servo_inits = self.events("robot_hat", "servo.init")
        self.assertEqual({e["channel"] for e in servo_inits}, {"P1"})
        angles = [e["angle"] for e in self.events("robot_hat", "servo.angle")]
        self.assertTrue(set(angles) <= {3.0, 23.0, -17.0}, angles)  # centro, esquiva y vuelta
        self.assertEqual(angles[-1], 3.0, "el servo debe quedar centrado (0 + offset) al parar")
        self.assertTrue(all(abs(a) <= 25.0 + 3.0 for a in angles))
        self.assert_motors_end_stopped()


if __name__ == "__main__":
    unittest.main()
