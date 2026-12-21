"""Pruebas de uax-supervisor.sh con pinctrl/systemctl falsos (solo POSIX)."""

import os
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "deploy" / "supervisor" / "uax-supervisor.sh"
HOLD = ROOT / "deploy" / "supervisor" / "uax-mcu-hold.sh"
INSTALL = ROOT / "scripts" / "install_services.sh"
POSIX = os.name == "posix" and shutil.which("sh") is not None

FAKE_PINCTRL = """#!/bin/sh
echo "pinctrl $*" >> "$FAKE_CALLS"
if [ "$*" = "set 5 op dl" ] && [ -n "${FAKE_WATCH_PID:-}" ]; then
    echo "state $(awk '{print $3}' "/proc/$FAKE_WATCH_PID/stat" 2>/dev/null)" >> "$FAKE_CALLS"
fi
if [ "$1" = get ] && [ "$2" = 25 ]; then
    cat "$FAKE_BUTTON" 2>/dev/null || echo "25: ip    pu | hi // GPIO25 = input"
fi
exit 0
"""
FAKE_MKTEMP = """#!/bin/sh
echo "mktemp $*" >> "$FAKE_CALLS"
exec mktemp "$@"
"""
FAKE_SYSTEMCTL = """#!/bin/sh
echo "systemctl $*" >> "$FAKE_CALLS"
[ "$1" = is-active ] && exit "${FAKE_ACTIVE_RC:-3}"
exit 0
"""


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class SupervisorScriptTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="uax sup ")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.run_dir = self.tmp / "run"
        self.run_dir.mkdir()
        self.ctl = self.run_dir / "ctl"
        self.ctl.mkdir()
        self.calls = self.tmp / "calls.txt"
        self.calls.write_text("")
        self.button = self.tmp / "button.txt"
        self.uptime = self.tmp / "uptime"
        self.set_now(1000.0)
        for name, body in (("pinctrl", FAKE_PINCTRL), ("systemctl", FAKE_SYSTEMCTL),
                           ("mktemp", FAKE_MKTEMP)):
            path = self.tmp / name
            path.write_text(body, encoding="utf-8", newline="\n")
            path.chmod(0o755)
        # Los ficheros de prueba los crea el usuario actual: se le trata como "root".
        self.extra_env = {"ROOT_UID": str(os.getuid()) if POSIX else "0"}

    def set_now(self, seconds):
        self.uptime.write_text(f"{seconds:.2f} 1.00\n")

    def run_script(self, *args):
        env = os.environ.copy()
        env.update({
            "UAX_RUN_DIR": str(self.run_dir), "PINCTRL": str(self.tmp / "pinctrl"),
            "SYSTEMCTL": str(self.tmp / "systemctl"), "UPTIME_FILE": str(self.uptime),
            "FAKE_CALLS": str(self.calls), "FAKE_BUTTON": str(self.button),
            "REARM_SETTLE": "0", "TERM_WAIT": "0", "LOOP_INTERVAL": "0.01",
            "MKTEMP": str(self.tmp / "mktemp"),
        })
        env.update(self.extra_env)
        return subprocess.run(["sh", str(SCRIPT), *args], env=env, capture_output=True,
                              text=True, timeout=30)

    def calls_text(self):
        return self.calls.read_text()

    def test_scripts_have_valid_syntax(self):
        for script in (SCRIPT, HOLD, ROOT / "scripts" / "install_services.sh",
                       ROOT / "scripts" / "bench_stop_tests.sh"):
            with self.subTest(script=script.name):
                result = subprocess.run(["sh", "-n", str(script)], capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)

    def test_idle_with_stale_control_does_not_trip(self):
        (self.ctl / "control.hb").write_text("10.0\n")
        result = self.run_script("--una-vuelta")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse((self.run_dir / "stop.latch").exists())
        self.assertNotIn("op dl", self.calls_text())
        self.assertEqual(float((self.run_dir / "supervisor.hb").read_text()), 1000.0)

    def test_armed_with_stale_control_trips(self):
        (self.ctl / "armed").write_text("control 999.0\n")
        (self.ctl / "control.hb").write_text("999.000\n")
        result = self.run_script("--una-vuelta")
        self.assertEqual(result.returncode, 0, result.stderr)
        calls = self.calls_text().splitlines()
        kill = "systemctl kill -s KILL uax-mision.service"
        self.assertIn("pinctrl set 5 op dl", calls)
        self.assertIn(kill, calls)
        self.assertLess(calls.index("pinctrl set 5 op dl"), calls.index(kill))
        self.assertIn("pinctrl set 26 op dh", calls)
        self.assertIn("CONTROL_SIN_LATIDO", (self.run_dir / "stop.latch").read_text())

    def test_armed_with_fresh_control_does_not_trip(self):
        (self.ctl / "armed").write_text("control 999.9\n")
        (self.ctl / "control.hb").write_text("999.800\n")
        (self.ctl / "panel.hb").write_text("999.500\n")
        self.run_script("--una-vuelta")
        self.assertFalse((self.run_dir / "stop.latch").exists())
        self.assertNotIn("op dl", self.calls_text())

    def test_armed_with_stale_panel_trips(self):
        (self.ctl / "armed").write_text("control 999.9\n")
        (self.ctl / "control.hb").write_text("999.900\n")
        (self.ctl / "panel.hb").write_text("998.000\n")
        self.run_script("--una-vuelta")
        self.assertIn("PANEL_SIN_LATIDO", (self.run_dir / "stop.latch").read_text())

    def test_panel_heartbeat_older_than_1_s_trips(self):
        self.set_now(1000.0)
        (self.ctl / "armed").write_text("control 999.9\n")
        (self.ctl / "control.hb").write_text("999.900\n")
        (self.ctl / "panel.hb").write_text("998.900\n")  # 1,1 s: respaldo dentro de los 2 s del reto
        self.run_script("--una-vuelta")
        self.assertIn("PANEL_SIN_LATIDO", (self.run_dir / "stop.latch").read_text())

    def test_panel_heartbeat_of_0_8_s_does_not_trip(self):
        # La misión ya paró y desarmó a los 0,5 s; el supervisor deja margen para la pausa de enlace.
        self.set_now(1000.0)
        (self.ctl / "armed").write_text("control 999.9\n")
        (self.ctl / "control.hb").write_text("999.900\n")
        (self.ctl / "panel.hb").write_text("999.200\n")
        self.run_script("--una-vuelta")
        self.assertFalse((self.run_dir / "stop.latch").exists())

    def test_armed_with_garbage_control_trips(self):
        (self.ctl / "armed").write_text("control 999.9\n")
        (self.ctl / "control.hb").write_text("basura\n")
        self.run_script("--una-vuelta")
        self.assertIn("CONTROL_LATIDO_ILEGIBLE", (self.run_dir / "stop.latch").read_text())

    def test_trip_order_stop_then_reset_then_kill(self):
        self.run_script("--disparar", "X")
        calls = self.calls_text().splitlines()
        stop = "systemctl kill -s STOP uax-mision.service"
        kill = "systemctl kill -s KILL uax-mision.service"
        self.assertIn(stop, calls)
        self.assertNotIn("systemctl kill -s TERM uax-mision.service", calls)
        self.assertLess(calls.index(stop), calls.index("pinctrl set 5 op dl"))
        self.assertLess(calls.index("pinctrl set 5 op dh"), calls.index(kill))

    @unittest.skipUnless(os.path.isdir("/proc/self"), "requiere /proc")
    def test_trip_freezes_control_pid_during_reset_then_kills(self):
        # El pinctrl falso anota el estado del señuelo al bajar GPIO5: debe ser T (parado).
        decoy = self.spawn_decoy("robotica")
        (self.ctl / "hat.lock").write_text(f"{decoy.pid} mision")
        self.extra_env["FAKE_WATCH_PID"] = str(decoy.pid)
        self.run_script("--disparar", "X")
        decoy.wait(timeout=10)
        self.assertIn("state T", self.calls_text().splitlines())
        self.assertEqual(decoy.returncode, -9)

    def test_trip_pulses_reset_and_sets_direction_pins_input_pulldown(self):
        self.run_script("--disparar", "X")
        calls = self.calls_text().splitlines()
        self.assertEqual(calls.count("pinctrl set 5 op dl"), 1)
        self.assertLess(calls.index("pinctrl set 5 op dl"), calls.index("pinctrl set 5 op dh"))
        self.assertIn("pinctrl set 23 ip pd", calls)
        self.assertIn("pinctrl set 24 ip pd", calls)
        self.assertLess(calls.index("pinctrl set 24 ip pd"), calls.index("pinctrl set 5 op dl"))

    def test_reset_hold_is_rejected_at_startup(self):
        self.extra_env["RESET_HOLD"] = "1"
        result = self.run_script("--disparar", "X")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("RESET_HOLD", result.stderr)
        self.assertEqual(self.calls_text(), "")
        self.assertFalse((self.run_dir / "stop.latch").exists())

    def test_reset_hold_zero_or_empty_is_accepted(self):
        for value in ("0", ""):
            with self.subTest(value=value):
                self.extra_env["RESET_HOLD"] = value
                result = self.run_script("--disparar", "X")
                self.assertEqual(result.returncode, 0, result.stderr)

    # --- F1: el disparo también mata el PID del control (hat.lock / armed) ---

    def spawn_decoy(self, tag, ignore_term=False):
        """Proceso señuelo con `tag` en argv; vive como mucho 20 s. Devuelve Popen listo."""
        lines = ["import signal,sys,time"]
        if ignore_term:
            lines.append("signal.signal(signal.SIGTERM, signal.SIG_IGN)")
        lines += ["print('ready',flush=True)", "time.sleep(20)"]
        code = chr(10).join(lines)
        proc = subprocess.Popen([sys.executable, "-c", code, tag], stdout=subprocess.PIPE,
                                text=True)
        self.addCleanup(self.reap, proc)
        self.assertEqual(proc.stdout.readline().strip(), "ready")
        return proc

    @staticmethod
    def reap(proc):
        if proc.poll() is None:
            proc.kill()
        proc.wait(timeout=10)
        proc.stdout.close()

    def test_trip_kills_decoy_from_hat_lock_and_logs_pid(self):
        decoy = self.spawn_decoy("robotica")
        (self.ctl / "hat.lock").write_text(f"{decoy.pid} mision")
        result = self.run_script("--disparar", "X")
        self.assertEqual(result.returncode, 0, result.stderr)
        decoy.wait(timeout=10)
        self.assertIsNotNone(decoy.returncode)
        self.assertIn(f"PID {decoy.pid}", result.stderr)

    def test_trip_kills_decoy_from_armed_pid(self):
        decoy = self.spawn_decoy("robotica")
        (self.ctl / "armed").write_text(f"control 999.0 {decoy.pid} mision")
        (self.ctl / "control.hb").write_text("999.9")
        result = self.run_script("--disparar", "X")
        self.assertEqual(result.returncode, 0, result.stderr)
        decoy.wait(timeout=10)
        self.assertIn(f"PID {decoy.pid}", result.stderr)

    def test_trip_sigkills_decoy_that_ignores_sigterm(self):
        decoy = self.spawn_decoy("robotica", ignore_term=True)
        (self.ctl / "hat.lock").write_text(f"{decoy.pid} mision")
        self.extra_env["TERM_WAIT"] = "0.1"
        self.run_script("--disparar", "X")
        decoy.wait(timeout=10)
        self.assertEqual(decoy.returncode, -9)

    def test_trip_never_kills_pid_without_robotica_in_cmdline(self):
        decoy = self.spawn_decoy("otra-cosa")
        (self.ctl / "hat.lock").write_text(f"{decoy.pid} mision")
        (self.ctl / "armed").write_text(f"control 999.0 {decoy.pid} mision")
        result = self.run_script("--disparar", "X")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIsNone(decoy.poll(), "el señuelo sin 'robotica' no debe morir")
        self.assertIn("NO validado", result.stderr)

    def test_trip_ignores_invalid_pids_and_missing_files(self):
        for lock in ("", "abc mision", "1 mision", "0 mision", "-5 x", "99999999999 x",
                     "4194303 x", f"{os.getpid()} x"):
            with self.subTest(lock=lock):
                (self.ctl / "hat.lock").write_text(lock + "")
                result = self.run_script("--disparar", "X")
                self.assertEqual(result.returncode, 0, result.stderr)
        (self.ctl / "hat.lock").unlink()
        result = self.run_script("--disparar", "X")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("PID control: ninguno", result.stderr)

    def test_trip_still_kills_mission_unit_when_no_pid_files(self):
        self.run_script("--disparar", "X")
        self.assertIn("systemctl kill -s KILL uax-mision.service", self.calls_text())

    def test_motor_dir_pins_and_pulse_are_configurable(self):
        self.extra_env.update({"MOTOR_DIR_PINS": "7 8", "RESET_PULSE_MS": "abc"})
        result = self.run_script("--disparar", "X")
        self.assertEqual(result.returncode, 0, result.stderr)
        calls = self.calls_text().splitlines()
        self.assertIn("pinctrl set 7 ip pd", calls)
        self.assertNotIn("pinctrl set 23 ip pd", calls)
        self.assertIn("pinctrl set 5 op dh", calls)

    def test_stop_request_trips_when_not_armed_and_is_removed(self):
        (self.ctl / "stop.request").write_text("ENCLAVE x;y\n")
        self.run_script("--una-vuelta")
        self.assertIn("PETICION_CONTROL:ENCLAVE_x_y", (self.run_dir / "stop.latch").read_text())
        self.assertFalse((self.ctl / "stop.request").exists())
        self.assertIn("pinctrl set 5 op dl", self.calls_text().splitlines())

    def test_confirmed_stop_request_only_latches(self):
        (self.ctl / "stop.request").write_text("confirmada LINK_LOST\n")
        result = self.run_script("--una-vuelta")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("PARADA_CONFIRMADA:LINK_LOST", (self.run_dir / "stop.latch").read_text())
        self.assertFalse((self.ctl / "stop.request").exists())
        calls = self.calls_text()
        self.assertNotIn("pinctrl set 5 op dl", calls)
        self.assertNotIn("systemctl kill", calls)

    def test_confirmed_stop_request_in_loop_does_not_pulse_reset_later(self):
        (self.ctl / "stop.request").write_text("confirmada PARADA\n")
        self.extra_env["LOOP_INTERVAL"] = "0.01"
        env = os.environ.copy()
        env.update({"UAX_RUN_DIR": str(self.run_dir), "PINCTRL": str(self.tmp / "pinctrl"),
                    "SYSTEMCTL": str(self.tmp / "systemctl"), "UPTIME_FILE": str(self.uptime),
                    "FAKE_CALLS": str(self.calls), "FAKE_BUTTON": str(self.button),
                    "MKTEMP": str(self.tmp / "mktemp"), "LOOP_INTERVAL": "0.01"})
        env.update(self.extra_env)
        proc = subprocess.Popen(["sh", str(SCRIPT)], env=env, stderr=subprocess.DEVNULL)
        try:
            deadline = 50
            while deadline and "pinctrl set 23 ip pd" not in self.calls_text():
                subprocess.run(["sleep", "0.1"])
                deadline -= 1
            subprocess.run(["sleep", "0.3"])
        finally:
            proc.terminate()
            proc.wait(timeout=10)
        self.assertNotIn("pinctrl set 5 op dl", self.calls_text())
        self.assertIn("PARADA_CONFIRMADA", (self.run_dir / "stop.latch").read_text())

    def test_unconfirmed_and_lookalike_requests_still_trip(self):
        for text in ("LINK_LOST\n", "confirmada\n", "confirmadaX y\n"):
            with self.subTest(text=text):
                self.calls.write_text("")
                (self.run_dir / "stop.latch").unlink(missing_ok=True)
                (self.ctl / "stop.request").write_text(text)
                self.run_script("--una-vuelta")
                self.assertIn("pinctrl set 5 op dl", self.calls_text().splitlines())
                self.assertIn("PETICION_CONTROL", (self.run_dir / "stop.latch").read_text())

    def test_stop_request_symlink_trips_without_following(self):
        victim = self.tmp / "victima"
        victim.write_text("intacta\n")
        (self.ctl / "stop.request").symlink_to(victim)
        self.run_script("--una-vuelta")
        self.assertIn("PETICION_CONTROL_ANOMALA", (self.run_dir / "stop.latch").read_text())
        self.assertFalse((self.ctl / "stop.request").is_symlink())
        self.assertEqual(victim.read_text(), "intacta\n")

    def test_stop_request_fifo_does_not_block(self):
        os.mkfifo(self.ctl / "stop.request")
        result = self.run_script("--una-vuelta")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("PETICION_CONTROL_ANOMALA", (self.run_dir / "stop.latch").read_text())

    def test_rearm_removes_stop_request(self):
        (self.run_dir / "stop.latch").write_text("x\n")
        (self.ctl / "stop.request").write_text("x\n")
        result = self.run_script("--rearmar", "--confirmado-por", "Ana")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse((self.ctl / "stop.request").exists())

    def test_button_pressed_trips(self):
        self.button.write_text("25: ip    pu | lo // GPIO25 = input\n")
        self.run_script("--una-vuelta")
        self.assertIn("pinctrl set 5 op dl", self.calls_text().splitlines())
        self.assertIn("BOTON_USR", (self.run_dir / "stop.latch").read_text())

    def test_button_read_failure_is_logged_without_tripping(self):
        self.button.write_text("basura\n")
        result = self.run_script("--una-vuelta")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("lectura del botón USR fallida", result.stderr)
        self.assertFalse((self.run_dir / "stop.latch").exists())

    def test_button_read_failures_are_counted_and_logged_every_n(self):
        self.button.write_text("basura\n")
        env = os.environ.copy()
        env.update({"UAX_RUN_DIR": str(self.run_dir), "PINCTRL": str(self.tmp / "pinctrl"),
                    "SYSTEMCTL": str(self.tmp / "systemctl"), "UPTIME_FILE": str(self.uptime),
                    "FAKE_CALLS": str(self.calls), "FAKE_BUTTON": str(self.button),
                    "LOOP_INTERVAL": "0.01", "MKTEMP": str(self.tmp / "mktemp"),
                    "BUTTON_FAIL_LOG_EVERY": "3", **self.extra_env})
        # Grupo de procesos propio: al terminar se matan también los hijos (pinctrl falso, sleep),
        # que si no siguen escribiendo en el directorio temporal mientras se borra.
        proc = subprocess.Popen(["sh", str(SCRIPT)], env=env, stdout=subprocess.DEVNULL,
                                stderr=subprocess.PIPE, text=True, start_new_session=True)
        try:
            import signal
            import time
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline and self.calls_text().count("pinctrl get 25") < 8:
                time.sleep(0.02)
        finally:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            err = proc.communicate(timeout=10)[1]
        lines = [line for line in err.splitlines() if "botón USR" in line]
        self.assertTrue(lines and "lectura del botón USR fallida" in lines[0], err)
        self.assertTrue(any("3 lecturas seguidas" in line for line in lines), err)
        self.assertLess(len(lines), self.calls_text().count("pinctrl get 25"))  # no una línea por vuelta
        self.assertFalse((self.run_dir / "stop.latch").exists())  # sin paradas automáticas nuevas

    def test_missing_pinctrl_fails_at_startup_but_manual_trip_still_latches(self):
        self.extra_env["PINCTRL"] = str(self.tmp / "no-existe-pinctrl")
        env = os.environ.copy()
        env.update({"UAX_RUN_DIR": str(self.run_dir), "SYSTEMCTL": str(self.tmp / "systemctl"),
                    "UPTIME_FILE": str(self.uptime), "FAKE_CALLS": str(self.calls),
                    "MKTEMP": str(self.tmp / "mktemp"), "TERM_WAIT": "0", **self.extra_env})
        once = subprocess.run(["sh", str(SCRIPT), "--una-vuelta"], env=env, capture_output=True,
                              text=True, timeout=30)
        self.assertEqual(once.returncode, 2)
        self.assertIn("falta el comando requerido", once.stderr)
        self.assertIn("no-existe-pinctrl", once.stderr)
        trip = subprocess.run(["sh", str(SCRIPT), "--disparar", "PRUEBA"], env=env, capture_output=True,
                              text=True, timeout=30)
        self.assertIn("PRUEBA", (self.run_dir / "stop.latch").read_text())
        self.assertNotIn("falta el comando requerido", trip.stderr)

    def test_button_polarity_is_configurable(self):
        self.button.write_text("25: ip    pu | hi // GPIO25 = input\n")
        self.extra_env["USR_ACTIVE_LEVEL"] = "1"
        self.run_script("--una-vuelta")
        self.assertIn("BOTON_USR", (self.run_dir / "stop.latch").read_text())

    def test_existing_latch_keeps_reset_low(self):
        (self.run_dir / "stop.latch").write_text("BOOT 2026\n")
        self.run_script("--una-vuelta")
        self.assertIn("pinctrl set 5 op dl", self.calls_text().splitlines())
        self.assertEqual((self.run_dir / "stop.latch").read_text(), "BOOT 2026\n")

    def test_trip_keeps_first_latch_reason(self):
        (self.run_dir / "stop.latch").write_text("BOOT 2026\n")
        self.run_script("--disparar", "OTRO")
        self.assertTrue((self.run_dir / "stop.latch").read_text().startswith("BOOT"))

    def test_manual_trip_creates_latch(self):
        self.run_script("--disparar", "CONTROL_EXIT")
        self.assertTrue((self.run_dir / "stop.latch").read_text().startswith("CONTROL_EXIT"))

    def test_trip_if_anomalous_ignores_clean_exit(self):
        self.run_script("--disparar-si-anomalo", "CONTROL_EXIT")
        self.assertFalse((self.run_dir / "stop.latch").exists())
        (self.ctl / "armed").write_text("control 1.0\n")
        self.run_script("--disparar-si-anomalo", "CONTROL_EXIT")
        self.assertTrue((self.run_dir / "stop.latch").exists())

    def test_rearm_without_confirmation_fails(self):
        (self.run_dir / "stop.latch").write_text("BOOT 2026\n")
        result = self.run_script("--rearmar")
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue((self.run_dir / "stop.latch").exists())
        self.assertNotIn("op dh", self.calls_text())

    def test_rearm_rejects_unsafe_name(self):
        (self.run_dir / "stop.latch").write_text("BOOT 2026\n")
        result = self.run_script("--rearmar", "--confirmado-por", "a;rm")
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue((self.run_dir / "stop.latch").exists())

    def test_rearm_releases_reset_and_clears_state(self):
        (self.run_dir / "stop.latch").write_text("x\n")
        for name in ("armed", "panel.hb"):
            (self.ctl / name).write_text("x\n")
        result = self.run_script("--rearmar", "--confirmado-por", "Ana")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse((self.run_dir / "stop.latch").exists())
        for name in ("armed", "panel.hb"):
            self.assertFalse((self.ctl / name).exists(), name)
        self.assertIn("pinctrl set 5 op dh", self.calls_text().splitlines())
        # 16-dic: D4/D5 vuelven a ser salidas; si no, la placa ignora el sentido de los motores.
        for pin in ("23", "24"):
            self.assertIn(f"pinctrl set {pin} op dl", self.calls_text().splitlines())
        self.assertIn("Ana", result.stderr)

    def test_rearm_refused_while_control_is_active(self):
        (self.run_dir / "stop.latch").write_text("BOOT 2026\n")
        (self.ctl / "control.hb").write_text("999.500\n")
        result = self.run_script("--rearmar", "--confirmado-por", "Ana")
        self.assertEqual(result.returncode, 3, result.stderr)
        self.assertTrue((self.run_dir / "stop.latch").exists())

    def test_rearm_refused_while_mission_service_active(self):
        (self.run_dir / "stop.latch").write_text("BOOT 2026\n")
        self.extra_env["FAKE_ACTIVE_RC"] = "0"
        result = self.run_script("--rearmar", "--confirmado-por", "Ana")
        self.assertEqual(result.returncode, 3, result.stderr)
        self.assertTrue((self.run_dir / "stop.latch").exists())

    def test_mcu_hold_creates_boot_latch_and_pulses_reset(self):
        result = subprocess.run(["sh", str(HOLD)], env=self.hold_env(), capture_output=True,
                                text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue((self.run_dir / "stop.latch").read_text().startswith("BOOT"))
        calls = self.calls_text().splitlines()
        self.assertLess(calls.index("pinctrl set 5 op dl"), calls.index("pinctrl set 5 op dh"))
        self.assertIn("pinctrl set 23 ip pd", calls)
        self.assertIn("pinctrl set 24 ip pd", calls)
        self.assertTrue((self.run_dir / "ctl").is_dir())
        self.assertEqual(stat.S_IMODE(self.run_dir.stat().st_mode), 0o755)
        self.assertEqual(sorted(p.name for p in self.run_dir.iterdir()), ["ctl", "stop.latch"])

    def hold_env(self, **extra):
        env = os.environ.copy()
        env.pop("UAX_RUN_GROUP", None)
        env.update({"UAX_RUN_DIR": str(self.run_dir), "PINCTRL": str(self.tmp / "pinctrl"),
                    "MKTEMP": str(self.tmp / "mktemp"), "FAKE_CALLS": str(self.calls)})
        env.update(extra)
        return env

    def test_mcu_hold_rejects_reset_hold(self):
        result = subprocess.run(["sh", str(HOLD)], env=self.hold_env(RESET_HOLD="1"),
                                capture_output=True, text=True, timeout=30)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("RESET_HOLD", result.stderr)
        self.assertEqual(self.calls_text(), "")
        self.assertFalse((self.run_dir / "stop.latch").exists())

    def test_mcu_hold_uses_mktemp(self):
        subprocess.run(["sh", str(HOLD)], env=self.hold_env(), capture_output=True,
                       text=True, timeout=30)
        self.assertIn("mktemp ", self.calls_text())

    def test_mcu_hold_without_group_leaves_ctl_root_only(self):
        shutil.rmtree(self.ctl)
        result = subprocess.run(["sh", str(HOLD)], env=self.hold_env(), capture_output=True,
                                text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(stat.S_IMODE(self.ctl.stat().st_mode), 0o755)
        self.assertIn("UAX_RUN_GROUP", result.stderr)

    def test_mcu_hold_with_group_makes_ctl_1770(self):
        shutil.rmtree(self.ctl)
        result = subprocess.run(["sh", str(HOLD)], env=self.hold_env(UAX_RUN_GROUP=self.own_group()),
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(stat.S_IMODE(self.ctl.stat().st_mode), 0o1770)

    def own_group(self):
        import grp
        return grp.getgrgid(os.getgid()).gr_name

    def test_supervisor_creates_ctl_with_group_1770(self):
        shutil.rmtree(self.ctl)
        self.extra_env["UAX_RUN_GROUP"] = self.own_group()
        result = self.run_script("--una-vuelta")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(stat.S_IMODE(self.ctl.stat().st_mode), 0o1770)
        self.assertEqual(stat.S_IMODE(self.run_dir.stat().st_mode), 0o755)

    def test_group_is_read_from_defaults_file_when_missing(self):
        shutil.rmtree(self.ctl)
        defaults = self.tmp / "uax-robot.defaults"
        defaults.write_text("UAX_PANEL_TOKEN=secreto\n" f'UAX_RUN_GROUP="{self.own_group()}"\n')
        self.extra_env.pop("UAX_RUN_GROUP", None)
        self.extra_env["UAX_DEFAULTS_FILE"] = str(defaults)
        result = self.run_script("--una-vuelta")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(stat.S_IMODE(self.ctl.stat().st_mode), 0o1770)

    def test_mcu_hold_sets_usr_button_pull_up(self):
        subprocess.run(["sh", str(HOLD)], env=self.hold_env(), capture_output=True, text=True, timeout=30)
        self.assertIn("pinctrl set 25 ip pu", self.calls_text().splitlines())

    def test_supervisor_without_group_never_makes_anything_world_writable(self):
        shutil.rmtree(self.ctl)
        self.run_script("--una-vuelta")
        for path in (self.run_dir, self.ctl):
            self.assertEqual(stat.S_IMODE(path.stat().st_mode) & 0o022, 0, path)

    # --- Anomalías en ctl estando armado: fail-safe ---
    def arm_fresh(self):
        (self.ctl / "armed").write_text("control 999.9\n")
        (self.ctl / "control.hb").write_text("999.800\n")

    def test_armed_symlink_trips(self):
        victim = self.tmp / "victima"
        victim.write_text("control 999.9\n")
        (self.ctl / "armed").symlink_to(victim)
        (self.ctl / "control.hb").write_text("999.800\n")
        self.run_script("--una-vuelta")
        self.assertIn("ARMED_ANOMALO", (self.run_dir / "stop.latch").read_text())

    def test_control_hb_symlink_trips(self):
        victim = self.tmp / "victima"
        victim.write_text("999.800\n")
        (self.ctl / "armed").write_text("control 999.9\n")
        (self.ctl / "control.hb").symlink_to(victim)
        self.run_script("--una-vuelta")
        self.assertIn("CONTROL_LATIDO_ILEGIBLE", (self.run_dir / "stop.latch").read_text())

    def test_panel_hb_symlink_trips(self):
        self.arm_fresh()
        victim = self.tmp / "victima"
        victim.write_text("999.800\n")
        (self.ctl / "panel.hb").symlink_to(victim)
        self.run_script("--una-vuelta")
        self.assertIn("PANEL_LATIDO_ILEGIBLE", (self.run_dir / "stop.latch").read_text())

    def test_fifo_as_armed_does_not_block_and_trips(self):
        os.mkfifo(self.ctl / "armed")
        (self.ctl / "control.hb").write_text("999.800\n")
        result = self.run_script("--una-vuelta")  # TimeoutExpired (30 s) si se bloqueara
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("ARMED_ANOMALO", (self.run_dir / "stop.latch").read_text())

    def test_fifo_as_control_hb_does_not_block_and_trips(self):
        (self.ctl / "armed").write_text("control 999.9\n")
        os.mkfifo(self.ctl / "control.hb")
        result = self.run_script("--una-vuelta")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("CONTROL_LATIDO_ILEGIBLE", (self.run_dir / "stop.latch").read_text())

    def test_fifo_as_panel_hb_does_not_block_and_trips(self):
        self.arm_fresh()
        os.mkfifo(self.ctl / "panel.hb")
        self.run_script("--una-vuelta")
        self.assertIn("PANEL_LATIDO_ILEGIBLE", (self.run_dir / "stop.latch").read_text())

    def test_idle_removes_anomalous_panel_hb_without_following_symlink(self):
        victim = self.tmp / "victima"
        victim.write_text("intacta\n")
        (self.ctl / "panel.hb").symlink_to(victim)
        self.run_script("--una-vuelta")
        self.assertFalse((self.ctl / "panel.hb").is_symlink())
        self.assertEqual(victim.read_text(), "intacta\n")
        self.assertFalse((self.run_dir / "stop.latch").exists())

    # --- stop.latch: dueño y symlinks ---
    def test_latch_owned_by_other_user_is_replaced_on_trip(self):
        (self.run_dir / "stop.latch").write_text("FALSO del atacante\n")
        self.extra_env["ROOT_UID"] = "99999"  # el fichero no es "de root"
        self.run_script("--disparar", "MOTIVO_REAL")
        text = (self.run_dir / "stop.latch").read_text()
        self.assertTrue(text.startswith("MOTIVO_REAL"), text)

    def test_foreign_latch_is_replaced_even_without_trip(self):
        (self.run_dir / "stop.latch").write_text("FALSO\n")
        self.extra_env["ROOT_UID"] = "99999"
        self.run_script("--una-vuelta")
        self.assertTrue((self.run_dir / "stop.latch").read_text().startswith("LATCH_NO_VALIDO"))
        self.assertIn("pinctrl set 5 op dl", self.calls_text().splitlines())

    def test_latch_symlink_is_replaced_without_touching_target(self):
        victim = self.tmp / "victima"
        victim.write_text("intacta\n")
        (self.run_dir / "stop.latch").symlink_to(victim)
        self.run_script("--disparar", "MOTIVO")
        latch = self.run_dir / "stop.latch"
        self.assertFalse(latch.is_symlink())
        self.assertTrue(latch.read_text().startswith("MOTIVO"))
        self.assertEqual(victim.read_text(), "intacta\n")

    def test_writes_use_mktemp_and_leave_no_temporaries(self):
        self.run_script("--una-vuelta")
        self.run_script("--disparar", "MOTIVO")
        self.assertIn("mktemp ", self.calls_text())
        self.assertEqual(sorted(p.name for p in self.run_dir.iterdir()),
                         ["ctl", "stop.latch", "supervisor.hb"])

    def test_supervisor_never_writes_in_ctl(self):
        self.run_script("--una-vuelta")
        self.run_script("--disparar", "MOTIVO")
        self.assertEqual(list(self.ctl.iterdir()), [])

    def test_scripts_have_no_predictable_temporary_names(self):
        for script in (SCRIPT, HOLD):
            text = script.read_text(encoding="utf-8")
            self.assertNotIn(".$$.tmp", text)
            self.assertNotIn("$LATCH.tmp", text)
            self.assertIn("mktemp", text.lower())

    # --- install_services.sh ---
    def run_install(self, *args, **env_extra):
        env = os.environ.copy()
        env.pop("SUDO_USER", None)
        env.update({"DEFAULTS_FILE": str(self.tmp / "defaults")})
        env.update(env_extra)
        return subprocess.run(["sh", str(INSTALL), *args], env=env, capture_output=True,
                              text=True, timeout=30)

    def test_install_simulation_without_group_fails(self):
        result = self.run_install("--simular")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("UAX_RUN_GROUP", result.stderr)
        self.assertNotIn("[simulado] install", result.stdout)

    def test_install_simulation_with_group_creates_defaults_0600(self):
        result = self.run_install("--simular", "--grupo", "robots")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("UAX_RUN_GROUP=robots", result.stdout)
        self.assertIn("0600", result.stdout)

    def test_install_does_not_enable_by_default(self):
        result = self.run_install("--simular", "--grupo", "robots")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn(" enable ", result.stdout)
        self.assertNotIn("deja el MCU en reset", INSTALL.read_text(encoding="utf-8"))
        self.assertIn("NO habilitado", result.stdout)

    def test_install_enables_only_with_explicit_flag(self):
        result = self.run_install("--simular", "--grupo", "robots", "--habilitar")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("enable uax-mcu-hold.service uax-supervisor.service", result.stdout)

    def test_install_rejects_invalid_group_name(self):
        result = self.run_install("--simular", "--grupo", "a;b")
        self.assertNotEqual(result.returncode, 0)

    def test_install_existing_defaults_without_group_fails(self):
        (self.tmp / "defaults").write_text("UAX_PANEL_TOKEN=x\n")
        result = self.run_install("--simular")
        self.assertNotEqual(result.returncode, 0)

    def test_systemd_units_are_hardened_and_lf(self):
        for name in ("uax-supervisor.service", "uax-mcu-hold.service"):
            raw = (ROOT / "deploy" / "systemd" / name).read_bytes()
            self.assertNotIn(b"\r", raw, name)
            text = raw.decode("utf-8")
            for directive in ("NoNewPrivileges=yes", "ProtectHome=yes", "ProtectSystem=strict",
                              "ReadWritePaths=/run/uax-robot"):
                self.assertIn(directive, text, name)
            self.assertNotIn("\nPrivateDevices=", text)
            self.assertNotIn("\nRestrictAddressFamilies=", text)


if __name__ == "__main__":
    unittest.main()
