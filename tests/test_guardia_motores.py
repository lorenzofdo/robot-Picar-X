from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import subprocess
import sys

from robotica import guardia_motores
import subprocess

from robotica import guardia_motores
from robotica.guardia_motores import GuardiaConfig, GuardiaMotores
from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend
from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend


class BackendFalso:
    def __init__(self) -> None:
        self.stops = 0
        self.motors_initialized = True
        self.motors_initialized = True

    def stop(self) -> None:
        self.stops += 1


class GuardiaMotoresTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.heartbeat = Path(self.tmp.name) / "control.hb"
        self.log = Path(self.tmp.name) / "guardia.log"
        self.backend = BackendFalso()

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def guardia(self, alive: bool = True, now: float = 10.0) -> GuardiaMotores:
        return GuardiaMotores(GuardiaConfig(42, self.heartbeat, self.log), self.backend,
                              process_alive=lambda _: alive, clock=lambda: now)

    def test_no_pelea_con_proceso_vivo_y_latido_fresco(self) -> None:
        self.heartbeat.write_text("9.7\n", encoding="ascii")
        result = self.guardia().check_once()
        self.assertEqual(result.reason, "HEARTBEAT_FRESH")
        self.assertEqual(self.backend.stops, 0)

    def test_para_si_el_proceso_ha_muerto(self) -> None:
        result = self.guardia(alive=False).check_once()
        self.assertTrue(result.stopped)
        self.assertEqual(result.reason, "PROCESS_DEAD")
        self.assertEqual(self.backend.stops, 1)
        self.assertIn("PROCESS_DEAD", self.log.read_text(encoding="utf-8"))

    def test_para_si_el_latido_esta_viejo(self) -> None:
        self.heartbeat.write_text("9.4\n", encoding="ascii")
        result = self.guardia().check_once()
        self.assertTrue(result.stopped)
        self.assertEqual(result.reason, "HEARTBEAT_STALE")
        self.assertEqual(self.backend.stops, 1)

    def test_un_latido_ilegible_falla_cerrado(self) -> None:
        self.heartbeat.write_text("no-numero", encoding="ascii")
        self.assertEqual(self.guardia().check_once().reason, "HEARTBEAT_INVALID")
        self.assertEqual(self.backend.stops, 1)

    def test_backend_sin_motores_inicializados_falla_y_no_registra_parada(self) -> None:
        guardia = GuardiaMotores(GuardiaConfig(42, self.heartbeat, self.log), RobotHatV4MotionBackend(),
                                 process_alive=lambda _: False, clock=lambda: 10.0)
        result = guardia.check_once()
        self.assertFalse(result.stopped)
        self.assertTrue(result.reason.startswith("STOP_FAILED"))
        self.assertFalse(self.log.exists())

    def test_main_esta_bloqueada_sin_flag_experimental(self) -> None:
        self.assertEqual(guardia_motores.main(["--pid", "1", "--heartbeat", "x", "--registro", "y", "--backend", "robot-hat-v4"]), 2)

    def test_no_carga_modulos_arbitrarios(self) -> None:
        with self.assertRaises(ValueError):
            guardia_motores._load_backend("os:system")

    def test_script_se_niega_sin_flag(self) -> None:
        try:
            done = subprocess.run(["sh", "scripts/guardia_motores.sh", "--pid", "1"], capture_output=True, text=True)
        except FileNotFoundError:
            self.skipTest("sh no disponible")
        self.assertEqual(done.returncode, 2)
        self.assertIn("BLOQUEADA", done.stderr)

    def test_backend_sin_motores_inicializados_falla_y_no_registra_parada(self) -> None:
        guardia = GuardiaMotores(GuardiaConfig(42, self.heartbeat, self.log), RobotHatV4MotionBackend(),
                                 process_alive=lambda _: False, clock=lambda: 10.0)
        result = guardia.check_once()
        self.assertFalse(result.stopped)
        self.assertTrue(result.reason.startswith("STOP_FAILED"))
        self.assertFalse(self.log.exists())

    def test_main_esta_bloqueada_sin_flag_experimental(self) -> None:
        self.assertEqual(guardia_motores.main(["--pid", "1", "--heartbeat", "x", "--registro", "y", "--backend", "robot-hat-v4"]), 2)

    def test_no_carga_modulos_arbitrarios(self) -> None:
        with self.assertRaises(ValueError):
            guardia_motores._load_backend("os:system")

    def test_script_se_niega_sin_flag(self) -> None:
        try:
            done = subprocess.run(["sh", "scripts/guardia_motores.sh", "--pid", "1"], capture_output=True, text=True)
        except FileNotFoundError:
            self.skipTest("sh no disponible")
        self.assertEqual(done.returncode, 2)
        self.assertIn("BLOQUEADA", done.stderr)
