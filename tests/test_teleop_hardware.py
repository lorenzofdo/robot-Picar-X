from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest

from robotica.teleop import TeleopLimits
from robotica.teleop_hardware import SimulatedMandoWorld, build_hardware_controller, build_simulated_controller

FAST = TeleopLimits(accel_per_s=100.0)


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now


class SimulatedWorldTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = FakeClock()
        self.world = SimulatedMandoWorld(wall_cm=100.0, cm_per_s=40.0, monotonic=self.clock)

    def test_distance_drops_when_advancing_and_rises_in_reverse(self) -> None:
        self.assertEqual(self.world.read_distance(), 100.0)
        self.world.drive_forward(0.5)
        self.clock.now = 1.0
        self.assertAlmostEqual(self.world.read_distance(), 80.0)
        self.world.drive_backward(0.5)
        self.clock.now = 2.0
        self.assertAlmostEqual(self.world.read_distance(), 100.0)

    def test_wall_is_never_crossed_and_stop_halts(self) -> None:
        self.world.drive_forward(1.0)
        self.clock.now = 60.0
        self.assertGreater(self.world.read_distance(), 0.0)
        self.world.drive_backward(1.0)
        self.clock.now = 61.0
        self.world.stop()
        before = self.world.read_distance()
        self.clock.now = 70.0
        self.assertEqual(self.world.read_distance(), before)

    def test_steering_is_recorded_and_centered(self) -> None:
        self.world.set_steering(12.0)
        self.assertEqual(self.world.steering_deg, 12.0)
        self.world.center()
        self.assertEqual(self.world.steering_deg, 0.0)


class SimulatedControllerTests(unittest.TestCase):
    def test_drives_until_obstacle_blocks_then_reverses(self) -> None:
        clock = FakeClock()
        ctl = build_simulated_controller(limits=FAST, monotonic=clock)
        self.assertTrue(ctl.submit_drive(1.0, 0.0, 1.0, client_id="t").accepted)
        for _ in range(400):
            clock.now += 0.05
            ctl.submit_drive(1.0, 0.0, 1.0, client_id="t")
            ctl.tick()
        snap = ctl.snapshot()
        # La ralentización proporcional converge hacia los 20 cm: se queda parado justo antes.
        self.assertLessEqual(snap["distancia_cm"], 22.0)
        self.assertGreater(snap["distancia_cm"], 15.0)
        self.assertEqual(snap["velocidad"], 0.0)
        ctl.submit_drive(-1.0, 0.0, 1.0, client_id="t")
        clock.now += 0.05
        ctl.tick()
        self.assertLess(ctl.snapshot()["velocidad"], 0.0)
        ctl.close()

    def test_snapshot_is_json_safe_and_close_is_idempotent(self) -> None:
        ctl = build_simulated_controller()
        ctl.tick()
        json.dumps(ctl.snapshot(), allow_nan=False)
        ctl.close()
        ctl.close()

    def test_does_not_import_sdk(self) -> None:
        build_simulated_controller().close()
        self.assertNotIn("robot_hat", sys.modules)


class HardwareControllerTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.run_dir = Path(self._tmp.name)
        (self.run_dir / "ctl").mkdir()

    def build(self, **overrides):
        args = dict(ultrasonido=("D2", "D3"), servo_direccion="P1", offset_direccion=0.0, pan_channel=None,
                    tilt_channel=None, run_dir=self.run_dir, sin_supervisor_autorizado_por=None,
                    limits=FAST, cliff=False)
        args.update(overrides)
        return build_hardware_controller(**args)

    def test_construction_is_lazy_about_the_sdk(self) -> None:
        sys.modules.pop("robot_hat", None)
        ctl, close = self.build(sin_supervisor_autorizado_por="prueba")
        self.assertNotIn("robot_hat", sys.modules)
        close()
        close()
        self.assertTrue(ctl.snapshot()["modo"] == "MANDO")

    def test_supervisor_is_required_by_default(self) -> None:
        ctl, close = self.build()
        try:
            reply = ctl.submit_drive(1.0, 0.0, 1.0, client_id="a")
            self.assertFalse(reply.accepted)
            self.assertTrue(reply.reason.startswith("SUPERVISOR: "))
        finally:
            close()

    def test_supervisor_ok_accepts_orders(self) -> None:
        from robotica.heartbeat import boot_clock

        (self.run_dir / "supervisor.hb").write_text(f"{boot_clock():.3f}\n", encoding="ascii")
        ctl, close = self.build()
        try:
            self.assertTrue(ctl.submit_drive(1.0, 0.0, 1.0, client_id="a").accepted)
        finally:
            close()

    def test_authorized_without_supervisor_skips_the_check(self) -> None:
        ctl, close = self.build(sin_supervisor_autorizado_por="ana")
        try:
            self.assertTrue(ctl.submit_drive(1.0, 0.0, 1.0, client_id="a").accepted)
        finally:
            close()

    def test_arm_failure_aborts_when_supervisor_is_required(self) -> None:
        with self.assertRaises(RuntimeError):
            self.build(run_dir=self.run_dir / "no-existe")

    def test_missing_calibration_with_cliff_fails_loudly(self) -> None:
        with self.assertRaises(RuntimeError):
            self.build(sin_supervisor_autorizado_por="ana", cliff=True,
                       calibracion_grises=self.run_dir / "no.json")

    def test_arm_file_is_created_and_removed_on_close(self) -> None:
        armed = self.run_dir / "ctl" / "armed"
        _, close = self.build(sin_supervisor_autorizado_por="ana")
        self.assertTrue(armed.exists())
        close()
        self.assertFalse(armed.exists())


if __name__ == "__main__":
    unittest.main()
