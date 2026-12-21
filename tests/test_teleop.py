from __future__ import annotations

import json
import unittest

from robotica.camera_servo import CameraServoError
from robotica.stop_arbiter import StopArbiter
from robotica.teleop import TeleopController, TeleopLimits

SNAPSHOT_KEYS = {"modo", "conducible", "bloqueo", "parada", "velocidad", "acelerador", "direccion_deg",
                 "tope_velocidad", "camara", "distancia_cm", "precipicio", "supervisor", "edad_orden_s",
                 "conductor"}


class FakeClock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


class FakeMotion:
    def __init__(self) -> None:
        self.calls: list[tuple[str, float]] = []
        self.fail = False

    def drive_forward(self, f: float) -> None:
        if self.fail:
            raise RuntimeError("motor roto")
        self.calls.append(("fwd", f))

    def drive_backward(self, f: float) -> None:
        if self.fail:
            raise RuntimeError("motor roto")
        self.calls.append(("back", f))

    def stop(self) -> None:
        self.calls.append(("stop", 0.0))

    def last_drive(self) -> tuple[str, float] | None:
        drives = [c for c in self.calls if c[0] != "stop"]
        return drives[-1] if drives else None


class FakeSteering:
    def __init__(self) -> None:
        self.angles: list[float] = []
        self.centered = 0

    def set_steering(self, deg: float) -> None:
        self.angles.append(deg)

    def center(self) -> None:
        self.centered += 1


class FakeCamera:
    def __init__(self) -> None:
        self.pan: list[float] = []
        self.tilt: list[float] = []
        self.parked = 0
        self.fail = False

    def set_pan(self, deg: float) -> None:
        if self.fail:
            raise CameraServoError("sin servo")
        self.pan.append(deg)

    def set_tilt(self, deg: float) -> None:
        if self.fail:
            raise CameraServoError("sin servo")
        self.tilt.append(deg)

    def park(self) -> None:
        self.parked += 1


class TeleopBase(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = FakeClock()
        self.motion = FakeMotion()
        self.steering = FakeSteering()
        self.camera = FakeCamera()
        self.arbiter = StopArbiter(monotonic=self.clock)
        self.distance: float | None = 100.0
        self.cliff: str | None = None
        self.supervisor = (True, "OK")
        self.beats = 0
        self.ctl = self.make()

    def make(self, limits: TeleopLimits = TeleopLimits(accel_per_s=100.0)) -> TeleopController:
        return TeleopController(
            motion=self.motion, steering=self.steering, camera_servo=self.camera, arbiter=self.arbiter,
            read_distance=lambda: self.distance, cliff_check=lambda: self.cliff,
            supervisor_ready=lambda: self.supervisor, beat=self._beat, limits=limits, monotonic=self.clock)

    def _beat(self) -> None:
        self.beats += 1

    def step(self, dt: float = 0.05, n: int = 1) -> None:
        for _ in range(n):
            self.clock.advance(dt)
            self.ctl.tick()

    def drive(self, throttle: float = 1.0, steering: float = 0.0, speed: float = 1.0, client: str = "a"):
        return self.ctl.submit_drive(throttle, steering, speed, client_id=client)


class DriveTests(TeleopBase):
    def test_forward_is_capped_at_max_speed(self) -> None:
        self.assertTrue(self.drive(1.0, speed=1.0).accepted)
        self.step(n=3)
        self.assertEqual(self.motion.last_drive(), ("fwd", 0.6))

    def test_speed_slider_scales_target(self) -> None:
        self.drive(1.0, speed=0.5)
        self.step(n=3)
        self.assertAlmostEqual(self.motion.last_drive()[1], 0.3)

    def test_reverse_uses_lower_cap(self) -> None:
        self.drive(-1.0, speed=1.0)
        self.step(n=3)
        self.assertEqual(self.motion.last_drive(), ("back", 0.35))
        self.assertLess(self.ctl.snapshot()["velocidad"], 0)

    def test_steering_scales_to_max_degrees(self) -> None:
        self.drive(0.5, steering=-0.5)
        self.step()
        self.assertEqual(self.steering.angles[-1], -15.0)
        self.assertEqual(self.ctl.snapshot()["direccion_deg"], -15.0)

    def test_deadman_stops_after_ttl(self) -> None:
        self.drive(1.0)
        self.step(n=2)
        self.assertEqual(self.motion.calls[-1][0], "fwd")
        self.step(0.5)
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))
        snap = self.ctl.snapshot()
        self.assertEqual(snap["velocidad"], 0.0)
        self.assertEqual(snap["bloqueo"], "SIN_ORDEN")
        self.assertEqual(self.steering.angles[-1], 0.0)

    def test_fresh_order_keeps_driving(self) -> None:
        for _ in range(6):
            self.drive(1.0)
            self.step(0.1)
        self.assertEqual(self.motion.last_drive(), ("fwd", 0.6))
        self.assertNotEqual(self.motion.calls[-1][0], "stop")

    def test_zero_order_stops_immediately(self) -> None:
        self.drive(1.0)
        self.step(n=2)
        self.drive(0.0)
        self.step()
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))

    def test_ramp_limits_acceleration_and_braking_is_immediate(self) -> None:
        ctl = self.make(TeleopLimits(accel_per_s=1.0))
        ctl.submit_drive(1.0, 0.0, 1.0, client_id="a")
        self.clock.advance(0.1)
        ctl.tick()
        self.assertAlmostEqual(self.motion.last_drive()[1], 0.1)
        self.clock.advance(0.1)
        ctl.tick()
        self.assertAlmostEqual(self.motion.last_drive()[1], 0.2)
        ctl.submit_drive(0.0, 0.0, 1.0, client_id="a")
        self.clock.advance(0.05)
        ctl.tick()
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))

    def test_changing_direction_passes_through_zero(self) -> None:
        self.drive(1.0)
        self.step(n=2)
        self.drive(-1.0)
        self.step()
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))
        self.drive(-1.0)
        self.step()
        self.assertEqual(self.motion.calls[-1][0], "back")

    def test_each_tick_beats(self) -> None:
        self.step(n=3)
        self.assertEqual(self.beats, 3)


class InvalidValueTests(TeleopBase):
    def test_non_finite_bool_and_out_of_range_values_are_rejected(self) -> None:
        nan, inf = float("nan"), float("inf")
        bad = [(nan, 0, 1), (1, nan, 1), (1, 0, nan), (inf, 0, 1), (1, -inf, 1), (1, 0, inf),
               (True, 0, 1), (1, False, 1), (1, 0, True), (1.5, 0, 1), (-1.01, 0, 1), (1, 2, 1),
               (1, 0, 1.2), (1, 0, -0.1), ("1", 0, 1), (None, 0, 1)]
        for throttle, steering, speed in bad:
            reply = self.ctl.submit_drive(throttle, steering, speed, client_id="a")  # type: ignore[arg-type]
            self.assertFalse(reply.accepted, (throttle, steering, speed))
            self.assertEqual(reply.reason, "VALOR_INVALIDO")
        self.step(n=2)
        self.assertEqual(self.motion.calls, [])

    def test_empty_client_is_rejected(self) -> None:
        for client in ("", "  ", None):
            self.assertEqual(self.drive(client=client).reason, "VALOR_INVALIDO")  # type: ignore[arg-type]


class ObstacleTests(TeleopBase):
    def test_close_obstacle_blocks_forward_but_not_reverse(self) -> None:
        self.distance = 15.0
        self.drive(1.0)
        self.step(n=3)
        self.assertEqual(self.motion.calls, [])
        self.assertEqual(self.ctl.snapshot()["bloqueo"], "OBSTACULO")
        self.drive(-1.0)
        self.step(n=3)
        self.assertEqual(self.motion.last_drive(), ("back", 0.35))

    def test_slow_zone_reduces_speed_proportionally(self) -> None:
        self.distance = 32.5  # a medio camino entre 20 y 45 cm
        self.drive(1.0)
        self.step(n=3)
        self.assertAlmostEqual(self.motion.last_drive()[1], 0.3)

    def test_obstacle_appearing_while_moving_brakes_immediately(self) -> None:
        self.drive(1.0)
        self.step(n=2)
        self.distance = 10.0
        self.drive(1.0)
        self.step()
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))

    def test_no_distance_limits_to_blind_speed(self) -> None:
        for value in (None, float("nan"), float("inf"), -3.0, 0.0):
            self.motion.calls.clear()
            self.distance = value
            self.drive(1.0)
            self.step(n=3)
            self.assertEqual(self.motion.last_drive(), ("fwd", 0.25), value)
            self.assertEqual(self.ctl.snapshot()["bloqueo"], "SIN_DISTANCIA")
            self.drive(0.0)
            self.step()

    def test_distance_reader_exception_is_blind_not_fatal(self) -> None:
        def boom() -> float:
            raise OSError("sensor")

        ctl = TeleopController(motion=self.motion, steering=self.steering, camera_servo=self.camera,
                               arbiter=self.arbiter, read_distance=boom, monotonic=self.clock,
                               limits=TeleopLimits(accel_per_s=100.0))
        ctl.submit_drive(1.0, 0.0, 1.0, client_id="a")
        self.clock.advance(0.05)
        ctl.tick()
        self.assertEqual(self.motion.last_drive(), ("fwd", 0.25))
        self.assertFalse(self.arbiter())

    def test_reverse_ignores_missing_distance(self) -> None:
        self.distance = None
        self.drive(-1.0)
        self.step(n=3)
        self.assertEqual(self.motion.last_drive(), ("back", 0.35))


class CliffAndSupervisorTests(TeleopBase):
    def test_cliff_blocks_forward_only(self) -> None:
        self.cliff = "CLIFF_DETECTED"
        self.drive(1.0)
        self.step(n=3)
        self.assertEqual(self.motion.calls, [])
        snap = self.ctl.snapshot()
        self.assertEqual((snap["bloqueo"], snap["precipicio"]), ("PRECIPICIO", "CLIFF_DETECTED"))
        self.drive(-1.0)
        self.step(n=3)
        self.assertEqual(self.motion.last_drive()[0], "back")

    def test_cliff_checker_exception_blocks_forward(self) -> None:
        def boom() -> str | None:
            raise RuntimeError("adc")

        ctl = TeleopController(motion=self.motion, steering=self.steering, camera_servo=self.camera,
                               arbiter=self.arbiter, read_distance=lambda: 100.0, cliff_check=boom,
                               monotonic=self.clock)
        ctl.submit_drive(1.0, 0.0, 1.0, client_id="a")
        self.clock.advance(0.05)
        ctl.tick()
        self.assertEqual(self.motion.calls, [])
        self.assertEqual(ctl.snapshot()["bloqueo"], "PRECIPICIO")

    def test_supervisor_not_ready_rejects_and_stops(self) -> None:
        self.drive(1.0)
        self.step(n=2)
        self.supervisor = (False, "supervisor ausente")
        self.step()
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))
        snap = self.ctl.snapshot()
        self.assertEqual((snap["bloqueo"], snap["conducible"]), ("SUPERVISOR", False))
        self.assertEqual(snap["supervisor"], "supervisor ausente")
        reply = self.drive(1.0)
        self.assertFalse(reply.accepted)
        self.assertTrue(reply.reason.startswith("SUPERVISOR: "))

    def test_without_supervisor_callback_is_ok(self) -> None:
        ctl = TeleopController(motion=self.motion, steering=self.steering, camera_servo=self.camera,
                               arbiter=self.arbiter, read_distance=lambda: 100.0, monotonic=self.clock)
        self.assertTrue(ctl.submit_drive(1.0, 0.0, 1.0, client_id="a").accepted)
        self.assertEqual(ctl.snapshot()["supervisor"], "OK")


class DriverTests(TeleopBase):
    def test_other_client_is_rejected_during_lease(self) -> None:
        self.assertTrue(self.drive(client="a").accepted)
        self.clock.advance(1.0)
        reply = self.drive(client="b")
        self.assertEqual((reply.accepted, reply.reason), (False, "OTRO_CONDUCTOR"))
        self.assertEqual(self.ctl.snapshot()["conductor"], "a")

    def test_other_client_takes_over_after_lease(self) -> None:
        self.drive(client="a")
        self.clock.advance(2.1)
        self.assertTrue(self.drive(client="b").accepted)
        self.assertEqual(self.ctl.snapshot()["conductor"], "b")

    def test_driver_keeps_lease_while_sending(self) -> None:
        for _ in range(30):
            self.assertTrue(self.drive(client="a").accepted)
            self.clock.advance(0.1)
        self.assertEqual(self.drive(client="b").reason, "OTRO_CONDUCTOR")

    def test_camera_is_open_to_any_client(self) -> None:
        self.drive(client="a")
        self.assertTrue(self.ctl.submit_camera(10.0, 5.0).accepted)


class StopTests(TeleopBase):
    def test_request_stop_latches_and_blocks_driving(self) -> None:
        self.drive(1.0)
        self.step(n=2)
        reply = self.ctl.request_stop("boton")
        self.assertTrue(reply.accepted)
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))
        snap = self.ctl.snapshot()
        self.assertEqual(snap["parada"], "boton")
        self.assertFalse(snap["conducible"])
        reply = self.drive(1.0)
        self.assertEqual((reply.accepted, reply.reason), (False, "PARADA_ENCLAVADA"))
        self.step(n=3)
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))
        self.assertEqual(self.ctl.snapshot()["velocidad"], 0.0)

    def test_external_latch_stops_motors(self) -> None:
        from robotica.stop_arbiter import StopSource

        self.drive(1.0)
        self.step(n=2)
        self.arbiter.request(StopSource.SUPERVISOR, "externo")
        self.step()
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))

    def test_stop_works_with_blank_reason(self) -> None:
        self.assertTrue(self.ctl.request_stop("").accepted)
        self.assertTrue(self.arbiter())

    def test_rearm_requires_name_and_releases(self) -> None:
        self.ctl.request_stop("x")
        for name in ("", "  ", None):
            self.assertFalse(self.ctl.rearm(confirmed_by=name).accepted)  # type: ignore[arg-type]
        self.assertTrue(self.arbiter())
        self.assertTrue(self.ctl.rearm(confirmed_by="ana").accepted)
        self.assertIsNone(self.ctl.snapshot()["parada"])
        self.step()
        self.assertEqual(self.motion.last_drive(), None)  # no arranca solo
        self.assertTrue(self.drive(1.0).accepted)

    def test_backend_failure_stops_and_latches(self) -> None:
        self.motion.fail = True
        self.drive(1.0)
        self.step()
        self.assertTrue(self.arbiter())
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))
        self.assertIn("INTERNAL_ERROR", self.arbiter.latched.source.value)
        self.assertEqual(self.drive(1.0).reason, "PARADA_ENCLAVADA")

    def test_steering_failure_latches(self) -> None:
        def boom(deg: float) -> None:
            raise RuntimeError("servo")

        self.steering.set_steering = boom  # type: ignore[method-assign]
        self.drive(1.0, 0.5)
        self.step()
        self.assertTrue(self.arbiter())
        self.assertEqual(self.motion.last_drive(), None)


class CameraTests(TeleopBase):
    def test_values_are_clamped_to_limits(self) -> None:
        reply = self.ctl.submit_camera(90.0, -90.0)
        self.assertTrue(reply.accepted)
        self.assertEqual((self.camera.pan[-1], self.camera.tilt[-1]), (35.0, -35.0))
        self.assertEqual(self.ctl.snapshot()["camara"], {"pan": 35.0, "tilt": -35.0})

    def test_invalid_values_rejected(self) -> None:
        for pan, tilt in ((float("nan"), 0), (0, float("inf")), (True, 0), ("1", 0), (None, 0)):
            reply = self.ctl.submit_camera(pan, tilt)  # type: ignore[arg-type]
            self.assertEqual((reply.accepted, reply.reason), (False, "VALOR_INVALIDO"))
        self.assertEqual(self.camera.pan, [])

    def test_servo_error_is_a_rejection(self) -> None:
        self.camera.fail = True
        reply = self.ctl.submit_camera(10.0, 10.0)
        self.assertFalse(reply.accepted)
        self.assertTrue(reply.reason.startswith("CAMARA"))
        self.assertEqual(self.ctl.snapshot()["camara"], {"pan": 0.0, "tilt": 0.0})

    def test_camera_works_while_stopped(self) -> None:
        self.ctl.request_stop("x")
        self.assertTrue(self.ctl.submit_camera(5.0, 5.0).accepted)


class CloseAndSnapshotTests(TeleopBase):
    def test_close_is_idempotent_and_leaves_robot_safe(self) -> None:
        self.drive(1.0, 0.5)
        self.step(n=2)
        self.ctl.close()
        self.ctl.close()
        self.assertEqual(self.motion.calls[-1], ("stop", 0.0))
        self.assertGreaterEqual(self.steering.centered, 1)
        self.assertEqual(self.camera.parked, 1)
        self.assertEqual(self.drive(1.0).accepted, False)

    def test_close_continues_when_each_step_fails(self) -> None:
        def boom() -> None:
            raise RuntimeError("x")

        self.motion.stop = boom  # type: ignore[method-assign]
        self.steering.center = boom  # type: ignore[method-assign]
        self.ctl.close()
        self.assertEqual(self.camera.parked, 1)

    def test_start_runs_thread_and_close_joins(self) -> None:
        ctl = TeleopController(motion=self.motion, steering=self.steering, camera_servo=self.camera,
                               arbiter=self.arbiter, read_distance=lambda: 100.0, beat=self._beat,
                               limits=TeleopLimits(loop_hz=200.0))
        ctl.start()
        ctl.start()
        deadline = __import__("time").monotonic() + 2.0
        while self.beats < 3 and __import__("time").monotonic() < deadline:
            __import__("time").sleep(0.005)
        ctl.close()
        self.assertGreaterEqual(self.beats, 3)
        count = self.beats
        __import__("time").sleep(0.05)
        self.assertEqual(self.beats, count)

    def test_snapshot_has_all_keys_and_is_json_safe(self) -> None:
        self.distance = 52.34
        self.drive(1.0, 0.2, client="movil")
        self.step(n=2)
        snap = self.ctl.snapshot()
        self.assertEqual(set(snap), SNAPSHOT_KEYS)
        json.dumps(snap, allow_nan=False)
        self.assertEqual(snap["modo"], "MANDO")
        self.assertTrue(snap["conducible"])
        self.assertIsNone(snap["bloqueo"])
        self.assertIsNone(snap["parada"])
        self.assertEqual(snap["tope_velocidad"], 0.6)
        self.assertEqual(snap["distancia_cm"], 52.3)
        self.assertEqual(snap["supervisor"], "OK")
        self.assertEqual(snap["conductor"], "movil")
        self.assertAlmostEqual(snap["edad_orden_s"], 0.1)
        self.assertEqual(snap["acelerador"], 1.0)

    def test_snapshot_before_any_tick_is_valid(self) -> None:
        snap = self.ctl.snapshot()
        self.assertEqual(set(snap), SNAPSHOT_KEYS)
        self.assertIsNone(snap["edad_orden_s"])
        self.assertIsNone(snap["distancia_cm"])
        json.dumps(snap, allow_nan=False)


class MinMovingSpeedTests(TeleopBase):
    def lifted(self) -> TeleopController:
        return self.make(TeleopLimits(max_speed=0.3, max_reverse_speed=0.3, min_moving_speed=0.18,
                                      accel_per_s=100.0))

    def test_small_push_starts_at_min_moving_speed(self) -> None:
        self.ctl = self.lifted()
        self.drive(0.05)
        self.step(n=3)
        self.assertGreaterEqual(self.motion.last_drive()[1], 0.18)

    def test_full_push_still_reaches_max(self) -> None:
        self.ctl = self.lifted()
        self.drive(1.0)
        self.step(n=3)
        self.assertAlmostEqual(self.motion.last_drive()[1], 0.3)

    def test_zero_throttle_still_stops(self) -> None:
        self.ctl = self.lifted()
        self.drive(0.0, steering=1.0)
        self.step(n=3)
        self.assertIsNone(self.motion.last_drive())

    def test_reverse_is_lifted_too(self) -> None:
        self.ctl = self.lifted()
        self.drive(-0.05)
        self.step(n=3)
        self.assertEqual(self.motion.last_drive()[0], "back")
        self.assertGreaterEqual(self.motion.last_drive()[1], 0.18)

    def test_obstacle_still_stops(self) -> None:
        self.ctl = self.lifted()
        self.distance = 15.0
        self.drive(0.5)
        self.step(n=3)
        self.assertIsNone(self.motion.last_drive())

    def test_tiny_push_below_deadzone_does_not_move(self) -> None:
        self.ctl = self.lifted()
        self.drive(0.001)
        self.step(n=3)
        self.assertIsNone(self.motion.last_drive())

    def test_min_above_max_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            TeleopLimits(max_speed=0.2, min_moving_speed=0.3)


class LimitsTests(unittest.TestCase):
    def test_invalid_limits_are_rejected(self) -> None:
        for kwargs in ({"max_speed": 0.0}, {"max_speed": 1.5}, {"max_speed": float("nan")},
                       {"command_ttl_s": 0.0}, {"obstacle_stop_cm": 50.0}, {"loop_hz": 0.0},
                       {"pan_limits_deg": (5.0, 1.0)}):
            with self.assertRaises(ValueError, msg=kwargs):
                TeleopLimits(**kwargs)  # type: ignore[arg-type]


if __name__ == "__main__":
    unittest.main()
