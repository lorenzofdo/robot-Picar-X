"""MANDO con ultrasonido lento (sin eco, 0,2-0,7 s por lectura): el hilo de control no se bloquea."""

from __future__ import annotations

import threading
import time
import unittest

import test_teleop as base
from robotica.stop_arbiter import StopArbiter
from robotica.teleop import TeleopController, TeleopLimits
from test_teleop_hardening import wait_until

SLOW_READ_S = 0.6


class SlowSensor:
    """Lector falso: tarda ``delay`` y devuelve ``value``; cuenta lecturas y solapes."""

    def __init__(self, delay: float, value: float | None = None) -> None:
        self.delay, self.value = delay, value
        self.calls = 0
        self.active = 0
        self.max_active = 0
        self._lock = threading.Lock()

    def __call__(self) -> float | None:
        with self._lock:
            self.calls += 1
            self.active += 1
            self.max_active = max(self.max_active, self.active)
        try:
            time.sleep(self.delay)
            return self.value
        finally:
            with self._lock:
                self.active -= 1


def real_controller(case: base.TeleopBase, read, **kwargs) -> TeleopController:
    return TeleopController(
        motion=case.motion, steering=case.steering, camera_servo=case.camera, arbiter=StopArbiter(),
        read_distance=read, limits=TeleopLimits(accel_per_s=100.0), **kwargs)


class SlowUltrasonicTests(base.TeleopBase):
    def test_slow_reader_does_not_trip_watchdog_and_steering_and_reverse_work(self) -> None:
        sensor = SlowSensor(SLOW_READ_S)
        ctl = real_controller(self, sensor)
        ctl.start()
        try:
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                reply = ctl.submit_drive(-1.0, 0.5, 1.0, client_id="a")
                self.assertTrue(reply.accepted, reply.reason)
                time.sleep(0.05)
            self.assertIsNone(ctl._arbiter.latched)
            self.assertIn(("back", 0.35), self.motion.calls)
            self.assertIn(15.0, self.steering.angles)
            self.assertTrue(ctl.snapshot()["conducible"])
        finally:
            ctl.close()

    def test_forward_is_limited_to_blind_speed_without_distance(self) -> None:
        sensor = SlowSensor(SLOW_READ_S)
        ctl = real_controller(self, sensor)
        ctl.start()
        try:
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                self.assertTrue(ctl.submit_drive(1.0, 0.0, 1.0, client_id="a").accepted)
                time.sleep(0.05)
            forwards = [c[1] for c in self.motion.calls if c[0] == "fwd"]
            self.assertTrue(forwards)
            self.assertLessEqual(max(forwards), 0.25)
            self.assertIsNone(ctl._arbiter.latched)
        finally:
            ctl.close()

    def test_blind_expired_speed_after_blind_limit(self) -> None:
        started = threading.Event()
        release = threading.Event()

        def hung() -> float:
            started.set()
            release.wait(5.0)
            return 100.0

        ctl = TeleopController(
            motion=self.motion, steering=self.steering, camera_servo=self.camera, arbiter=self.arbiter,
            read_distance=hung, limits=TeleopLimits(accel_per_s=100.0), monotonic=self.clock)
        ctl._start_sensors()
        try:
            self.assertTrue(started.wait(1.0))
            for _ in range(80):  # 4 s sin lectura
                ctl.submit_drive(1.0, 0.0, 1.0, client_id="a")
                self.clock.advance(0.05)
                ctl.tick()
            self.assertEqual(self.motion.last_drive(), ("fwd", 0.15))
        finally:
            release.set()
            ctl._stop_sensors()

    def test_reader_never_overlaps_reads_when_hung(self) -> None:
        sensor = SlowSensor(1.0)
        ctl = real_controller(self, sensor)
        ctl.start()
        try:
            time.sleep(0.6)
            self.assertEqual(sensor.calls, 1)
            self.assertEqual(sensor.max_active, 1)
        finally:
            ctl.close()

    def test_old_reading_counts_as_blind_after_hold(self) -> None:
        release = threading.Event()
        calls: list[int] = []

        def once_then_hang() -> float:
            calls.append(1)
            if len(calls) > 1:
                release.wait(5.0)
            return 12.0

        ctl = TeleopController(
            motion=self.motion, steering=self.steering, camera_servo=self.camera, arbiter=self.arbiter,
            read_distance=once_then_hang, limits=TeleopLimits(accel_per_s=100.0), monotonic=self.clock)
        ctl._start_sensors()
        try:
            self.assertTrue(wait_until(lambda: len(calls) >= 2))
            self.clock.advance(0.05)
            ctl.tick()
            self.assertEqual(ctl.snapshot()["distancia_cm"], 12.0)
            self.clock.advance(0.6)  # la lectura supera distance_hold_s (0,5 s)
            ctl.tick()
            self.assertIsNone(ctl.snapshot()["distancia_cm"])
        finally:
            release.set()
            ctl._stop_sensors()

    def test_tick_does_not_wait_for_slow_reader(self) -> None:
        ctl = real_controller(self, SlowSensor(SLOW_READ_S))
        ctl._start_sensors()
        try:
            began = time.monotonic()
            ctl.tick()
            ctl.tick()
            self.assertLess(time.monotonic() - began, 0.2)
        finally:
            ctl._stop_sensors()

    def test_stale_cliff_reading_blocks_forward_but_not_reverse(self) -> None:
        release = threading.Event()
        ctl = TeleopController(
            motion=self.motion, steering=self.steering, camera_servo=self.camera, arbiter=self.arbiter,
            read_distance=lambda: 100.0, cliff_check=lambda: release.wait(5.0) and None,
            limits=TeleopLimits(accel_per_s=100.0), monotonic=self.clock)
        ctl._start_sensors()
        try:
            ctl.submit_drive(1.0, 0.0, 1.0, client_id="a")
            self.clock.advance(0.05)
            ctl.tick()
            self.assertIsNone(self.motion.last_drive())
            ctl.submit_drive(-1.0, 0.0, 1.0, client_id="a")
            self.clock.advance(0.05)
            ctl.tick()
            self.assertEqual(self.motion.last_drive()[0], "back")
        finally:
            release.set()
            ctl._stop_sensors()


class HungControlThreadStillTripsTests(base.TeleopBase):
    def test_really_hung_control_thread_trips_watchdog(self) -> None:
        ctl = real_controller(self, lambda: 100.0)
        release = threading.Event()
        entered = threading.Event()

        def hung_tick() -> None:
            entered.set()
            release.wait(5.0)

        ctl.tick = hung_tick  # type: ignore[method-assign]
        ctl.start()
        try:
            self.assertTrue(entered.wait(1.0))
            time.sleep(0.45)  # más que WATCHDOG_MIN_S
            reply = ctl.submit_drive(1.0, 0.0, 1.0, client_id="a")
            self.assertEqual((reply.accepted, reply.reason), (False, "CONTROL_COLGADO"))
            self.assertIsNotNone(ctl._arbiter.latched)
        finally:
            release.set()
            ctl.close()


if __name__ == "__main__":
    unittest.main()
