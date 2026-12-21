"""Endurecimiento del controlador MANDO (revisión de seguridad): parada fiable, vigilancia, cierre."""

from __future__ import annotations

import threading
import time
import unittest

import test_teleop as base
from robotica.stop_arbiter import StopSource
from robotica.teleop import TeleopController, TeleopLimits
from robotica.teleop_safety import DistanceTracker, HardwareBusy, HardwareGate


def wait_until(condition, timeout: float = 2.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.005)
    return condition()


def stops(motion: base.FakeMotion) -> int:
    return sum(1 for call in motion.calls if call[0] == "stop")


class StopRetryTests(base.TeleopBase):
    def flaky_stop(self, failures: int) -> list[int]:
        attempts = [0]
        original = self.motion.stop

        def stop() -> None:
            attempts[0] += 1
            if attempts[0] <= failures:
                raise OSError("i2c")
            original()
        self.motion.stop = stop  # type: ignore[method-assign]
        return attempts

    def test_failed_stop_in_request_stop_is_retried_every_tick(self) -> None:
        self.drive(1.0)
        self.step(n=2)
        attempts = self.flaky_stop(failures=3)
        reply = self.ctl.request_stop("boton")  # 2 intentos (fuera y dentro del lock), ambos fallan
        self.assertTrue(reply.accepted)
        self.assertIn("fallo al parar", reply.reason)
        self.assertEqual(attempts[0], 2)
        self.step()  # tercer intento: falla (la parada sigue sin confirmar)
        self.assertEqual(attempts[0], 3)
        self.assertEqual(stops(self.motion), 0)
        self.step()  # cuarto intento: funciona
        self.assertEqual(attempts[0], 4)
        self.assertEqual(stops(self.motion), 1)
        self.step(n=3)  # ya confirmado: no se reenvía en cada tick
        self.assertEqual(attempts[0], 4)
        self.assertEqual(self.ctl.snapshot()["velocidad"], 0.0)

    def test_failed_stop_in_fail_safe_is_retried(self) -> None:
        self.motion.fail = True
        self.drive(1.0)
        attempts = self.flaky_stop(failures=3)
        self.step()  # drive_forward lanza -> fail_safe: los stops fallan
        self.assertTrue(self.arbiter())
        self.assertEqual(stops(self.motion), 0)
        self.step(n=4)
        self.assertGreaterEqual(stops(self.motion), 1)
        self.assertGreater(attempts[0], 3)

    def test_periodic_stop_resend_while_idle(self) -> None:
        self.step(0.05, n=4)  # 0,2 s: nada que reenviar
        self.assertEqual(stops(self.motion), 0)
        self.step(0.05, n=20)  # 1,2 s en total
        self.assertGreaterEqual(stops(self.motion), 2)
        self.assertLessEqual(stops(self.motion), 3)

    def test_periodic_stop_also_while_latched(self) -> None:
        self.ctl.request_stop("x")
        before = stops(self.motion)
        self.step(0.1, n=12)
        self.assertGreaterEqual(stops(self.motion), before + 2)


class WatchdogTests(base.TeleopBase):
    def test_run_base_exception_latches_and_stops(self) -> None:
        def boom() -> None:
            raise SystemExit("muerte del hilo")

        self.ctl.tick = boom  # type: ignore[method-assign]
        self.ctl.start()
        self.assertTrue(wait_until(self.arbiter))
        self.assertIs(self.arbiter.latched.source, StopSource.INTERNAL_ERROR)
        self.assertGreaterEqual(stops(self.motion), 1)
        self.ctl.close()

    def test_stale_tick_latches_and_rejects(self) -> None:
        ctl = self.make(TeleopLimits(loop_hz=0.5))
        ctl.start()  # el hilo espera 2 s antes del primer tick
        try:
            self.clock.advance(10.0)
            reply = ctl.submit_drive(1.0, 0.0, 1.0, client_id="a")
            self.assertEqual((reply.accepted, reply.reason), (False, "CONTROL_COLGADO"))
            self.assertEqual(self.arbiter.latched.reason, "CONTROL_COLGADO")
            self.assertIs(self.arbiter.latched.source, StopSource.INTERNAL_ERROR)
            self.assertGreaterEqual(stops(self.motion), 1)
            snap = ctl.snapshot()
            self.assertFalse(snap["conducible"])
            self.assertEqual(snap["bloqueo"], "CONTROL_COLGADO")
        finally:
            ctl.close()

    def test_snapshot_alone_detects_stale_thread(self) -> None:
        ctl = self.make(TeleopLimits(loop_hz=0.5))
        ctl.start()
        self.clock.advance(10.0)
        self.assertFalse(ctl.snapshot()["conducible"])
        self.assertTrue(self.arbiter())
        ctl.close()

    def test_healthy_thread_is_not_flagged(self) -> None:
        ctl = self.make(TeleopLimits(loop_hz=0.5))
        ctl.start()
        self.assertTrue(ctl.snapshot()["conducible"])
        ctl.close()


class BlockedControlThreadTests(base.TeleopBase):
    """El hilo de control se queda dentro de set_steering (con el lock de estado y el de la HAT)."""

    def setUp(self) -> None:
        super().setUp()
        self.release = threading.Event()
        self.entered = threading.Event()

        def hang(deg: float) -> None:
            self.entered.set()
            self.release.wait(5.0)
        self.steering.set_steering = hang  # type: ignore[method-assign]
        self.ctl = self.make(TeleopLimits(loop_hz=200.0))
        self.drive(1.0, 0.5)
        self.ctl.start()
        self.assertTrue(self.entered.wait(2.0))

    def tearDown(self) -> None:
        self.release.set()
        self.ctl.close()

    def test_request_stop_reaches_motors_before_waiting_for_state_lock(self) -> None:
        started = time.monotonic()
        reply = self.ctl.request_stop("boton")
        self.assertTrue(reply.accepted)
        self.assertGreaterEqual(stops(self.motion), 1)
        self.assertLess(time.monotonic() - started, 1.5)
        self.assertTrue(self.arbiter())

    def test_close_stops_motors_before_joining_thread(self) -> None:
        closer = threading.Thread(target=self.ctl.close)
        closer.start()
        try:
            self.assertTrue(wait_until(lambda: stops(self.motion) >= 1, 1.0))
            self.assertTrue(self.entered.is_set() and not self.release.is_set())  # el hilo sigue colgado
        finally:
            self.release.set()
            closer.join(5.0)
        self.assertFalse(closer.is_alive())


class HardwareLockTests(base.TeleopBase):
    def blocking_camera(self) -> tuple[threading.Event, threading.Event]:
        entered, release = threading.Event(), threading.Event()

        def set_pan(deg: float) -> None:
            entered.set()
            release.wait(5.0)
        self.camera.set_pan = set_pan  # type: ignore[method-assign]
        return entered, release

    def test_stop_does_not_wait_for_camera(self) -> None:
        entered, release = self.blocking_camera()
        mover = threading.Thread(target=self.ctl.submit_camera, args=(10.0, 5.0))
        mover.start()
        try:
            self.assertTrue(entered.wait(2.0))
            started = time.monotonic()
            self.ctl.request_stop("x")
            self.assertLess(time.monotonic() - started, 1.0)
            self.assertGreaterEqual(stops(self.motion), 1)
        finally:
            release.set()
            mover.join(5.0)

    def test_tick_does_not_hang_while_camera_moves(self) -> None:
        entered, release = self.blocking_camera()
        mover = threading.Thread(target=self.ctl.submit_camera, args=(10.0, 5.0))
        mover.start()
        try:
            self.assertTrue(entered.wait(2.0))
            self.drive(1.0)
            started = time.monotonic()
            self.step()
            self.assertLess(time.monotonic() - started, 1.0)
            self.assertIsNone(self.motion.last_drive())  # orden de avance omitida, no colgada
            self.assertFalse(self.arbiter())  # y no es un fallo
        finally:
            release.set()
            mover.join(5.0)

    def test_gate_urgent_runs_even_if_busy(self) -> None:
        gate = HardwareGate()
        hold, done = threading.Event(), threading.Event()
        threading.Thread(target=lambda: gate.call(lambda: (done.set(), hold.wait(2.0))), daemon=True).start()
        self.assertTrue(done.wait(1.0))
        with self.assertRaises(HardwareBusy):
            gate.call(lambda: None, timeout=0.02)
        ran: list[int] = []
        gate.call(lambda: ran.append(1), urgent=True, timeout=0.02)
        self.assertEqual(ran, [1])
        hold.set()


class SensorsOutsideLockTests(base.TeleopBase):
    def test_sensor_reads_do_not_hold_the_state_lock(self) -> None:
        results: list[bool] = []
        holder: list[TeleopController] = []

        def free_lock() -> bool:
            probe = threading.Thread(target=holder[0].snapshot)
            probe.start()
            probe.join(0.3)
            return not probe.is_alive()

        def reader() -> float:
            results.append(free_lock())
            return 100.0

        def cliff() -> None:
            results.append(free_lock())

        def supervisor() -> tuple[bool, str]:
            results.append(free_lock())
            return True, "OK"

        ctl = TeleopController(motion=self.motion, steering=self.steering, camera_servo=self.camera,
                               arbiter=self.arbiter, read_distance=reader, cliff_check=cliff,
                               supervisor_ready=supervisor, monotonic=self.clock)
        holder.append(ctl)
        self.clock.advance(0.05)
        ctl.tick()
        self.assertEqual(len(results), 3)
        self.assertTrue(all(results), results)


class DistanceHoldTests(base.TeleopBase):
    def test_close_obstacle_keeps_blocking_briefly_when_reading_drops(self) -> None:
        self.distance = 15.0
        self.drive(1.0)
        self.step(0.05)
        self.distance = None
        self.drive(1.0)
        self.step(0.2)
        self.assertEqual(self.ctl.snapshot()["bloqueo"], "OBSTACULO")
        self.assertIsNone(self.motion.last_drive())
        self.drive(1.0)
        self.step(0.2)
        self.drive(1.0)
        self.step(0.2)  # ya pasaron 0,6 s desde la última lectura válida: modo ciego
        self.assertEqual(self.motion.last_drive(), ("fwd", 0.25))

    def test_slow_zone_restriction_is_held(self) -> None:
        self.distance = 32.5
        self.drive(1.0)
        self.step(0.05, n=3)
        self.distance = None
        self.drive(1.0)
        self.step(0.2)
        self.assertAlmostEqual(self.motion.last_drive()[1], 0.3)

    def test_blind_mode_lasts_three_seconds_then_creeps(self) -> None:
        self.distance = None
        speeds: dict[int, float] = {}
        for n in range(1, 81):
            self.drive(1.0)
            self.step(0.05)
            speeds[n] = self.motion.last_drive()[1]
        self.assertEqual(speeds[20], 0.25)  # 1 s
        self.assertEqual(speeds[80], 0.15)  # 4 s
        self.assertEqual(self.ctl.snapshot()["bloqueo"], "SIN_DISTANCIA")

    def test_valid_reading_restores_blind_budget(self) -> None:
        self.distance = None
        for _ in range(70):
            self.drive(1.0)
            self.step(0.05)
        self.distance = 100.0
        self.drive(1.0)
        self.step(0.05)
        self.assertEqual(self.motion.last_drive(), ("fwd", 0.6))

    def test_tracker_unit(self) -> None:
        tracker = DistanceTracker(hold_s=0.5, blind_limit_s=3.0)
        self.assertEqual(tracker.update(40.0, 0.0), 40.0)
        self.assertEqual(tracker.update(None, 0.4), 40.0)
        self.assertIsNone(tracker.update(None, 0.6))
        self.assertFalse(tracker.blind_expired(2.9))
        self.assertTrue(tracker.blind_expired(3.0))


class SeqTests(base.TeleopBase):
    def test_stale_sequence_numbers_are_discarded_per_client(self) -> None:
        self.assertTrue(self.ctl.submit_drive(1.0, 0.0, 1.0, client_id="a", seq=5).accepted)
        for old in (5, 4, 0):
            reply = self.ctl.submit_drive(0.0, 0.0, 1.0, client_id="a", seq=old)
            self.assertEqual((reply.accepted, reply.reason), (False, "ORDEN_ANTIGUA"))
        self.assertTrue(self.ctl.submit_drive(0.0, 0.0, 1.0, client_id="a", seq=6).accepted)
        self.clock.advance(2.5)
        self.assertTrue(self.ctl.submit_drive(1.0, 0.0, 1.0, client_id="b", seq=1).accepted)

    def test_seq_is_optional_and_validated(self) -> None:
        self.assertTrue(self.ctl.submit_drive(1.0, 0.0, 1.0, client_id="a").accepted)
        for bad in (-1, True, 1.5, "3", 2 ** 60):
            reply = self.ctl.submit_drive(1.0, 0.0, 1.0, client_id="a", seq=bad)  # type: ignore[arg-type]
            self.assertEqual(reply.reason, "VALOR_INVALIDO", bad)


class RearmTests(base.TeleopBase):
    def test_remote_rearm_refused_for_internal_error_and_supervisor(self) -> None:
        for source in (StopSource.INTERNAL_ERROR, StopSource.SUPERVISOR):
            self.arbiter.request(source, "x")
            reply = self.ctl.rearm(confirmed_by="ana")
            self.assertEqual((reply.accepted, reply.reason), (False, "REARME_LOCAL_REQUERIDO"))
            self.assertTrue(self.arbiter())
            self.arbiter.rearm(confirmed_by="local")

    def test_backend_failure_cannot_be_rearmed_remotely_even_after_panel_latch(self) -> None:
        self.ctl.request_stop("boton")
        self.arbiter.rearm(confirmed_by="local")
        self.motion.fail = True
        self.drive(1.0)
        self.step()  # fallo del motor -> fail_safe
        self.assertEqual(self.ctl.rearm(confirmed_by="ana").reason, "REARME_LOCAL_REQUERIDO")

    def test_panel_stop_can_still_be_rearmed(self) -> None:
        self.ctl.request_stop("boton")
        self.assertTrue(self.ctl.rearm(confirmed_by="ana").accepted)


class CloseOrderTests(base.TeleopBase):
    def test_close_retries_stop_and_still_parks_camera(self) -> None:
        attempts = [0]

        def stop() -> None:
            attempts[0] += 1
            raise OSError("i2c")
        self.motion.stop = stop  # type: ignore[method-assign]
        self.ctl.close()
        self.assertGreaterEqual(attempts[0], 3)
        self.assertEqual(self.camera.parked, 1)
        self.assertGreaterEqual(self.steering.centered, 1)

    def test_closed_controller_answers_cerrado(self) -> None:
        self.ctl.close()
        self.assertEqual(self.drive(1.0).reason, "CERRADO")
        self.assertEqual(self.ctl.submit_camera(1.0, 1.0).reason, "CERRADO")


if __name__ == "__main__":
    unittest.main()
