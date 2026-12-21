"""Pruebas de FloorWatch, FloorObservation y RouteResidueDetector (reloj y sleep inyectados)."""
import threading
import time
import unittest
from dataclasses import replace

from robotica.camera_grabber import FakeGrabber, Frame
from robotica.floor_hazard import HazardLevel
from robotica.floor_scan import ScanConfig, ScanPattern
from robotica.floor_watch import (Classification, FloorObservation, FloorWatch, RouteResidueDetector,
                                  WatchConfig, WatchHealth, classification_from_scores)


def solid(value=120):
    return Frame(32, 24, bytes([value]) * (32 * 24 * 3))


class Clock:
    def __init__(self):
        self.now = 100.0
        self.sleeps = []

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        self.now += seconds


class FakeServo:
    def __init__(self, fail=False):
        self.calls = []
        self.fail = fail

    def set_pan(self, degrees):
        if self.fail:
            raise RuntimeError("servo")
        self.calls.append(("pan", degrees))

    def set_tilt(self, degrees):
        if self.fail:
            raise RuntimeError("servo")
        self.calls.append(("tilt", degrees))

    def park(self):
        self.calls.append(("park",))


def clean(_frame):
    return Classification("sin_residuo", 0.95)


def make(frames=None, classify=clean, servo=None, speed=None, cfg=None, clock=None, pattern=None):
    clock = clock or Clock()
    servo = servo or FakeServo()
    grabber = FakeGrabber(frames if frames is not None else [solid()])
    watch = FloorWatch(servo, grabber, classify, pattern or ScanPattern(), cfg or WatchConfig(),
                       clock.monotonic, speed_source=speed, sleep=clock.sleep)
    return watch, servo, grabber, clock


def obs(at=100.0, cat="plastico", conf=0.9, error=None):
    return FloorObservation(at, 0.0, -30.0, conf, cat, 0.1, 120.0, error)


class StepTests(unittest.TestCase):
    def test_step_moves_servo_waits_settle_captures_and_publishes(self):
        watch, servo, grabber, clock = make()
        result = watch.step()
        self.assertEqual(servo.calls, [("tilt", -30.0), ("pan", -30.0)])
        self.assertEqual(clock.sleeps, [0.2])
        self.assertEqual(grabber.grab_calls, 1)
        self.assertIs(watch.latest(), result)
        self.assertEqual((result.pan_deg, result.tilt_deg, result.category), (-30.0, -30.0, "sin_residuo"))
        self.assertEqual(result.residue_conf, 0.0)
        self.assertTrue(result.usable)

    def test_observation_is_immutable(self):
        watch, *_ = make()
        with self.assertRaises(Exception):
            watch.step().category = "x"  # type: ignore[misc]

    def test_scan_advances_through_pan_positions(self):
        watch, servo, *_ = make()
        pans = [watch.step().pan_deg for _ in range(5)]
        self.assertEqual(pans, [-30, 0, 30, 0, -30])

    def test_fast_speed_keeps_pan_zero(self):
        watch, *_ = make(speed=lambda: 0.9)
        self.assertEqual({watch.step().pan_deg for _ in range(4)}, {0.0})

    def test_speed_source_error_is_treated_as_fast(self):
        def boom():
            raise RuntimeError("x")

        watch, *_ = make(speed=boom)
        self.assertEqual(watch.step().pan_deg, 0.0)

    def test_residue_confidence_published(self):
        watch, *_ = make(classify=lambda f: Classification("plastico", 0.88))
        result = watch.step()
        self.assertEqual((result.category, result.residue_conf), ("plastico", 0.88))

    def test_inference_time_measured(self):
        clock = Clock()

        def slow(frame):
            clock.now += 0.5
            return Classification("sin_residuo", 0.9)

        watch, *_ = make(classify=slow, clock=clock)
        self.assertAlmostEqual(watch.step().inference_s, 0.5)

    def test_dark_frame_gives_unusable_observation_without_classifying(self):
        called = []
        watch, *_ = make(frames=[solid(2)], classify=lambda f: called.append(f) or clean(f))
        result = watch.step()
        self.assertEqual(result.error, "IMAGEN_OSCURA")
        self.assertIsNone(result.category)
        self.assertFalse(result.usable)
        self.assertEqual(result.visual_hazard, HazardLevel.WARN)
        self.assertEqual(called, [])

    def test_dark_check_disabled_with_zero_threshold(self):
        watch, *_ = make(frames=[solid(2)], cfg=WatchConfig(dark_threshold=0))
        self.assertTrue(watch.step().usable)

    def test_classifier_exception_is_unusable_observation(self):
        def boom(frame):
            raise ValueError("modelo roto")

        watch, *_ = make(classify=boom)
        with self.assertLogs("robotica.floor_watch", "ERROR"):
            result = watch.step()
        self.assertIn("CLASSIFY_ERROR", result.error)
        self.assertFalse(result.usable)

    def test_none_frame_publishes_nothing(self):
        watch, *_ = make(frames=[None])
        self.assertIsNone(watch.step())
        self.assertIsNone(watch.latest())

    def test_grabber_exception_never_propagates(self):
        watch, *_ = make(frames=[RuntimeError("cam")])
        with self.assertLogs("robotica.floor_watch", "ERROR"):
            self.assertIsNone(watch.step())

    def test_unexpected_error_never_propagates(self):
        watch, *_ = make()
        watch._pattern = None  # provoca AttributeError dentro del paso
        with self.assertLogs("robotica.floor_watch", "ERROR"):
            self.assertIsNone(watch.step())
        self.assertIn("UNEXPECTED", watch.status()["last_error"])

    def test_servo_failure_skips_capture(self):
        watch, servo, grabber, _ = make(servo=FakeServo(fail=True))
        with self.assertLogs("robotica.floor_watch", "ERROR"):
            self.assertIsNone(watch.step())
        self.assertEqual(grabber.grab_calls, 0)

    def test_visual_hazard_recorded_for_shadowed_floor(self):
        dark_ish = Frame(32, 32, bytes([30]) * (32 * 32 * 3))
        watch, *_ = make(frames=[dark_ish], cfg=WatchConfig(dark_threshold=20))
        result = watch.step()
        self.assertEqual(result.visual_hazard, HazardLevel.WARN)
        self.assertTrue(result.usable)


class HealthTests(unittest.TestCase):
    def running(self, watch):
        # simula "en marcha" sin hilo real
        watch._running = True
        return watch

    def test_off_before_start(self):
        watch, *_ = make()
        self.assertEqual(watch.health(), WatchHealth.OFF)

    def test_ok_after_fresh_observation(self):
        watch, *_ = make()
        self.running(watch).step()
        self.assertEqual(watch.health(), WatchHealth.OK)

    def test_stale_before_any_observation(self):
        watch, *_ = make()
        self.assertEqual(self.running(watch).health(), WatchHealth.STALE)

    def test_stale_when_older_than_max_age(self):
        watch, _, _, clock = make()
        self.running(watch).step()
        clock.now += 1.5
        self.assertEqual(watch.health(), WatchHealth.OK)
        clock.now += 0.01
        self.assertEqual(watch.health(), WatchHealth.STALE)

    def test_three_grab_failures_give_no_frames(self):
        watch, *_ = make(frames=[None])
        self.running(watch)
        for _ in range(2):
            watch.step()
        self.assertNotEqual(watch.health(), WatchHealth.NO_FRAMES)
        watch.step()
        self.assertEqual(watch.health(), WatchHealth.NO_FRAMES)

    def test_failures_must_be_consecutive(self):
        watch, *_ = make(frames=[None, None, solid(), None, None])
        self.running(watch)
        for _ in range(5):
            watch.step()
        self.assertNotEqual(watch.health(), WatchHealth.NO_FRAMES)

    def test_three_servo_failures_give_servo_fail_over_no_frames(self):
        watch, *_ = make(servo=FakeServo(fail=True), frames=[None])
        self.running(watch)
        with self.assertLogs("robotica.floor_watch", "ERROR"):
            for _ in range(3):
                watch.step()
        self.assertEqual(watch.health(), WatchHealth.SERVO_FAIL)

    def test_recovers_after_failures(self):
        watch, *_ = make(frames=[None, None, None, solid()])
        self.running(watch)
        for _ in range(4):
            watch.step()
        self.assertEqual(watch.health(), WatchHealth.OK)

    def test_slow_inference_flags_slow_then_recovers(self):
        clock = Clock()
        delays = iter([0.31, 0.1])

        def classify(frame):
            clock.now += next(delays)
            return Classification("sin_residuo", 0.9)

        watch, *_ = make(classify=classify, clock=clock)
        self.running(watch).step()
        self.assertEqual(watch.health(), WatchHealth.SLOW)
        watch.step()
        self.assertEqual(watch.health(), WatchHealth.OK)

    def test_inference_exactly_at_limit_is_not_slow(self):
        clock = Clock()

        def classify(frame):
            clock.now += 0.25
            return Classification("sin_residuo", 0.9)

        watch, *_ = make(classify=classify, clock=clock, cfg=WatchConfig(slow_inference_s=0.25))
        self.running(watch).step()
        self.assertEqual(watch.health(), WatchHealth.OK)

    def test_dark_images_never_count_as_ok_data(self):
        watch, _, _, clock = make(frames=[solid(1)])
        self.running(watch).step()
        self.assertEqual(watch.health(), WatchHealth.STALE)

    def test_status_is_json_friendly_dict(self):
        import json
        watch, *_ = make()
        self.running(watch).step()
        status = watch.status()
        json.dumps(status)
        self.assertEqual(status["health"], "OK")
        self.assertEqual(status["observations"], 1)
        self.assertEqual(status["latest"]["category"], "sin_residuo")

    def test_status_before_data(self):
        status = make()[0].status()
        self.assertEqual((status["health"], status["latest"], status["age_s"]), ("OFF", None, None))

    def test_config_validation(self):
        for kwargs in (dict(max_age_s=0), dict(settle_s=-1), dict(slow_inference_s=float("nan")),
                       dict(failure_limit=0)):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                WatchConfig(**kwargs)


class PauseTests(unittest.TestCase):
    def test_pause_parks_servo_closes_camera_and_reports_off(self):
        watch, servo, grabber, _ = make()
        watch._running = True
        watch.step()
        watch.pause()
        self.assertEqual(servo.calls[-1], ("park",))
        self.assertEqual(grabber.close_calls, 1)
        self.assertEqual(watch.health(), WatchHealth.OFF)

    def test_step_while_paused_does_nothing(self):
        watch, servo, grabber, _ = make()
        watch.pause()
        before = list(servo.calls)
        self.assertIsNone(watch.step())
        self.assertEqual(grabber.grab_calls, 0)
        self.assertEqual(servo.calls, before)

    def test_resume_continues_and_clears_failure_counters(self):
        watch, _, grabber, _ = make(frames=[None, None, None, solid()])
        watch._running = True
        for _ in range(3):
            watch.step()
        watch.pause()
        watch.resume()
        self.assertNotEqual(watch.health(), WatchHealth.NO_FRAMES)
        self.assertIsNotNone(watch.step())

    def test_pause_survives_servo_and_camera_errors(self):
        class Bad:
            def park(self):
                raise RuntimeError("p")

            def close(self):
                raise RuntimeError("c")

        watch = FloorWatch(FakeServo(), FakeGrabber(), clean)
        watch._servo.park = Bad().park
        watch._grabber.close = Bad().close
        with self.assertLogs("robotica.floor_watch", "ERROR"):
            watch.pause()

    def test_old_observation_not_fresh_after_resume_gap(self):
        watch, _, _, clock = make()
        watch._running = True
        first = watch.step()
        watch.pause()
        clock.now += 30
        watch.resume()
        self.assertFalse(first.is_fresh(clock.now, 1.5))
        self.assertEqual(watch.health(), WatchHealth.STALE)


class ThreadSmokeTests(unittest.TestCase):
    def wait_for(self, predicate, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            time.sleep(0.005)
        return False

    def real(self, **kw):
        pattern = ScanPattern(ScanConfig(dwell_s=0.01))
        grabber = FakeGrabber(kw.pop("frames", [solid()]))
        servo = FakeServo()
        watch = FloorWatch(servo, grabber, clean, pattern, WatchConfig(settle_s=0.0))
        return watch, servo, grabber

    def test_start_runs_thread_and_stop_parks_and_closes(self):
        watch, servo, grabber = self.real()
        watch.start()
        self.addCleanup(watch.stop)
        self.assertTrue(self.wait_for(lambda: watch.latest() is not None))
        self.assertEqual(watch.health(), WatchHealth.OK)
        watch.stop()
        self.assertEqual(watch.health(), WatchHealth.OFF)
        self.assertEqual(servo.calls[-1], ("park",))
        self.assertGreaterEqual(grabber.close_calls, 1)
        self.assertEqual([t for t in threading.enumerate() if t.name == "floor-watch"], [])

    def test_double_start_and_double_stop_are_safe(self):
        watch, *_ = self.real()
        watch.start()
        watch.start()
        watch.stop()
        watch.stop()
        self.assertEqual([t for t in threading.enumerate() if t.name == "floor-watch"], [])

    def test_thread_survives_grabber_exceptions(self):
        watch, *_ = self.real(frames=[RuntimeError("x"), RuntimeError("y"), solid()])
        with self.assertLogs("robotica.floor_watch", "ERROR"):
            watch.start()
            self.addCleanup(watch.stop)
            self.assertTrue(self.wait_for(lambda: watch.latest() is not None))

    def test_pause_and_resume_with_running_thread(self):
        watch, servo, grabber = self.real()
        watch.start()
        self.addCleanup(watch.stop)
        self.assertTrue(self.wait_for(lambda: watch.latest() is not None))
        watch.pause()
        calls = grabber.grab_calls
        time.sleep(0.1)
        self.assertEqual(grabber.grab_calls, calls)
        self.assertEqual(watch.health(), WatchHealth.OFF)
        watch.resume()
        self.assertTrue(self.wait_for(lambda: grabber.grab_calls > calls))

    def test_restart_after_stop(self):
        watch, *_ = self.real()
        watch.start()
        watch.stop()
        watch.start()
        self.addCleanup(watch.stop)
        self.assertTrue(self.wait_for(lambda: watch.health() == WatchHealth.OK))


class ObservationTests(unittest.TestCase):
    def test_freshness(self):
        o = obs(at=10.0)
        self.assertTrue(o.is_fresh(11.5, 1.5))
        self.assertFalse(o.is_fresh(11.6, 1.5))
        self.assertFalse(o.is_fresh(9.0, 1.5))  # del futuro: no fiable
        self.assertFalse(obs(at=10.0, error="X").is_fresh(10.0, 1.5))

    def test_to_dict_roundtrip_fields(self):
        data = obs().to_dict()
        self.assertEqual(data["category"], "plastico")
        self.assertEqual(data["visual_hazard"], "NONE")

    def test_classification_from_scores(self):
        result = classification_from_scores({"Plastico": 0.2, " SIN_RESIDUO ": 0.7})
        self.assertEqual((result.category, result.confidence), ("sin_residuo", 0.7))
        with self.assertRaises(ValueError):
            classification_from_scores({})


class RouteResidueDetectorTests(unittest.TestCase):
    def feed(self, det, items):
        for o, now in items:
            det = det.update(o, now)
        return det

    def test_two_fresh_residues_confirm(self):
        det = RouteResidueDetector()
        det = det.update(obs(at=1.0), 1.1)
        self.assertFalse(det.confirmed)
        det = det.update(obs(at=1.5), 1.6)
        self.assertTrue(det.confirmed)
        self.assertEqual(det.category, "plastico")

    def test_same_observation_polled_twice_counts_once(self):
        det = RouteResidueDetector()
        o = obs(at=1.0)
        det = self.feed(det, [(o, 1.0), (o, 1.1), (o, 1.2)])
        self.assertEqual(det.streak, 1)
        self.assertFalse(det.confirmed)

    def test_below_confidence_does_not_count(self):
        det = self.feed(RouteResidueDetector(), [(obs(at=1.0, conf=0.74), 1.0), (obs(at=2.0, conf=0.74), 2.0)])
        self.assertFalse(det.confirmed)

    def test_exact_confidence_counts(self):
        det = self.feed(RouteResidueDetector(), [(obs(at=1.0, conf=0.75), 1.0), (obs(at=2.0, conf=0.75), 2.0)])
        self.assertTrue(det.confirmed)

    def test_clean_observation_resets(self):
        det = self.feed(RouteResidueDetector(), [
            (obs(at=1.0), 1.0), (obs(at=2.0, cat="sin_residuo", conf=0.0), 2.0), (obs(at=3.0), 3.0)])
        self.assertEqual(det.streak, 1)
        self.assertFalse(det.confirmed)

    def test_stale_observation_resets_and_does_not_count(self):
        det = self.feed(RouteResidueDetector(), [(obs(at=1.0), 1.0), (obs(at=2.0), 5.0)])
        self.assertEqual(det.streak, 0)

    def test_missing_observation_resets(self):
        det = self.feed(RouteResidueDetector(), [(obs(at=1.0), 1.0), (None, 1.1), (obs(at=2.0), 2.0)])
        self.assertEqual(det.streak, 1)

    def test_error_observation_resets(self):
        bad = replace(obs(at=2.0), error="IMAGEN_OSCURA", category=None)
        det = self.feed(RouteResidueDetector(), [(obs(at=1.0), 1.0), (bad, 2.0), (obs(at=3.0), 3.0)])
        self.assertFalse(det.confirmed)

    def test_none_category_does_not_count(self):
        det = self.feed(RouteResidueDetector(), [(obs(at=1.0, cat=None), 1.0), (obs(at=2.0, cat=None), 2.0)])
        self.assertFalse(det.confirmed)

    def test_custom_confirmations(self):
        det = RouteResidueDetector(confirmations=3)
        det = self.feed(det, [(obs(at=1.0), 1.0), (obs(at=2.0), 2.0)])
        self.assertFalse(det.confirmed)
        self.assertTrue(det.update(obs(at=3.0), 3.0).confirmed)

    def test_immutable_and_validated(self):
        det = RouteResidueDetector()
        det.update(obs(), 100.0)
        self.assertEqual(det.streak, 0)
        for kwargs in (dict(min_conf=0), dict(min_conf=1.5), dict(confirmations=0)):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                RouteResidueDetector(**kwargs)

    def test_after_confirmation_clean_resets(self):
        det = self.feed(RouteResidueDetector(), [(obs(at=1.0), 1.0), (obs(at=2.0), 2.0)])
        det = det.update(obs(at=3.0, cat="sin_residuo", conf=0.0), 3.0)
        self.assertFalse(det.confirmed)


class CaptureTimeTests(unittest.TestCase):
    def frame_at(self, captured_at):
        return Frame(32, 24, bytes([120]) * (32 * 24 * 3), captured_at)

    def test_freshness_counts_from_the_capture_not_from_the_end_of_inference(self):
        clock = Clock()

        def slow(frame):
            clock.now += 0.4
            return Classification("sin_residuo", 0.9)

        watch, *_ = make(frames=[self.frame_at(clock.now)], classify=slow, clock=clock)
        watch._running = True
        result = watch.step()
        self.assertEqual(result.at_monotonic, 100.0)  # instante de captura (no 100,6)
        self.assertGreaterEqual(result.age(clock.now), 0.6)

    def test_old_frame_makes_the_watch_stale_even_if_inference_just_finished(self):
        clock = Clock()
        watch, *_ = make(frames=[self.frame_at(clock.now - 3.0)], clock=clock)
        watch._running = True
        watch.step()
        self.assertEqual(watch.health(), WatchHealth.STALE)

    def test_frame_without_capture_time_falls_back_to_now(self):
        watch, _, _, clock = make()
        watch._running = True
        self.assertEqual(watch.step().at_monotonic, clock.now)

    def test_future_capture_time_is_ignored(self):
        watch, _, _, clock = make(frames=[self.frame_at(500.0)])
        watch._running = True
        self.assertLessEqual(watch.step().at_monotonic, clock.now)

    def test_sim_and_persistent_grabbers_stamp_frames(self):
        from robotica.camera_grabber import PersistentCamera

        class Cam:
            def capture_array(self):
                return type("A", (), {"tobytes": lambda self: bytes(2 * 2 * 3)})()

        camera = PersistentCamera((2, 2), camera_factory=lambda size: Cam(), clock=lambda: 42.0)
        self.assertEqual(camera.grab().captured_at, 42.0)
        from robotica.simulation import SimConfig, SimFloorGrabber, SimWorld
        grabber = SimFloorGrabber(SimWorld(SimConfig()), clock=lambda: 7.5)
        self.assertEqual(grabber.grab().captured_at, 7.5)


class MotionGateTests(unittest.TestCase):
    def gated(self, allowed):
        clock, servo = Clock(), FakeServo()
        watch = FloorWatch(servo, FakeGrabber([solid()]), clean, ScanPattern(), WatchConfig(),
                           clock.monotonic, sleep=clock.sleep, motion_allowed=lambda: allowed[0])
        watch._running = True
        return watch, servo

    def test_step_does_not_move_the_servo_when_motion_is_not_allowed(self):
        allowed = [False]
        watch, servo = self.gated(allowed)
        self.assertIsNone(watch.step())
        self.assertEqual(servo.calls, [])
        allowed[0] = True
        self.assertIsNotNone(watch.step())
        self.assertTrue(servo.calls)

    def test_a_failing_gate_counts_as_not_allowed(self):
        def boom():
            raise RuntimeError("x")
        watch = FloorWatch(FakeServo(), FakeGrabber([solid()]), clean, motion_allowed=boom)
        watch._running = True
        self.assertIsNone(watch.step())

    def test_pause_does_not_park_when_motion_is_not_allowed_but_stop_always_parks(self):
        allowed = [False]
        watch, servo = self.gated(allowed)
        watch.pause()
        self.assertNotIn(("park",), servo.calls)
        watch.stop()
        self.assertEqual(servo.calls[-1], ("park",))  # aparcado final documentado


class HardwareTimeoutTests(unittest.TestCase):
    def hung_watch(self):
        release = threading.Event()
        entered = threading.Event()

        class HungServo(FakeServo):
            def set_tilt(self, degrees):
                entered.set()
                release.wait(5.0)

        watch = FloorWatch(HungServo(), FakeGrabber([solid()]), clean, io_timeout_s=0.1)
        watch._running = True
        worker = threading.Thread(target=watch.step, daemon=True)
        worker.start()
        self.assertTrue(entered.wait(2.0))
        return watch, release, worker

    def test_pause_does_not_hang_when_the_hardware_is_stuck(self):
        watch, release, worker = self.hung_watch()
        started = time.monotonic()
        try:
            watch.pause()
            self.assertLess(time.monotonic() - started, 1.5)
            self.assertTrue(watch.status()["camera_lost"])
            self.assertIn("IO_TIMEOUT", watch.status()["last_error"])
        finally:
            release.set()
            worker.join(2.0)

    def test_stop_does_not_hang_when_the_hardware_is_stuck(self):
        watch, release, worker = self.hung_watch()
        started = time.monotonic()
        try:
            watch.stop()
            self.assertLess(time.monotonic() - started, 1.5)
            self.assertTrue(watch.status()["camera_lost"])
        finally:
            release.set()
            worker.join(2.0)

    def test_invalid_timeout_is_rejected(self):
        with self.assertRaises(ValueError):
            FloorWatch(FakeServo(), FakeGrabber(), clean, io_timeout_s=0)


if __name__ == "__main__":
    unittest.main()
