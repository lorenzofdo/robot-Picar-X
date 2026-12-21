from __future__ import annotations

import threading
import unittest

from robotica.control_bus import MAX_PENDING_STARTS, ControlBus
from robotica.stop_arbiter import StopArbiter, StopSource


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


class StopArbiterTests(unittest.TestCase):
    def test_first_request_latches_and_later_ones_do_not_replace_it(self):
        arbiter = StopArbiter(monotonic=Clock())
        self.assertFalse(arbiter())
        arbiter.request(StopSource.PANEL, "PANEL_STOP")
        arbiter.request(StopSource.LINK_LOST, "LINK")
        self.assertTrue(arbiter())
        self.assertEqual(arbiter.latched.source, StopSource.PANEL)
        self.assertEqual(len(arbiter.history()), 2)

    def test_invalid_input_still_latches(self):
        arbiter = StopArbiter()
        arbiter.request("no-es-fuente", "")  # type: ignore[arg-type]
        self.assertTrue(arbiter())
        self.assertEqual(arbiter.latched.source, StopSource.INTERNAL_ERROR)
        self.assertEqual(arbiter.latched.reason, "UNSPECIFIED")

    def test_broken_clock_still_latches(self):
        def broken() -> float:
            raise OSError("reloj")

        arbiter = StopArbiter(monotonic=broken)
        arbiter.request(StopSource.PANEL, "X")
        self.assertTrue(arbiter())

    def test_rearm_requires_named_confirmation(self):
        arbiter = StopArbiter()
        arbiter.request(StopSource.PANEL, "X")
        self.assertFalse(arbiter.rearm(confirmed_by=" "))
        self.assertTrue(arbiter())
        self.assertTrue(arbiter.rearm(confirmed_by="operador"))
        self.assertFalse(arbiter())

    def test_concurrent_requests_keep_single_latch(self):
        arbiter = StopArbiter()
        threads = [threading.Thread(target=arbiter.request, args=(StopSource.PANEL, str(i))) for i in range(20)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        self.assertTrue(arbiter())
        self.assertEqual(len(arbiter.history()), 20)


class ControlBusTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = Clock()
        self.arbiter = StopArbiter(monotonic=self.clock)
        self.bus = ControlBus(arbiter=self.arbiter, monotonic=self.clock)

    def test_stop_latches_immediately_even_with_invalid_id(self):
        reply = self.bus.submit_stop("<script>")
        self.assertTrue(reply.accepted)
        self.assertTrue(self.arbiter())
        self.assertEqual(self.arbiter.latched.reason, "PANEL_STOP")

    def test_start_is_queued_and_validated(self):
        self.assertFalse(self.bus.submit_start("con espacios").accepted)
        self.assertTrue(self.bus.submit_start("abc-1").accepted)
        requests = self.bus.take_start_requests()
        self.assertEqual([r.intent_id for r in requests], ["abc-1"])
        self.assertEqual(self.bus.take_start_requests(), ())
        self.assertFalse(self.arbiter())

    def test_pending_starts_are_bounded(self):
        for index in range(MAX_PENDING_STARTS):
            self.assertTrue(self.bus.submit_start(f"id{index}").accepted)
        self.assertFalse(self.bus.submit_start("extra").accepted)

    def test_heartbeat_age(self):
        self.assertIsNone(self.bus.heartbeat_age())
        self.bus.heartbeat()
        self.clock.now += 0.4
        self.assertAlmostEqual(self.bus.heartbeat_age(), 0.4)

    def test_publish_returns_copy(self):
        self.bus.publish({"mission_phase": "ACTIVE"})
        copy = self.bus.latest()
        copy["mission_phase"] = "X"
        self.assertEqual(self.bus.latest()["mission_phase"], "ACTIVE")


    def test_ack_rejected_when_mission_does_not_expect_it(self):
        reply = self.bus.post_ack(self.clock.now)
        self.assertEqual((reply.accepted, reply.reason), (False, "NOTHING_TO_ACK"))
        self.assertFalse(self.bus.take_ack())

    def test_ack_is_accepted_once_and_consumed(self):
        self.bus.expect_ack(True)
        self.assertFalse(self.bus.take_ack())  # nadie ha reconocido todavía
        reply = self.bus.post_ack(self.clock.now)
        self.assertEqual((reply.accepted, reply.reason), (True, "ACK_QUEUED"))
        self.assertTrue(self.bus.take_ack())
        self.assertFalse(self.bus.take_ack())
        self.assertEqual(self.bus.post_ack(self.clock.now).reason, "NOTHING_TO_ACK")

    def test_ack_does_not_touch_stop_latch(self):
        self.bus.expect_ack(True)
        self.bus.post_ack(self.clock.now)
        self.assertFalse(self.arbiter())

    def test_withdrawing_expectation_discards_pending_ack(self):
        self.bus.expect_ack(True)
        self.bus.post_ack(self.clock.now)
        self.bus.expect_ack(False)
        self.bus.expect_ack(True)
        self.assertFalse(self.bus.take_ack())


class ReleaseIfOnlyTests(unittest.TestCase):
    def test_releases_only_when_every_request_since_is_of_that_source(self):
        from robotica.stop_arbiter import StopArbiter, StopSource
        arbiter = StopArbiter()
        arbiter.request(StopSource.LINK_LOST, "a")
        arbiter.request(StopSource.LINK_LOST, "b")
        self.assertTrue(arbiter.release_if_only(StopSource.LINK_LOST, 0, confirmed_by="panel:x"))
        self.assertFalse(arbiter())

    def test_concurrent_panel_stop_is_never_erased(self):
        from robotica.stop_arbiter import StopArbiter, StopSource
        arbiter = StopArbiter()
        arbiter.request(StopSource.LINK_LOST, "a")
        arbiter.request(StopSource.PANEL, "PANEL_STOP:p")
        self.assertFalse(arbiter.release_if_only(StopSource.LINK_LOST, 0, confirmed_by="panel:x"))
        self.assertTrue(arbiter())

    def test_other_latched_source_or_no_name_is_refused(self):
        from robotica.stop_arbiter import StopArbiter, StopSource
        arbiter = StopArbiter()
        arbiter.request(StopSource.PANEL, "p")
        self.assertFalse(arbiter.release_if_only(StopSource.LINK_LOST, 0, confirmed_by="x"))
        arbiter2 = StopArbiter()
        arbiter2.request(StopSource.LINK_LOST, "a")
        self.assertFalse(arbiter2.release_if_only(StopSource.LINK_LOST, 0, confirmed_by=" "))


if __name__ == "__main__":
    unittest.main()
