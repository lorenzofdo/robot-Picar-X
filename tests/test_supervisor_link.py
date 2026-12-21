"""Pruebas de supervisor_link.py con directorios temporales; funcionan en Windows."""

import tempfile
import unittest
from pathlib import Path

from robotica.supervisor_link import SupervisorState, check_supervisor, read_latch


class SupervisorLinkTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def write_beat(self, value):
        (self.dir / "supervisor.hb").write_text(f"{value}\n")

    def test_ready_with_fresh_heartbeat_and_no_latch(self):
        self.write_beat(100.0)
        state = check_supervisor(self.dir, clock=lambda: 100.4)
        self.assertEqual(state, SupervisorState(True, "supervisor activo"))

    def test_not_ready_without_heartbeat_file(self):
        state = check_supervisor(self.dir, clock=lambda: 1.0)
        self.assertFalse(state.ready)
        self.assertIn("ausente", state.reason)

    def test_not_ready_with_stale_heartbeat(self):
        self.write_beat(100.0)
        state = check_supervisor(self.dir, max_age_s=1.0, clock=lambda: 101.5)
        self.assertFalse(state.ready)
        self.assertIn("no es reciente", state.reason)

    def test_not_ready_with_latch_even_if_heartbeat_fresh(self):
        self.write_beat(100.0)
        (self.dir / "stop.latch").write_text("BOTON_USR 2026-01-01T00:00:00\n")
        state = check_supervisor(self.dir, clock=lambda: 100.1)
        self.assertFalse(state.ready)
        self.assertIn("BOTON_USR", state.reason)

    def test_not_ready_with_garbage_heartbeat(self):
        (self.dir / "supervisor.hb").write_text("basura")
        self.assertFalse(check_supervisor(self.dir, clock=lambda: 1.0).ready)

    def test_not_ready_with_heartbeat_far_in_the_future(self):
        self.write_beat(500.0)
        self.assertFalse(check_supervisor(self.dir, clock=lambda: 100.0).ready)

    def test_ignores_supervisor_heartbeat_forged_in_ctl(self):
        # ctl es escribible por el control: un supervisor.hb ahí no cuenta.
        (self.dir / "ctl").mkdir()
        (self.dir / "ctl" / "supervisor.hb").write_text("100.0\n")
        state = check_supervisor(self.dir, clock=lambda: 100.1)
        self.assertFalse(state.ready)
        self.assertIn("ausente", state.reason)

    def test_read_latch(self):
        self.assertIsNone(read_latch(self.dir))
        (self.dir / "stop.latch").write_text("BOOT 2026-01-01\n")
        self.assertEqual(read_latch(self.dir), "BOOT 2026-01-01")
        (self.dir / "stop.latch").write_text("")
        self.assertEqual(read_latch(self.dir), "(sin motivo)")

    def test_state_is_frozen(self):
        with self.assertRaises(Exception):
            SupervisorState(True, "x").ready = False  # type: ignore[misc]


if __name__ == "__main__":
    unittest.main()
