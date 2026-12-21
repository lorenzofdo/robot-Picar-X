"""Pruebas de rearm_request.py y de la atención del supervisor (esta última solo POSIX)."""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from robotica.rearm_request import request_rearm, supervisor_state, valid_name

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "deploy" / "supervisor" / "uax-supervisor.sh"
POSIX = os.name == "posix" and shutil.which("sh") is not None
NOW = 1_800_000_000


class RearmRequestTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="uax rearm ")
        self.addCleanup(tmp.cleanup)
        self.run_dir = Path(tmp.name)
        (self.run_dir / "ctl").mkdir()

    def latch(self, text="BOOT 2026-12-15\n"):
        (self.run_dir / "stop.latch").write_text(text)

    def test_valid_request_is_written_with_name_and_epoch(self):
        self.latch()
        self.assertEqual(request_rearm(self.run_dir, "Ana Pérez", now=NOW), (True, "REARM_REQUESTED"))
        text = (self.run_dir / "ctl" / "rearm.request").read_text(encoding="utf-8")
        self.assertEqual(text, f"Ana Pérez\n{NOW}\n")

    def test_invalid_names_are_rejected(self):
        self.latch()
        for name in ("A", "a;rm", "x" * 41, "  ", "--", "Ana\nBea", "Ana$", "", None, 5):
            with self.subTest(name=name):
                self.assertEqual(request_rearm(self.run_dir, name, now=NOW), (False, "INVALID_NAME"))
        self.assertFalse((self.run_dir / "ctl" / "rearm.request").exists())

    def test_not_latched_has_nothing_to_rearm(self):
        self.assertEqual(request_rearm(self.run_dir, "Ana", now=NOW), (False, "NOT_LATCHED"))

    def test_second_request_is_pending_until_it_expires(self):
        self.latch()
        request_rearm(self.run_dir, "Ana", now=NOW)
        self.assertEqual(request_rearm(self.run_dir, "Ana", now=NOW + 3), (False, "REARM_PENDING"))
        self.assertEqual(request_rearm(self.run_dir, "Bea", now=NOW + 11), (True, "REARM_REQUESTED"))

    def test_write_failed_without_ctl(self):
        shutil.rmtree(self.run_dir / "ctl")
        self.latch()
        self.assertEqual(request_rearm(self.run_dir, "Ana", now=NOW), (False, "WRITE_FAILED"))

    def test_state_reports_latch_armed_and_pending(self):
        self.assertEqual(supervisor_state(self.run_dir),
                         {"armed": False, "latched": False, "latch_reason": None, "rearm_pending": False,
                          "panel_rearm_allowed": False})
        self.latch()
        request_rearm(self.run_dir, "Ana")
        state = supervisor_state(self.run_dir)
        self.assertEqual((state["armed"], state["latched"], state["latch_reason"], state["rearm_pending"],
                          state["panel_rearm_allowed"]), (False, True, "BOOT", True, True))
        (self.run_dir / "ctl" / "armed").write_text("control 1.0\n")
        state = supervisor_state(self.run_dir)
        self.assertEqual((state["armed"], state["panel_rearm_allowed"]), (True, False))

    def test_state_unknown_without_run_dir(self):
        state = supervisor_state(self.run_dir / "no existe")
        self.assertEqual(state, {"armed": None, "latched": None, "latch_reason": None, "rearm_pending": False,
                                 "panel_rearm_allowed": False})

    def test_valid_name_helper(self):
        self.assertTrue(valid_name("Núria-Ñ"))
        self.assertFalse(valid_name("12"))
        self.assertFalse(valid_name("Zoë"))
        self.assertFalse(valid_name("Łukasz"))

    def test_any_latch_reason_can_be_rearmed_from_the_panel(self):
        for text, allowed in (("BOOT x", True), ("PARADA_CONFIRMADA:PANEL x", True),
                              ("PARADA_CONFIRMADA:BOTON_USR x", True), ("PARADA_CONFIRMADA: x", True),
                              ("PANEL_SIN_LATIDO edad_ms=3000", True), ("CONTROL_SIN_LATIDO", True),
                              ("ARMED_ANOMALO", True), ("CONTROL_EXIT", True), ("BOTON_USR", True)):
            with self.subTest(text=text):
                self.latch(text)
                self.assertIs(supervisor_state(self.run_dir)["panel_rearm_allowed"], allowed)
                (self.run_dir / "stop.latch").unlink()

    def test_request_accepted_for_link_loss_but_refused_with_mission_armed(self):
        self.latch("PANEL_SIN_LATIDO edad_ms=3000\n")
        self.assertEqual(request_rearm(self.run_dir, "Ana", now=NOW)[0], True)
        (self.run_dir / "ctl" / "rearm.request").unlink()
        self.latch()
        (self.run_dir / "ctl" / "armed").write_text("control 1.0\n")
        self.assertEqual(request_rearm(self.run_dir, "Ana", now=NOW), (False, "MISSION_ARMED"))
        self.assertTrue((self.run_dir / "ctl" / "armed").exists())
        self.assertFalse((self.run_dir / "ctl" / "rearm.request").exists())


FAKE_PINCTRL = '#!/bin/sh\necho "pinctrl $*" >> "$FAKE_CALLS"\nexit 0\n'
FAKE_SYSTEMCTL = '#!/bin/sh\necho "systemctl $*" >> "$FAKE_CALLS"\n[ "$1" = is-active ] && exit 3\nexit 0\n'


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class SupervisorAttendsRequestTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="uax sup rq ")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.run_dir = self.tmp / "run"
        self.ctl = self.run_dir / "ctl"
        self.ctl.mkdir(parents=True)
        self.calls = self.tmp / "calls.txt"
        self.calls.write_text("")
        self.uptime = self.tmp / "uptime"
        self.uptime.write_text("1000.00 1.00\n")
        for name, body in (("pinctrl", FAKE_PINCTRL), ("systemctl", FAKE_SYSTEMCTL)):
            path = self.tmp / name
            path.write_text(body, newline="\n")
            path.chmod(0o755)
        (self.run_dir / "stop.latch").write_text("BOOT 2026\n")
        (self.ctl / "control.hb").write_text("999.500\n")

    def lap(self):
        env = os.environ.copy()
        env.update({"UAX_RUN_DIR": str(self.run_dir), "PINCTRL": str(self.tmp / "pinctrl"),
                    "SYSTEMCTL": str(self.tmp / "systemctl"), "UPTIME_FILE": str(self.uptime),
                    "FAKE_CALLS": str(self.calls), "REARM_SETTLE": "0", "REARM_NOW": str(NOW),
                    "ROOT_UID": str(os.getuid())})
        return subprocess.run(["sh", str(SCRIPT), "--una-vuelta"], env=env, capture_output=True,
                              text=True, timeout=30)

    def put(self, content, mode="w"):
        (self.ctl / "rearm.request").write_text(content, encoding="utf-8")

    def rearmed(self):
        return not (self.run_dir / "stop.latch").exists()

    def test_valid_request_rearms_logs_name_and_deletes_request(self):
        self.put(f"Ana Pérez\n{NOW - 2}\n")
        result = self.lap()
        self.assertTrue(self.rearmed(), result.stderr)
        self.assertIn("Ana Pérez", result.stderr)
        self.assertFalse((self.ctl / "rearm.request").exists())
        self.assertIn("pinctrl set 5 op dh", self.calls.read_text().splitlines())

    def test_expired_request_is_ignored_and_removed(self):
        self.put(f"Ana\n{NOW - 11}\n")
        result = self.lap()
        self.assertFalse(self.rearmed())
        self.assertFalse((self.ctl / "rearm.request").exists())
        self.assertIn("caducada", result.stderr)

    def test_symlink_request_is_not_followed(self):
        target = self.tmp / "otro"
        target.write_text(f"Ana\n{NOW}\n")
        os.symlink(target, self.ctl / "rearm.request")
        self.lap()
        self.assertFalse(self.rearmed())
        self.assertFalse((self.ctl / "rearm.request").is_symlink())
        self.assertTrue(target.exists())

    def test_fifo_request_does_not_block_or_rearm(self):
        os.mkfifo(self.ctl / "rearm.request")
        self.lap()
        self.assertFalse(self.rearmed())

    def test_invalid_names_do_not_rearm(self):
        for bad in ("a;rm -rf /", "A", "Ana$(id)", "x" * 41, "  ", "Ana\nBea"):
            with self.subTest(bad=bad):
                self.put(f"{bad}\n{NOW}\n")
                self.lap()
                self.assertFalse(self.rearmed())
                self.assertFalse((self.ctl / "rearm.request").exists())

    def test_oversized_or_malformed_request_does_not_rearm(self):
        for content in ("Ana\n" + "9" * 300 + "\n", "Ana\n", "Ana\nabc\n", f"Ana\n{NOW}\nextra\n"):
            with self.subTest(content=content[:12]):
                self.put(content)
                self.lap()
                self.assertFalse(self.rearmed())

    def test_stale_control_heartbeat_does_not_rearm(self):
        (self.ctl / "control.hb").write_text("990.000\n")
        self.put(f"Ana\n{NOW}\n")
        result = self.lap()
        self.assertFalse(self.rearmed())
        self.assertIn("control.hb", result.stderr)
        self.assertFalse((self.ctl / "rearm.request").exists())

    def test_missing_control_heartbeat_does_not_rearm(self):
        (self.ctl / "control.hb").unlink()
        self.put(f"Ana\n{NOW}\n")
        self.lap()
        self.assertFalse(self.rearmed())

    def test_panel_confirmed_stop_latch_rearms(self):
        (self.run_dir / "stop.latch").write_text("PARADA_CONFIRMADA:PANEL 2026\n")
        self.put(f"Ana\n{NOW}\n")
        result = self.lap()
        self.assertTrue(self.rearmed(), result.stderr)
        self.assertIn("confirmado por", result.stderr)

    def test_anomalous_or_button_latches_also_rearm_from_the_panel(self):
        for reason in ("PANEL_SIN_LATIDO", "CONTROL_SIN_LATIDO", "ARMED_ANOMALO", "CONTROL_EXIT",
                       "BOTON_USR", "PARADA_CONFIRMADA:BOTON_USR"):
            with self.subTest(reason=reason):
                (self.run_dir / "stop.latch").write_text(f"{reason} 2026\n")
                (self.ctl / "control.hb").write_text("999.500\n")  # el rearme anterior lo consume
                self.put(f"Ana\n{NOW}\n")
                result = self.lap()
                self.assertTrue(self.rearmed(), result.stderr)
                self.assertFalse((self.ctl / "rearm.request").exists())

    def test_armed_present_rejects_and_keeps_armed(self):
        (self.ctl / "armed").write_text("control 1.0\n")
        self.put(f"Ana\n{NOW}\n")
        result = self.lap()
        self.assertFalse(self.rearmed())
        self.assertTrue((self.ctl / "armed").exists())
        self.assertIn("MISSION_ARMED", result.stderr)

    def test_accented_non_spanish_name_does_not_rearm(self):
        self.put(f"Zoë\n{NOW}\n")
        self.lap()
        self.assertFalse(self.rearmed())

    def test_request_without_latch_is_discarded(self):
        (self.run_dir / "stop.latch").unlink()
        self.put(f"Ana\n{NOW}\n")
        result = self.lap()
        self.assertFalse((self.ctl / "rearm.request").exists())
        self.assertNotIn("pinctrl set 5 op dh", self.calls.read_text())
        self.assertIn("no hay parada", result.stderr)


if __name__ == "__main__":
    unittest.main()
