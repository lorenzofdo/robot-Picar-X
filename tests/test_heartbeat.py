"""Pruebas de los latidos en disco (heartbeat.py); funcionan en Windows."""

import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from robotica.heartbeat import HeartbeatWriter, boot_clock, default_control_dir, default_run_dir, request_external_stop


class HeartbeatTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        # En la Pi, ctl lo crea root (uax-mcu-hold); HeartbeatWriter no lo crea.
        self.dir = self.root / "ctl"
        self.dir.mkdir()

    def test_beat_writes_clock_value_atomically(self):
        writer = HeartbeatWriter("control", run_dir=self.root, clock=lambda: 123.456)
        self.assertTrue(writer.beat())
        self.assertEqual(float((self.dir / "control.hb").read_text()), 123.456)
        self.assertEqual([p.name for p in self.dir.iterdir()], ["control.hb"])

    def test_beat_overwrites_previous_value(self):
        times = iter([1.0, 2.5])
        writer = HeartbeatWriter("panel", run_dir=self.root, clock=lambda: next(times))
        writer.beat()
        writer.beat()
        self.assertEqual(float((self.dir / "panel.hb").read_text()), 2.5)

    def test_beat_returns_false_and_logs_once_when_dir_missing(self):
        writer = HeartbeatWriter("control", run_dir=self.root / "no_existe", clock=lambda: 1.0)
        with self.assertLogs("robotica.heartbeat", level="ERROR") as logs:
            self.assertFalse(writer.beat())
            self.assertFalse(writer.beat())
        self.assertEqual(len(logs.records), 1)

    def test_failure_log_resets_after_successful_write(self):
        writer = HeartbeatWriter("panel", run_dir=self.root, clock=lambda: 1.0)
        missing = self.root / "ctl"
        missing.rename(self.root / "ctl_fuera")
        with self.assertLogs("robotica.heartbeat", level="ERROR"):
            self.assertFalse(writer.beat())
        (self.root / "ctl_fuera").rename(missing)
        with self.assertLogs("robotica.heartbeat", level="INFO") as logs:
            self.assertTrue(writer.beat())
        self.assertTrue(any("recuperado" in r.getMessage() for r in logs.records))
        missing.rename(self.root / "ctl_fuera")
        with self.assertLogs("robotica.heartbeat", level="ERROR") as logs:  # un fallo nuevo se vuelve a anotar
            self.assertFalse(writer.beat())
        self.assertEqual(len(logs.records), 1)

    def test_beat_never_raises_if_clock_fails(self):
        def broken():
            raise RuntimeError("reloj roto")
        writer = HeartbeatWriter("control", run_dir=self.root, clock=broken)
        with self.assertLogs("robotica.heartbeat", level="ERROR"):
            self.assertFalse(writer.beat())

    def test_invalid_names_rejected(self):
        for bad in ("", "Control", "con trol", "../x", "a" * 17, "c1", "control.hb"):
            with self.subTest(name=bad), self.assertRaises(ValueError):
                HeartbeatWriter(bad, run_dir=self.root)

    def test_arm_and_disarm(self):
        writer = HeartbeatWriter("control", run_dir=self.root, clock=lambda: 7.0)
        self.assertTrue(writer.arm())
        self.assertEqual((self.dir / "armed").read_text().split()[:2], ["control", "7.000"])
        self.assertTrue(writer.disarm())
        self.assertFalse((self.dir / "armed").exists())
        self.assertTrue(writer.disarm())

    def test_writes_only_under_ctl_and_never_in_root(self):
        writer = HeartbeatWriter("control", run_dir=self.root, clock=lambda: 1.0)
        writer.beat()
        writer.arm()
        self.assertEqual(writer.path, self.root / "ctl" / "control.hb")
        self.assertEqual([p.name for p in self.root.iterdir()], ["ctl"])

    def test_does_not_create_ctl_when_missing(self):
        root = self.root / "otra"
        root.mkdir()
        writer = HeartbeatWriter("control", run_dir=root, clock=lambda: 1.0)
        with self.assertLogs("robotica.heartbeat", level="ERROR"):
            self.assertFalse(writer.beat())
        self.assertFalse(writer.arm())
        self.assertFalse((root / "ctl").exists())

    def test_default_control_dir_is_ctl_under_run_dir(self):
        with mock.patch.dict(os.environ, {"UAX_RUN_DIR": str(self.root)}):
            self.assertEqual(default_control_dir(), self.root / "ctl")

    def test_default_run_dir_uses_environment(self):
        with mock.patch.dict(os.environ, {"UAX_RUN_DIR": str(self.root)}):
            self.assertEqual(default_run_dir(), self.root)
        env = {k: v for k, v in os.environ.items() if k != "UAX_RUN_DIR"}
        with mock.patch.dict(os.environ, env, clear=True):
            self.assertEqual(default_run_dir(), Path("/run/uax-robot"))

    def test_request_external_stop_writes_sanitized_reason_in_ctl(self):
        self.assertTrue(request_external_stop("ENCLAVE: x;y/z " + "a" * 100, run_dir=self.root))
        text = (self.dir / "stop.request").read_text().strip()
        self.assertRegex(text, r"^[A-Za-z0-9_:-]{1,64}$")
        self.assertEqual(len(text), 64)
        self.assertEqual([p.name for p in self.dir.iterdir()], ["stop.request"])

    def test_request_external_stop_empty_reason_and_missing_ctl(self):
        self.assertTrue(request_external_stop("", run_dir=self.root))
        self.assertEqual((self.dir / "stop.request").read_text().strip(), "SIN_MOTIVO")
        with self.assertLogs("robotica.heartbeat", level="ERROR"):
            self.assertFalse(request_external_stop("X", run_dir=self.root / "no_existe"))

    def test_request_external_stop_confirmed_adds_marker(self):
        self.assertTrue(request_external_stop("LINK_LOST", run_dir=self.root, confirmada=True))
        self.assertEqual((self.dir / "stop.request").read_text(), "confirmada LINK_LOST\n")

    def test_request_external_stop_defaults_to_unconfirmed(self):
        self.assertTrue(request_external_stop("LINK_LOST", run_dir=self.root))
        self.assertEqual((self.dir / "stop.request").read_text(), "LINK_LOST\n")
        self.assertTrue(request_external_stop("confirmada x", run_dir=self.root))
        self.assertEqual((self.dir / "stop.request").read_text(), "confirmada_x\n")

    def test_boot_clock_is_monotonic_number(self):
        first = boot_clock()
        self.assertGreaterEqual(boot_clock(), first)



class ConcurrentBeatTests(unittest.TestCase):
    @unittest.skipIf(os.name == "nt", "os.replace concurrente no es atómico en Windows; el robot es Linux")
    def test_simultaneous_beats_do_not_collide(self):
        import tempfile
        import threading
        from robotica.heartbeat import HeartbeatWriter
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "ctl").mkdir()
            writer = HeartbeatWriter("panel", run_dir=Path(tmp))
            results = []

            def beat_many():
                for _ in range(200):
                    results.append(writer.beat())

            threads = [threading.Thread(target=beat_many) for _ in range(4)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
            self.assertTrue(all(results))
            leftovers = [p.name for p in (Path(tmp) / "ctl").iterdir() if p.name.endswith(".tmp")]
            self.assertEqual(leftovers, [])


class ArmedOwnershipTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / "ctl").mkdir()
        self.armed = self.root / "ctl" / "armed"

    def writer(self, mode, pid):
        return HeartbeatWriter("control", run_dir=self.root, clock=lambda: 5.0, mode=mode, pid=pid)

    def test_arm_records_name_time_pid_and_mode(self):
        self.writer("mision", 111).arm()
        self.assertEqual(self.armed.read_text(encoding="ascii"), "control 5.000 111 mision\n")

    def test_disarm_by_owner_removes_armed(self):
        writer = self.writer("mision", 111)
        writer.arm()
        self.assertTrue(writer.disarm())
        self.assertFalse(self.armed.exists())

    def test_disarm_by_other_pid_keeps_armed(self):
        self.writer("mision", 111).arm()
        self.assertTrue(self.writer("mando", 222).disarm())
        self.assertTrue(self.armed.exists())
        self.assertIn("111 mision", self.armed.read_text(encoding="ascii"))

    def test_disarm_legacy_armed_without_pid_removes(self):
        self.armed.write_text("control 1.000\n", encoding="ascii")
        self.assertTrue(self.writer("mando", 222).disarm())
        self.assertFalse(self.armed.exists())

    def test_disarm_without_armed_is_ok(self):
        self.assertTrue(self.writer("mando", 222).disarm())


if __name__ == "__main__":
    unittest.main()
