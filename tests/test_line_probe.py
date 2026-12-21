"""Pruebas de la sonda de línea; lector simulado, sin hardware ni SDK."""

import io
import json
from pathlib import Path
import sys
import tempfile
import unittest

from robotica import line_probe
from robotica.grayscale_calibration import save_calibration
from robotica.line_probe import LineProbeSession, arrow, format_live, summarize
from test_line_follow import make_calibration, mark_readings, readings


class FakeTime:
    def __init__(self):
        self.now = 0.0

    def clock(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def feed(session, samples, start=0.0, dt=0.1):
    return [session.step(g, round(start + i * dt, 3)) for i, g in enumerate(samples)]


class SessionTests(unittest.TestCase):
    def test_classification_and_steer_shown(self):
        session = LineProbeSession(make_calibration())
        rec = feed(session, [readings(0.0, 0.0, 1.0)])[0]
        self.assertEqual(rec["classes"], ["SUELO", "SUELO", "LINEA"])
        self.assertEqual(rec["state"], "FOLLOWING")
        self.assertGreater(rec["steer_deg"], 0)
        self.assertEqual(arrow(rec["steer_deg"]), "→")
        self.assertIn("→", format_live(rec))

    def test_left_and_straight_arrows(self):
        left = LineProbeSession(make_calibration()).step(readings(1.0, 0.0, 0.0), 0.0)
        self.assertEqual(arrow(left["steer_deg"]), "←")
        straight = LineProbeSession(make_calibration()).step(readings(0.0, 1.0, 0.0), 0.0)
        self.assertEqual(arrow(straight["steer_deg"]), "↑")

    def test_mark_mode_when_calibration_has_mark(self):
        self.assertEqual(LineProbeSession(make_calibration(True)).station_mode.value, "MARK")
        self.assertEqual(LineProbeSession(make_calibration(False)).station_mode.value, "OFF")

    def test_resets_after_line_lost(self):
        session = LineProbeSession(make_calibration())
        recs = feed(session, [readings(0, 0, 0)] * 10)
        self.assertEqual(recs[-1]["reason"], "LINE_LOST_TIMEOUT")
        recs += feed(session, [readings(0, 1, 0)] * 15, start=1.0)
        self.assertEqual(recs[-1]["state"], "FOLLOWING")

    def test_station_shown_then_reset(self):
        session = LineProbeSession(make_calibration())
        recs = feed(session, [mark_readings()] * 6)
        self.assertEqual(recs[-1]["state"], "STATION")
        later = feed(session, [readings(0, 1, 0)] * 14, start=0.6)
        self.assertEqual(later[0]["state"], "STATION")  # se sigue mostrando 1 s
        self.assertEqual(later[-1]["state"], "FOLLOWING")


class SummaryTests(unittest.TestCase):
    def test_percentages_losses_stations(self):
        session = LineProbeSession(make_calibration())
        recs = feed(session, [readings(0, 1, 0)] * 10)
        recs += feed(session, [readings(0, 0, 0)] * 8, start=1.0)
        recs += feed(session, [mark_readings()] * 5, start=3.0)
        s = summarize(recs)
        self.assertEqual(s["samples"], len(recs))
        self.assertEqual(s["line_losses"], 1)
        self.assertEqual(s["stations"], 1)
        self.assertGreater(s["on_line_pct"], 30)
        self.assertLess(s["on_line_pct"], 100)
        self.assertEqual(len(s["sensors"]), 3)

    def test_margin_warning_for_weak_sensor(self):
        recs = []
        for i in range(20):
            on = i % 2 == 0
            r = readings(0.0, 1.0 if on else 0.0, 0.0)
            # el derecho (A2, suelo 400, línea 1300) casi no cambia entre suelo y línea
            r = (r[0], r[1], 400.0 + (3.0 if on else 0.0) + (i % 3))
            recs.append(LineProbeSession(make_calibration()).step(r, i * 0.1))
        warnings = [w for w in summarize(recs)["warnings"] if "derecho" in w]
        self.assertTrue(warnings)

    def test_margin_warning_text(self):
        floor = [400.0 + (i % 5) * 20 for i in range(10)]
        line = [440.0 + (i % 5) * 20 for i in range(10)]
        margin = line_probe._observed_margin(floor, line)
        self.assertLess(margin, 3.0)
        by_class = {"SUELO": floor, "LINEA": line}
        text = line_probe._sensor_warnings("derecho", by_class, margin)[0]
        self.assertIn("casi no distingue línea de suelo: margen", text)

    def test_empty(self):
        self.assertEqual(summarize([])["samples"], 0)
        self.assertEqual(line_probe.format_summary(summarize([])), ["Sin muestras."])


class CliTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.cal = str(Path(self.tmp.name) / "cal.json")
        save_calibration(self.cal, make_calibration())
        self.log = str(Path(self.tmp.name) / "sub" / "log.jsonl")

    def run_main(self, extra, reader, duration="2"):
        t, out = FakeTime(), io.StringIO()
        code = line_probe.main(["--calibracion", self.cal, "--registro", self.log, "--hz", "10",
                                "--duracion-s", duration, *extra], reader=reader, clock=t.clock,
                               sleep=t.sleep, stdout=out, mission_check=lambda: None)
        return code, out.getvalue()

    def test_full_run_logs_and_summarizes(self):
        code, out = self.run_main(["--cableado-verificado"], lambda: readings(0, 1, 0))
        self.assertEqual(code, 0)
        rows = [json.loads(x) for x in Path(self.log).read_text(encoding="utf-8").splitlines()]
        self.assertAlmostEqual(len(rows), 20, delta=1)
        self.assertIn("Muestras:", out)
        self.assertIn("Tiempo sobre la línea", out)

    def test_ctrl_c_exits_clean(self):
        calls = []

        def reader():
            calls.append(1)
            if len(calls) > 3:
                raise KeyboardInterrupt
            return readings(0, 1, 0)

        code, out = self.run_main(["--cableado-verificado"], reader)
        self.assertEqual(code, 0)
        self.assertIn("Muestras: 3", out)

    def test_channels_mismatch_is_error(self):
        with self.assertRaises(SystemExit) as ctx:
            self.run_main(["--cableado-verificado", "--grises", "A0,A1,A3"], lambda: readings(0, 1, 0))
        self.assertEqual(ctx.exception.code, 2)

    def test_bad_channels_and_hz(self):
        with self.assertRaises(SystemExit):
            self.run_main(["--cableado-verificado", "--grises", "A0,A0,A1"], lambda: readings(0, 1, 0))
        with self.assertRaises(SystemExit):
            line_probe.main(["--calibracion", self.cal, "--hz", "50", "--cableado-verificado"])

    def test_without_wiring_flag_does_not_touch_hat(self):
        before = {m for m in sys.modules if m.startswith("robot_hat")}
        with self.assertRaises(SystemExit) as ctx:
            line_probe.main(["--calibracion", self.cal])
        self.assertEqual(ctx.exception.code, 2)
        self.assertEqual({m for m in sys.modules if m.startswith("robot_hat")}, before)
        self.assertFalse(Path(self.log).exists())

    def test_invalid_reading_counted(self):
        code, out = self.run_main(["--cableado-verificado"], lambda: (None, None, None), duration="1")
        self.assertEqual(code, 0)
        self.assertIn("lectura inválida", out)


class MissionGuardTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.run_dir = Path(self.tmp.name)
        (self.run_dir / "ctl").mkdir()

    def detect(self, service=False, process=False, now=100.0):
        return line_probe.detect_running_mission(
            self.run_dir, service_active=lambda: service, process_running=lambda: process, clock=lambda: now)

    def test_nothing_running(self):
        self.assertIsNone(self.detect())

    def test_service_active(self):
        self.assertIn("uax-mision.service", self.detect(service=True))

    def test_armed_file(self):
        (self.run_dir / "ctl" / "armed").write_text("x 1\n", encoding="ascii")
        self.assertIn("armed", self.detect())

    def test_heartbeat_fresh_vs_stale_vs_garbage(self):
        hb = self.run_dir / "ctl" / "control.hb"
        hb.write_text("99.500\n", encoding="ascii")
        self.assertIn("control.hb", self.detect())
        hb.write_text("90.000\n", encoding="ascii")
        self.assertIsNone(self.detect())
        hb.write_text("basura", encoding="ascii")
        self.assertIsNone(self.detect())

    def test_process_running(self):
        self.assertIn("robotica.mission_cli", self.detect(process=True))

    def test_main_refuses_with_code_2_before_hat(self):
        cal = str(self.run_dir / "cal.json")
        save_calibration(cal, make_calibration())
        err, built = io.StringIO(), []
        original = line_probe.build_hardware_reader
        line_probe.build_hardware_reader = lambda ch: built.append(ch)
        self.addCleanup(setattr, line_probe, "build_hardware_reader", original)
        real_stderr, sys.stderr = sys.stderr, err
        try:
            code = line_probe.main(["--calibracion", cal, "--cableado-verificado"],
                                   stdout=io.StringIO(), mission_check=lambda: "prueba")
        finally:
            sys.stderr = real_stderr
        self.assertEqual(code, 2)
        self.assertEqual(built, [])
        self.assertIn("Hay una misión en marcha: párala (Ctrl+C o PARADA)", err.getvalue())

    def test_no_bypass_option_and_help_mentions_wheels_in_air(self):
        with self.assertRaises(SystemExit) as ctx:
            line_probe.main(["--ignorar-mision"])
        self.assertEqual(ctx.exception.code, 2)
        self.assertIn("ruedas en el aire", line_probe.EPILOG)


if __name__ == "__main__":
    unittest.main()
