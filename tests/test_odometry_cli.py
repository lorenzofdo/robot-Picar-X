"""Opciones --odometria y calibración: validación y montaje (sin robot)."""

from __future__ import annotations

import contextlib
import io
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robotica import mission_cli
from robotica.odometry_tracker import DEFAULT_REFERENCE_CM_S, OdometryTracker

from test_mission_cli import CONFIRMED

SIM = ["--simulado"]


def parse(argv):
    return mission_cli._parser().parse_args(argv)


def validate(argv):
    err = io.StringIO()
    with patch.dict(os.environ, {mission_cli.TOKEN_ENV: "clave-de-prueba-suficientemente-larga"}), \
            contextlib.redirect_stderr(err):
        return mission_cli._validate(parse(argv))


def drive_one_second(tracker: OdometryTracker, clock: list, speed: float) -> float:
    tracker.update(speed, 0.0, True)
    clock[0] += 1.0
    return tracker.update(speed, 0.0, True).distancia_cm


class OptionsTests(unittest.TestCase):
    def test_defaults_leave_odometry_off(self):
        args = parse(CONFIRMED)
        self.assertEqual((args.odometria, args.velocidad_cm_s, args.a_velocidad, args.odometria_calibracion),
                         (False, None, 0.3, None))
        self.assertIsNone(validate(CONFIRMED))
        self.assertIsNone(mission_cli._build_odometry(args))

    def test_odometria_alone_is_valid(self):
        self.assertIsNone(validate([*CONFIRMED, "--odometria"]))

    def test_calibration_options_require_odometria(self):
        self.assertEqual(validate([*CONFIRMED, "--velocidad-cm-s", "7"]), "ODOMETRY_OPTIONS_REQUIRE_ODOMETRIA")
        self.assertEqual(validate([*CONFIRMED, "--odometria-calibracion", "x.txt"]),
                         "ODOMETRY_OPTIONS_REQUIRE_ODOMETRIA")

    def test_measured_speed_and_file_are_mutually_exclusive(self):
        self.assertEqual(validate([*CONFIRMED, "--odometria", "--velocidad-cm-s", "7",
                                   "--odometria-calibracion", "x.txt"]), "ODOMETRY_CALIBRATION_AMBIGUOUS")

    def test_a_velocidad_needs_a_measured_speed(self):
        self.assertEqual(validate([*CONFIRMED, "--odometria", "--a-velocidad", "0.5"]),
                         "A_VELOCIDAD_REQUIRES_VELOCIDAD_CM_S")
        self.assertIsNone(validate([*CONFIRMED, "--odometria", "--velocidad-cm-s", "7", "--a-velocidad", "0.5"]))

    def test_out_of_range_values_are_rejected_by_the_parser(self):
        for flag, value in (("--velocidad-cm-s", "0"), ("--velocidad-cm-s", "1000"), ("--velocidad-cm-s", "nan"),
                            ("--a-velocidad", "0"), ("--a-velocidad", "2")):
            with self.assertRaises(SystemExit, msg=f"{flag} {value}"), contextlib.redirect_stderr(io.StringIO()):
                parse([*CONFIRMED, "--odometria", flag, value])

    def test_calibration_file_must_exist_and_be_valid(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "velocidad_robot.txt"
            args = [*CONFIRMED, "--odometria", "--odometria-calibracion", str(path)]
            self.assertEqual(validate(args), "ODOMETRY_CALIBRATION_INVALID")
            path.write_text("basura\n", encoding="utf-8")
            self.assertEqual(validate(args), "ODOMETRY_CALIBRATION_INVALID")
            path.write_text("8.0\n", encoding="utf-8")
            self.assertIsNone(validate(args))


class BuildTests(unittest.TestCase):
    def build(self, argv, cwd: Path | None = None):
        clock = [0.0]
        with patch.object(mission_cli.time, "monotonic", lambda: clock[0]), patch.object(mission_cli, "_log"):
            if cwd is None:
                tracker = mission_cli._build_odometry(parse(argv))
            else:
                old = Path.cwd()
                os.chdir(cwd)
                try:
                    tracker = mission_cli._build_odometry(parse(argv))
                finally:
                    os.chdir(old)
        return tracker, clock

    def test_measured_speed_scales_linearly(self):
        tracker, clock = self.build([*CONFIRMED, "--odometria", "--velocidad-cm-s", "8", "--a-velocidad", "0.4"])
        self.assertAlmostEqual(drive_one_second(tracker, clock, 0.2), 4.0, places=3)

    def test_file_calibration_is_read_at_thirty_percent(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "v.txt"
            path.write_text("9.0\n", encoding="utf-8")
            tracker, clock = self.build([*CONFIRMED, "--odometria", "--odometria-calibracion", str(path)])
        self.assertAlmostEqual(drive_one_second(tracker, clock, 0.3), 9.0, places=3)

    def test_automatic_lookup_in_datos_then_default_estimate(self):
        with tempfile.TemporaryDirectory() as tmp:
            tracker, clock = self.build([*CONFIRMED, "--odometria"], cwd=Path(tmp))
            self.assertAlmostEqual(drive_one_second(tracker, clock, 0.3), DEFAULT_REFERENCE_CM_S, places=3)
            (Path(tmp) / "datos").mkdir()
            (Path(tmp) / "datos" / "velocidad_robot.txt").write_text("10.0\n", encoding="utf-8")
            tracker, clock = self.build([*CONFIRMED, "--odometria"], cwd=Path(tmp))
            self.assertAlmostEqual(drive_one_second(tracker, clock, 0.3), 10.0, places=3)

    def test_simulation_uses_the_simulated_speed_and_ignores_measured_one(self):
        argv = [*SIM, "--odometria", "--sim-cm-s", "30", "--sim-acelerar", "2", "--velocidad-cm-s", "99"]
        tracker, clock = self.build(argv)
        self.assertAlmostEqual(drive_one_second(tracker, clock, 0.5), 30.0, places=3)  # 0,5 x 30 x 2


if __name__ == "__main__":
    unittest.main()
