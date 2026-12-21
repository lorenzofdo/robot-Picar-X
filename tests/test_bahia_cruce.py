"""Bahía en «cruce»: banda negra transversal (los tres grises en LÍNEA) en vez de una marca clara.

Cubre la opción --bahia-modo / --bahia-confirmacion-s de mission_cli, la calibración sin marca,
el sello de la evidencia, la condición de «armado» (arrancar encima de la banda no cuenta) y la
pista simulada con la banda negra de ~2 cm al final de la curva.
"""

from __future__ import annotations

import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest import mock

from test_line_e2e_sim_revision import args_for, run_mission_track

from robotica import mission_cli, simulation
from robotica.autonomy import MotionState
from robotica.grayscale_calibration import GrayscaleCalibration, load_calibration, save_calibration
from robotica.line_follow import ALL_LINE_REASON, LineFollowConfig, LineFollowPolicy, LineState, StationMode
from robotica.simulation import SimConfig, Track, write_sim_calibration

CROSS = ("--bahia-modo", "cruce", "--bahia-confirmacion-s", "0.1")


def _calibration_files(tmp: str) -> tuple[Path, Path]:
    """(con marca, sin marca) coherentes con SimWorld."""
    with_mark = Path(tmp) / "con_marca.json"
    calibration = write_sim_calibration(with_mark)
    no_mark = Path(tmp) / "sin_marca.json"
    save_calibration(no_mark, GrayscaleCalibration(*(replace(c, mark=None) for c in calibration.channels)))
    return with_mark, no_mark


def _cross_policy(confirm_s: float = 0.1) -> LineFollowPolicy:
    with tempfile.TemporaryDirectory() as tmp:
        _, no_mark = _calibration_files(tmp)
        calibration = load_calibration(no_mark)
    return LineFollowPolicy(calibration, LineFollowConfig(station_mode=StationMode.CROSS, station_confirm_s=confirm_s))


NORMAL = (simulation.GRAY_FLOOR[0], simulation.GRAY_LINE[1], simulation.GRAY_FLOOR[2])  # línea bajo el central
BAND = simulation.GRAY_LINE  # los tres sobre la cinta


class OptionTests(unittest.TestCase):
    def test_defaults_do_not_change_anything(self):
        config = mission_cli._line_follow_config(args_for())
        self.assertIs(config.station_mode, StationMode.MARK)
        self.assertEqual(config.station_confirm_s, 0.3)

    def test_options_reach_the_line_follow_config(self):
        config = mission_cli._line_follow_config(args_for(*CROSS))
        self.assertIs(config.station_mode, StationMode.CROSS)
        self.assertEqual(config.station_confirm_s, 0.1)

    def test_confirmation_range_is_validated(self):
        for value in ("0.04", "1.5", "0", "-1", "nan", "x"):
            with self.subTest(value=value), mock.patch("sys.stderr"), self.assertRaises(SystemExit):
                args_for("--bahia-confirmacion-s", value)
        for value in ("0.05", "1"):
            self.assertEqual(args_for("--bahia-confirmacion-s", value).bahia_confirmacion_s, float(value))

    def test_mode_choices_are_validated(self):
        with mock.patch("sys.stderr"), self.assertRaises(SystemExit):
            args_for("--bahia-modo", "banda")

    def test_options_only_in_line_mode(self):
        args = mission_cli._parser().parse_args(["--modo", "esperar", "--simulado", "--bahia-modo", "cruce"])
        with mock.patch("sys.stderr"):
            self.assertEqual(mission_cli._check_line_tuning(args), "LINE_TUNING_REQUIRES_LINE_MODE")

    def test_cross_is_rejected_with_patrol(self):
        args = args_for("--bahia-modo", "cruce", "--patrulla", "2")
        with mock.patch("sys.stderr"):
            self.assertEqual(mission_cli._check_line_tuning(args), "STATION_CROSS_NOT_WITH_PATROL")

    def test_effective_settings_carry_the_values(self):
        with tempfile.TemporaryDirectory() as tmp:
            _, no_mark = _calibration_files(tmp)
            args = args_for(*CROSS, "--calibracion-grises", str(no_mark))
            settings = mission_cli._effective_settings(args, mission_cli._autonomy(args), None)
            self.assertEqual((settings["bahia_modo"], settings["bahia_confirmacion_s"]), ("cruce", 0.1))
            args = args_for("--calibracion-grises", str(no_mark))
            settings = mission_cli._effective_settings(args, mission_cli._autonomy(args), None)
            self.assertEqual((settings["bahia_modo"], settings["bahia_confirmacion_s"]), ("marca", 0.3))


class CalibrationCheckTests(unittest.TestCase):
    def test_cross_starts_without_mark_calibration(self):
        with tempfile.TemporaryDirectory() as tmp:
            _, no_mark = _calibration_files(tmp)
            args = args_for(*CROSS, "--calibracion-grises", str(no_mark))
            self.assertIsNone(mission_cli._check_line_setup(args))
            policy = mission_cli._line_policy_factory(args)()
            self.assertIsNotNone(policy)

    def test_mark_without_mark_calibration_still_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            _, no_mark = _calibration_files(tmp)
            args = args_for("--calibracion-grises", str(no_mark))
            with mock.patch("sys.stderr"):
                self.assertEqual(mission_cli._check_line_setup(args), "STATION_MARK_REQUIRES_MARK_CALIBRATION")

    def test_mark_with_mark_calibration_still_works(self):
        with tempfile.TemporaryDirectory() as tmp:
            with_mark, _ = _calibration_files(tmp)
            self.assertIsNone(mission_cli._check_line_setup(args_for("--calibracion-grises", str(with_mark))))


class CrossPolicyTests(unittest.TestCase):
    def test_band_after_normal_line_is_the_station_and_confirms_straight_and_slow(self):
        policy = _cross_policy()
        for i in range(5):
            self.assertEqual(policy.step(*NORMAL, i / 10).reason, "LINE_TRACKED")
        confirming = policy.step(*BAND, 0.5)
        self.assertEqual((confirming.reason, confirming.steer_deg), ("STATION_CONFIRMING", 0.0))
        self.assertEqual(confirming.speed_factor, policy.config.min_speed_factor)
        reached = policy.step(*BAND, 0.6)
        self.assertEqual((reached.state, reached.reason), (LineState.STATION, "STATION_REACHED_CROSS"))
        self.assertEqual(reached.speed_factor, 0.0)

    def test_starting_on_the_band_is_not_the_station(self):
        policy = _cross_policy()
        self.assertFalse(policy.cross_armed)
        for i in range(10):  # 1 s encima de la banda al salir
            command = policy.step(*BAND, i / 10)
            self.assertEqual(command.state, LineState.FOLLOWING)
            self.assertNotEqual(command.reason, "STATION_CONFIRMING")
        policy.step(*NORMAL, 1.0)
        self.assertTrue(policy.cross_armed)
        policy.step(*BAND, 1.1)
        self.assertEqual(policy.step(*BAND, 1.2).state, LineState.STATION)

    def test_arming_survives_reset_after_an_obstacle_stop(self):
        policy = _cross_policy()
        policy.step(*NORMAL, 0.0)
        policy.reset()
        policy.step(*BAND, 0.1)
        self.assertEqual(policy.step(*BAND, 0.2).state, LineState.STATION)

    def test_all_line_timeout_still_protects_before_arming(self):
        policy = _cross_policy()
        command = None
        for i in range(40):  # robot levantado o sombra grande desde el principio
            command = policy.step(*BAND, i / 10)
            if command.speed_factor == 0:
                break
        self.assertEqual((command.state, command.reason), (LineState.LINE_LOST, ALL_LINE_REASON))

    def test_short_glitch_on_the_band_restarts_the_confirmation(self):
        policy = _cross_policy(0.3)
        policy.step(*NORMAL, 0.0)
        policy.step(*BAND, 0.1)
        policy.step(*NORMAL, 0.2)
        policy.step(*BAND, 0.3)
        self.assertEqual(policy.step(*BAND, 0.5).reason, "STATION_CONFIRMING")
        self.assertEqual(policy.step(*BAND, 0.6).state, LineState.STATION)


class SimulatedTrackTests(unittest.TestCase):
    def test_simulator_draws_a_dark_transverse_band(self):
        track = Track.cross_band()
        self.assertTrue(track.band_dark)
        self.assertAlmostEqual(track.band_depth_cm, 1.0)
        with self.assertRaises(ValueError):
            Track.cross_band(0)

    def test_curved_track_with_black_band_ends_in_station_cross(self):
        track = Track.cross_band()
        commands, world, _ = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0), track, args_for(*CROSS))
        last = commands[-1][1]
        self.assertEqual((last.state, last.reason), (MotionState.STATION, "STATION_REACHED_CROSS"))
        self.assertTrue(track.in_bay(*world.sensor_xy()) or world.travelled_cm > track.lead_cm + track.tail_cm)
        # La curva de la pista no da «tres en LÍNEA»: no hay confirmaciones antes de la banda.
        before_band = [c for _, c in commands[:-3]]
        self.assertFalse([c for c in before_band if c.reason == "STATION_CONFIRMING"])

    def test_curved_track_with_black_band_and_block_still_reaches_the_band(self):
        config = SimConfig(box_cm=100.0, wall_cm=300.0, remove_box_s=3.0, adc_noise_std=0.0)
        commands, _, _ = run_mission_track(config, Track.cross_band(), args_for(*CROSS))
        self.assertEqual(commands[-1][1].reason, "STATION_REACHED_CROSS")

    def test_simulated_mission_uses_the_band_track_in_cross_mode(self):
        self.assertIsNone(mission_cli._sim_track(args_for()))
        self.assertTrue(mission_cli._sim_track(args_for(*CROSS)).band_dark)


if __name__ == "__main__":
    unittest.main()


class ProbeAllLineTests(unittest.TestCase):
    def test_probe_summary_counts_three_on_line_runs(self):
        from robotica.line_probe import summarize

        def rec(t, classes):
            return {"t": t, "gray": [1, 1, 1], "classes": list(classes), "steer_deg": 0.0, "speed_factor": 1.0,
                    "state": "FOLLOWING", "reason": "LINE_TRACKED"}
        from robotica.grayscale_calibration import SURFACE_FLOOR, SURFACE_LINE
        L, F = SURFACE_LINE, SURFACE_FLOOR
        records = [rec(0.0, (F, L, F)), rec(0.1, (L, L, L)), rec(0.2, (L, L, L)), rec(0.3, (L, L, L)),
                   rec(0.4, (F, L, F)), rec(0.5, (L, L, L)), rec(0.6, (F, L, F))]
        summary = summarize(records)
        self.assertEqual(summary["all_line_runs"], 2)
        self.assertAlmostEqual(summary["all_line_max_s"], 0.2)
