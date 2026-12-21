"""Curvas cerradas: al perder la línea por un lateral, giro a tope hacia ese lado (acotado en tiempo).

Simulación (arco de 75°, radio 20 cm, velocidad 0,3-0,4): sin la maniobra el robot pierde la línea
y bloquea; con ella llega a la bahía. Por debajo de ~20 cm de radio no hay maniobra posible: con 25°
de dirección y 9,5 cm entre ejes el radio mínimo del robot es ~20 cm.
"""

from __future__ import annotations

import unittest
from unittest import mock

from test_line_e2e_sim_revision import args_for, run_mission_track
from test_line_follow import make_calibration, readings

from robotica import mission_cli
from robotica.line_follow import LineFollowConfig, LineFollowPolicy, LineState
from robotica.simulation import SimConfig, Track

TIGHT = Track(lead_cm=50.0, radius_cm=20.0, arc_deg=75.0, tail_cm=60.0)
FREE = lambda t, d: 150.0  # noqa: E731  (solo se mide el seguimiento de la línea)


def policy(lock: float) -> LineFollowPolicy:
    return LineFollowPolicy(make_calibration(), LineFollowConfig(curve_lock_error=lock, max_lost_s=0.5))


class PolicyTests(unittest.TestCase):
    def test_line_leaving_by_the_left_turns_full_left_while_lost(self):
        p = policy(0.5)
        p.step(*readings(1, 0.3, 0), 0.0)  # línea muy a la izquierda (error > 0.5)
        lost = p.step(*readings(0, 0, 0), 0.1)
        self.assertEqual((lost.state, lost.reason), (LineState.LINE_LOST, "LINE_LOST_CURVE_LOCK"))
        self.assertEqual(abs(lost.steer_deg), p.config.max_steer_deg)
        p2 = policy(0.5)
        p2.step(*readings(0, 0.3, 1), 0.0)
        self.assertEqual(p2.step(*readings(0, 0, 0), 0.1).steer_deg, -lost.steer_deg)

    def test_small_error_keeps_the_previous_behaviour(self):
        p = policy(0.5)
        p.step(*readings(0, 1, 0.2), 0.0)  # casi centrada
        lost = p.step(*readings(0, 0, 0), 0.1)
        self.assertEqual(lost.reason, "LINE_LOST_HOLDING_STEER")

    def test_disabled_keeps_the_previous_behaviour(self):
        p = policy(0.0)
        p.step(*readings(1, 0.3, 0), 0.0)
        self.assertEqual(p.step(*readings(0, 0, 0), 0.1).reason, "LINE_LOST_HOLDING_STEER")

    def test_still_stops_after_max_lost_s(self):
        p = policy(0.5)
        p.step(*readings(1, 0.3, 0), 0.0)
        p.step(*readings(0, 0, 0), 0.1)
        stop = p.step(*readings(0, 0, 0), 0.7)
        self.assertEqual((stop.state, stop.reason, stop.speed_factor), (LineState.LINE_LOST, "LINE_LOST_TIMEOUT", 0.0))

    def test_config_is_validated(self):
        for bad in (-0.1, 1.1, float("nan")):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                LineFollowConfig(curve_lock_error=bad)


class MissionOptionTests(unittest.TestCase):
    def test_defaults_and_flags_reach_the_config_and_the_seal(self):
        config = mission_cli._line_follow_config(args_for())
        self.assertEqual((config.curve_lock_error, config.min_speed_factor), (0.5, 0.7))
        args = args_for("--linea-maniobra-curva", "0", "--linea-factor-curva", "0.6")
        config = mission_cli._line_follow_config(args)
        self.assertEqual((config.curve_lock_error, config.min_speed_factor), (0.0, 0.6))
        with mock.patch("robotica.mission_model.file_sha256", return_value="x"):
            settings = mission_cli._effective_settings(args, mission_cli._autonomy(args), None)
        self.assertEqual((settings["linea_maniobra_curva"], settings["linea_factor_curva"]), (0.0, 0.6))

    def test_ranges_are_validated(self):
        for extra in (["--linea-maniobra-curva", "1.5"], ["--linea-factor-curva", "0.4"],
                      ["--linea-factor-curva", "1.1"]):
            with self.subTest(extra=extra), mock.patch("sys.stderr"), self.assertRaises(SystemExit):
                args_for(*extra)

    def test_line_only(self):
        args = mission_cli._parser().parse_args(["--modo", "esperar", "--simulado", "--linea-factor-curva", "0.6"])
        with mock.patch("sys.stderr"):
            self.assertEqual(mission_cli._check_line_tuning(args), "LINE_TUNING_REQUIRES_LINE_MODE")


class SimulatedTightCurveTests(unittest.TestCase):
    def test_tight_curve_reaches_the_bay_with_the_maneuver_and_not_without(self):
        for speed in ("0.3", "0.4"):
            with self.subTest(speed=speed):
                on = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0), TIGHT,
                                       args_for("--linea-velocidad", speed, "--via-libre-s", "2"), distance_filter=FREE)[0][-1][1]
                self.assertEqual(on.reason, "STATION_REACHED_MARK")
                off = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0), TIGHT,
                                        args_for("--linea-velocidad", speed, "--via-libre-s", "2", "--linea-maniobra-curva", "0"),
                                        distance_filter=FREE)[0][-1][1]
                self.assertNotEqual(off.reason, "STATION_REACHED_MARK")


if __name__ == "__main__":
    unittest.main()


class InvalidReadingKeepsSideTests(unittest.TestCase):
    def test_one_invalid_gray_reading_does_not_cancel_the_curve_maneuver(self):
        p = policy(0.5)
        p.step(*readings(1, 0.3, 0), 0.0)  # la línea se va por la izquierda
        first = p.step(*readings(0, 0, 0), 0.1)
        self.assertEqual(first.reason, "LINE_LOST_CURVE_LOCK")
        self.assertEqual(p.step(None, None, None, 0.2).state, LineState.SENSOR_INVALID)
        again = p.step(*readings(0, 0, 0), 0.3)
        self.assertEqual((again.reason, again.steer_deg), ("LINE_LOST_CURVE_LOCK", first.steer_deg))

    def test_full_reset_still_forgets_the_side(self):
        p = policy(0.5)
        p.step(*readings(1, 0.3, 0), 0.0)
        p.reset()
        self.assertEqual(p.step(*readings(0, 0, 0), 0.1).reason, "LINE_LOST_HOLDING_STEER")
