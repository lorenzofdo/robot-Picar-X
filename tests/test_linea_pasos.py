"""Modo «a pasos» (avanza, para a comprobar la línea) y velocidad de crucero en caliente."""

from __future__ import annotations

import unittest

from unittest import mock

import test_line_e2e_sim_revision as rev
from test_line_drive import CENTERED, LOST, RIGHT_LINE, drive_policy, run, run_until, started
from test_line_e2e_sim_revision import args_for, mission_policy, run_mission_track
from test_line_follow import make_calibration

from robotica import mission_cli
from robotica.autonomy import MIN_SPEED, AutonomyConfig, DriveMode, MotionState
from robotica.line_drive import HOLD_STEER_REASONS, LINE_MAX_SPEED, LineDrivePolicy
from robotica.line_follow import LineFollowConfig, LineFollowPolicy, StationMode
from robotica.simulation import SimConfig, Track

DT = 0.05


def step_policy(move_s=0.3, check_s=0.2, **line_config):
    line_config.setdefault("station_mode", StationMode.MARK)
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
    line = LineFollowPolicy(make_calibration(), LineFollowConfig(**line_config))
    return LineDrivePolicy(autonomy, line, step_move_s=move_s, step_check_s=check_s)


class StepModeTests(unittest.TestCase):
    def test_validation(self):
        for bad in (-0.1, 2.5, True, float("nan"), "1"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                step_policy(move_s=bad)
            with self.subTest(check=bad), self.assertRaises(ValueError):
                step_policy(check_s=bad)

    def test_default_is_continuous(self):
        policy = drive_policy()
        t = started(policy)
        commands = run(policy, [(150, RIGHT_LINE)] * 60, start=t)
        self.assertTrue(all(c.reason != "LINE_STEP_CHECK" for c in commands))
        zero = step_policy(move_s=0.3, check_s=0.0)
        t = started(zero)
        self.assertTrue(all(c.reason != "LINE_STEP_CHECK" for c in run(zero, [(150, RIGHT_LINE)] * 60, start=t)))

    def test_moves_then_checks_holding_steer_then_moves_again(self):
        policy = step_policy()
        t = started(policy)
        commands = run(policy, [(150, RIGHT_LINE)] * 40, start=t)
        checks = [c for c in commands if c.reason == "LINE_STEP_CHECK"]
        self.assertTrue(checks)
        self.assertIn("LINE_STEP_CHECK", HOLD_STEER_REASONS)
        self.assertTrue(all(c.speed == 0 and c.state is MotionState.HOLD and c.steer_deg != 0 for c in checks))
        reasons = [c.reason == "LINE_STEP_CHECK" for c in commands]
        first = reasons.index(True)
        self.assertGreater(commands[first - 1].speed, 0)
        self.assertGreater(commands[first + reasons[first:].index(False)].speed, 0)
        self.assertGreaterEqual(sum(1 for a, b in zip(reasons, reasons[1:]) if not a and b), 2)

    def test_checks_do_not_count_as_time_without_line(self):
        policy = step_policy(move_s=0.2, check_s=1.5, max_lost_s=0.3)
        t = started(policy)
        commands = run(policy, [(150, RIGHT_LINE)] * 100, start=t)
        self.assertTrue(all(c.state is not MotionState.BLOCKED for c in commands))

    def test_line_lost_after_check_enters_normal_handling(self):
        policy = step_policy(move_s=0.2, check_s=0.2, max_lost_s=0.3)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 6, t)
        commands = run(policy, [(150, LOST)] * 40, start=t)
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)


class CruiseSpeedTests(unittest.TestCase):
    def test_set_cruise_speed_clamps_and_returns_applied(self):
        policy = drive_policy()
        self.assertEqual(policy.set_cruise_speed(0.5), 0.5)
        self.assertEqual(policy.cruise_speed, 0.5)
        self.assertEqual(policy.set_cruise_speed(0.01), MIN_SPEED)
        self.assertEqual(policy.set_cruise_speed(5.0), LINE_MAX_SPEED)
        for bad in (True, float("nan"), float("inf"), "0.5"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                policy.set_cruise_speed(bad)

    def test_new_speed_applies_to_following_and_search_stays_at_min(self):
        policy = drive_policy(max_lost_s=0.3)
        policy.set_cruise_speed(0.4)
        t = started(policy)
        follow = run(policy, [(150, CENTERED)] * 20, start=t)
        self.assertLessEqual(max(c.speed for c in follow), 0.4 + 1e-9)
        policy.set_cruise_speed(0.7)
        later = run(policy, [(150, CENTERED)] * 20, start=t + 1.0)
        self.assertGreater(max(c.speed for c in later), 0.4)


class StepModeSimulationTest(unittest.TestCase):
    def test_step_mode_reaches_the_bay_on_the_curve(self):
        args = args_for("--linea-velocidad", "0.4")
        sim = SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0)
        track = Track(lead_cm=60.0, radius_cm=80.0, arc_deg=60.0, tail_cm=90.0)
        stepped = LineDrivePolicy(mission_cli._autonomy(args),  # noqa: SLF001
                                  mission_policy(args)._line,  # noqa: SLF001
                                  step_move_s=0.4, step_check_s=0.2)
        with mock.patch.object(rev, "mission_policy", return_value=stepped):
            commands = run_mission_track(sim, track, None, distance_filter=lambda t, d: 150.0)[0]
        self.assertEqual(commands[-1][1].reason, "STATION_REACHED_MARK")
        self.assertTrue(any(c.reason == "LINE_STEP_CHECK" for _, c in commands))




class CliPasosTests(unittest.TestCase):
    def test_flags_llegan_a_la_politica(self):
        from robotica import mission_cli
        args = mission_cli._parser().parse_args(["--modo", "linea", "--linea-pasos", "0.4"])
        self.assertEqual((args.linea_pasos, args.linea_pasos_check_s), (0.4, None))
        bad = mission_cli._parser().parse_args(["--modo", "linea", "--linea-pasos-check-s", "0.2"])
        self.assertEqual(mission_cli._check_line_tuning(bad), "LINEA_PASOS_CHECK_REQUIRES_PASOS")


if __name__ == "__main__":
    unittest.main()


class StepCheckKeepsCurveTests(unittest.TestCase):
    def test_line_lost_right_after_check_keeps_turning_and_does_not_reverse_early(self):
        policy = step_policy(move_s=0.3, check_s=0.15, max_lost_s=1.0, curve_lock_error=0.3)
        t = started(policy)
        commands = run(policy, [(150, RIGHT_LINE)] * 5 + [(150, LOST)] * 10, start=t)
        reasons = [c.reason for c in commands]
        after_check = len(reasons) - reasons[::-1].index("LINE_STEP_CHECK")
        lost = commands[after_check:]
        self.assertTrue(lost)
        self.assertTrue(all(c.speed > 0 and not c.reverse and c.steer_deg > 0 for c in lost))


class LostSweepTests(unittest.TestCase):
    def test_sweep_turns_to_last_side_then_other_side_and_back_to_follow(self):
        policy = step_policy(move_s=0.0, check_s=0.0, max_lost_s=1.0, lost_sweep=True)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        lost = run(policy, [(150, LOST)] * 18, start=t)
        steers = [c.steer_deg for c in lost if c.reason == "LINE_LOST_SWEEP"]
        self.assertTrue(steers and steers[0] > 0)
        first_left = next(i for i, s in enumerate(steers) if s < 0)
        self.assertTrue(all(s > 0 for s in steers[:first_left]))
        self.assertTrue(all(c.speed > 0 and not c.reverse for c in lost if c.reason == "LINE_LOST_SWEEP"))

    def test_curve_exit_keeps_full_lock_to_that_side_even_with_sweep(self):
        policy = step_policy(move_s=0.0, check_s=0.0, max_lost_s=1.0, lost_sweep=True, curve_lock_error=0.5)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        lost = [c for c in run(policy, [(150, LOST)] * 18, start=t) if c.speed > 0 and not c.reverse]
        self.assertTrue(lost)
        self.assertTrue(all(c.steer_deg > 0 and c.reason == "LINE_LOST_CURVE_LOCK" for c in lost))

    def test_sweep_off_by_default_and_validated(self):
        self.assertFalse(LineFollowConfig().lost_sweep)
        with self.assertRaises(ValueError):
            LineFollowConfig(lost_sweep=1)

    def test_cli_flag_enables_sweep(self):
        args = mission_cli._parser().parse_args(["--modo", "linea", "--linea-barrido"])
        self.assertTrue(mission_cli._line_follow_config(args).lost_sweep)


class GuideModeTests(unittest.TestCase):
    def _policy(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        line = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK, guide_steer=True,
                                                                     max_lost_s=0.1))
        return LineDrivePolicy(autonomy, line, reverse_search_s=3.0, reverse_settle_s=0.0, pulse_search=False,
                               reverse_until_moved=True)

    def test_side_sensor_gives_full_steer_and_center_goes_straight(self):
        policy = self._policy()
        t = started(policy)
        right = run(policy, [(150, RIGHT_LINE)] * 15, start=t)
        self.assertTrue(0 < right[0].steer_deg < 25)  # empieza suave (recta)
        self.assertEqual(right[-1].steer_deg, 25)  # sigue fuera: a tope (curva)
        center = run(policy, [(150, CENTERED)] * 3, start=t + 1)
        self.assertTrue(all(c.steer_deg == 0 and c.speed > 0 for c in center))

    def test_guide_mode_stops_fast_when_lifted(self):
        args = mission_cli._parser().parse_args(["--modo", "linea", "--simulado", "--linea-guia"])
        self.assertEqual(mission_cli._line_follow_config(args).max_all_line_s, mission_cli.GUIDE_ALL_LINE_S)
        args = mission_cli._parser().parse_args(["--modo", "linea", "--simulado", "--linea-guia",
                                                 "--linea-tres-max-s", "2"])
        self.assertEqual(mission_cli._line_follow_config(args).max_all_line_s, 2.0)

    def test_search_cycles_alternate_side_instead_of_stopping(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        line = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK, guide_steer=True,
                                                                     max_lost_s=0.1))
        policy = LineDrivePolicy(autonomy, line, reverse_search_s=1.0, reverse_settle_s=0.15, pulse_search=False,
                                 reverse_until_moved=True, alternate_search_side=True)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 3, t)
        lost = run(policy, [(150, LOST)] * 120, start=t)
        reverse_steers = {c.steer_deg > 0 for c in lost if c.reverse and c.speed > 0}
        self.assertEqual(reverse_steers, {True, False})  # busca hacia los dos lados
        self.assertFalse(any(c.state is MotionState.BLOCKED for c in lost[:60]))  # no se rinde enseguida

    def test_lost_line_reverses_continuously_with_opposite_steer_then_follows(self):
        policy = self._policy()
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 3, t)
        lost = run(policy, [(150, LOST)] * 20, start=t)
        reversing = [c for c in lost if c.reverse]
        self.assertTrue(reversing)
        self.assertTrue(all(c.speed > 0 and c.steer_deg < 0 for c in reversing))
        self.assertFalse(any(c.reason == "LINE_RECOVERY_SETTLE" for c in lost))
        same_side = run(policy, [(150, RIGHT_LINE)] * 5, start=t + 1)
        self.assertTrue(all(c.reverse for c in same_side))  # la ve en el mismo lateral: sigue retrocediendo
        back = run(policy, [(150, CENTERED)] * 5, start=t + 2)
        self.assertTrue(any(c.speed > 0 and not c.reverse for c in back))
