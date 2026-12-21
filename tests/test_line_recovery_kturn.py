"""K-turn conservador sobre --linea-marcha-atras (settle + multipaso); complementa test_linea_marcha_atras."""

from __future__ import annotations

import unittest
from unittest import mock

from test_line_drive import LOST, RIGHT_LINE, recovery_policy, run, run_until, started
from test_line_e2e_sim_revision import args_for, run_mission_track
from test_line_follow import make_calibration, mark_readings, readings
from test_mission_runner import World, build

from robotica.autonomy import MIN_SPEED, AutonomyConfig, DriveCommand, DriveMode, MotionState
from robotica import line_drive
from robotica.line_drive import (
    DEFAULT_REVERSE_SETTLE_S, HOLD_STEER_REASONS, SEARCH_STEER_FRACTION, LineDrivePolicy,
)
from robotica.line_follow import LineFollowConfig, LineFollowPolicy, StationMode
from robotica.simulation import SimConfig, SimWorld, Track
from robotica.stop_arbiter import StopSource

LEFT_LINE = readings(1.0, 0.3, 0.0)
FREE = lambda t, d: 150.0  # noqa: E731
HAIRPIN = Track(lead_cm=40.0, radius_cm=22.0, arc_deg=95.0, tail_cm=70.0)


def kturn_policy(reverse_search_s=1.5, reverse_settle_s=0.15, **line_config):
    line_config.setdefault("station_mode", StationMode.MARK)
    line_config.setdefault("max_lost_s", 0.5)
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
    line = LineFollowPolicy(make_calibration(), LineFollowConfig(**line_config))
    return LineDrivePolicy(autonomy, line, reverse_search_s=reverse_search_s,
                           reverse_settle_s=reverse_settle_s)


class KTurnSignTests(unittest.TestCase):
    def test_lost_right_reverses_with_left_steer(self):
        policy = kturn_policy(reverse_settle_s=0.0)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        commands = run(policy, [(150, LOST)] * 30, start=t)
        back = [c for c in commands if c.reason == "LINE_REVERSING"]
        self.assertTrue(back)
        self.assertTrue(all(c.reverse and c.steer_deg < 0 and c.speed == MIN_SPEED for c in back))

    def test_lost_left_reverses_with_right_steer(self):
        policy = kturn_policy(reverse_settle_s=0.0)
        t = started(policy)
        t = run_until(policy, [(150, LEFT_LINE)] * 4, t)
        commands = run(policy, [(150, LOST)] * 30, start=t)
        back = [c for c in commands if c.reason == "LINE_REVERSING"]
        self.assertTrue(back)
        self.assertTrue(all(c.reverse and c.steer_deg > 0 for c in back))


class KTurnFsmTests(unittest.TestCase):
    def test_settle_then_reverse_then_settle_then_forward(self):
        policy = kturn_policy(reverse_settle_s=0.1, reverse_search_s=0.5)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        commands = run(policy, [(150, LOST)] * 40, start=t, dt=0.05)
        reasons = [c.reason for c in commands]
        self.assertIn("LINE_RECOVERY_SETTLE", reasons)
        self.assertIn("LINE_REVERSING", reasons)
        self.assertIn("LINE_RECOVERING", reasons)
        settle_i = reasons.index("LINE_RECOVERY_SETTLE")
        back_i = reasons.index("LINE_REVERSING")
        fwd_i = next(i for i, r in enumerate(reasons) if r == "LINE_RECOVERING")
        self.assertLess(settle_i, back_i)
        self.assertLess(back_i, fwd_i)

    def test_reverse_stops_the_instant_line_returns(self):
        policy = kturn_policy(reverse_settle_s=0.1, reverse_search_s=2.0)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        commands = run(policy, [(150, LOST)] * 20, start=t, dt=0.05)
        self.assertTrue(any(c.reason == "LINE_REVERSING" for c in commands))
        now = t + 20 * 0.05
        after = policy.step(150, now, RIGHT_LINE)
        self.assertEqual(after.reason, "LINE_RECOVERY_SETTLE")
        self.assertFalse(after.reverse)
        self.assertEqual(after.speed, 0.0)

    def test_exhausted_attempts_block_cleanly(self):
        policy = kturn_policy(reverse_search_s=0.15, reverse_settle_s=0.05, max_lost_s=0.3)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        commands = run(policy, [(150, LOST)] * 200, start=t, dt=0.05)
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        self.assertEqual(commands[-1].reason, "LINE_REVERSE_EXHAUSTED")
        later = run(policy, [(150, RIGHT_LINE)] * 5, start=t + 20.0)
        self.assertTrue(all(c.state is MotionState.BLOCKED for c in later))

    def test_gap_without_reverse_flag_does_not_reverse(self):
        policy = recovery_policy(1.5, max_lost_s=0.8)
        t = started(policy)
        commands = run(policy, [(150, RIGHT_LINE)] * 2 + [(150, LOST)] * 8 + [(150, RIGHT_LINE)] * 6,
                       start=t, dt=0.05)
        self.assertFalse(any(c.reverse or c.reason == "LINE_REVERSING" for c in commands))

    def test_station_suppressed_during_reverse(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        line = LineFollowPolicy(make_calibration(),
                                LineFollowConfig(station_mode=StationMode.MARK, max_lost_s=0.3,
                                                 station_confirm_s=0.05))
        policy = LineDrivePolicy(autonomy, line, reverse_search_s=1.5, reverse_settle_s=0.1,
                                 min_station_drive_s=0.0)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        run(policy, [(150, LOST)] * 20, start=t, dt=0.05)
        now = t + 1.0
        for _ in range(8):
            command = policy.step(150, now, mark_readings())
            now = round(now + 0.05, 6)
            self.assertNotEqual(command.state, MotionState.STATION)
            self.assertNotEqual(command.reason, "EARLY_STATION_MARK")

    def test_forward_only_recovery_unchanged_by_default(self):
        policy = recovery_policy()
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        commands = run(policy, [(150, LOST)] * 20, start=t)
        recovering = [c for c in commands if c.reason == "LINE_RECOVERING"]
        self.assertTrue(recovering)
        self.assertTrue(all(not c.reverse for c in recovering))

    def test_bahia_min_marcha_not_counted_during_reverse_or_settle(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        line = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK, max_lost_s=0.3))
        policy = LineDrivePolicy(autonomy, line, reverse_search_s=1.5, reverse_settle_s=0.1,
                                 min_station_drive_s=5.0)
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        cmds = run(policy, [(150, LOST)] * 16, start=t, dt=0.05)
        self.assertTrue(any(c.reason in ("LINE_REVERSING", "LINE_RECOVERY_SETTLE") for c in cmds))
        before = policy._station_drive_s
        more = run(policy, [(150, LOST)] * 10, start=t + 0.8, dt=0.05)
        self.assertTrue(any(c.reverse or c.reason == "LINE_RECOVERY_SETTLE" for c in more))
        self.assertAlmostEqual(policy._station_drive_s, before, places=6)


class _ReverseWorld(World):
    def drive_backward(self, speed):
        self.events.append(("backward", speed))


class MissionApplyReverseTests(unittest.TestCase):
    def test_apply_reverse_uses_drive_backward_and_respects_arbiter(self):
        world = _ReverseWorld()
        runner = build(world, drive_s=5.0, mode=DriveMode.LINEA)
        cmd = DriveCommand(MIN_SPEED, -25.0, MotionState.CRUISE, "LINE_REVERSING", reverse=True)
        runner._apply(cmd)  # noqa: SLF001
        self.assertIn(("backward", MIN_SPEED), world.events)
        self.assertIn(("steer", -25.0), world.events)

        world.events.clear()
        world.arbiter.request(StopSource.OPERATOR_SIGNAL, "parada")
        runner._apply(DriveCommand(MIN_SPEED, 25.0, MotionState.CRUISE, "LINE_REVERSING", reverse=True))
        self.assertNotIn(("backward", MIN_SPEED), world.events)

    def test_settle_keeps_steer_without_centering(self):
        world = _ReverseWorld()
        runner = build(world, drive_s=5.0, mode=DriveMode.LINEA)
        runner._apply(DriveCommand(0.0, 25.0, MotionState.HOLD, "LINE_RECOVERY_SETTLE"))  # noqa: SLF001
        self.assertIn(("stop",), world.events)
        self.assertIn(("steer", 25.0), world.events)
        self.assertNotIn(("center",), world.events)


class SimulatedHairpinTests(unittest.TestCase):
    def test_hairpin_reaches_bay_with_kturn(self):
        args = args_for("--linea-velocidad", "0.3", "--linea-marcha-atras",
                        "--linea-settle-s", "0.05", "--linea-marcha-atras-s", "0.8",
                        "--linea-perdida-max-s", "0.6")
        on = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0), HAIRPIN,
                               args, distance_filter=FREE)[0][-1][1]
        self.assertEqual(on.reason, "STATION_REACHED_MARK")

    def test_hairpin_also_from_the_other_approach_side(self):
        args = args_for("--linea-velocidad", "0.3", "--linea-marcha-atras",
                        "--linea-settle-s", "0.05", "--linea-marcha-atras-s", "0.8",
                        "--linea-perdida-max-s", "0.6")
        config = SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0, start_heading_deg=8.0)
        on = run_mission_track(config, HAIRPIN, args, distance_filter=FREE)[0][-1][1]
        self.assertEqual(on.reason, "STATION_REACHED_MARK")

    def test_without_kturn_hairpin_does_not_reach_bay(self):
        args = args_for("--linea-velocidad", "0.3", "--linea-maniobra-curva", "0")
        off = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0), HAIRPIN,
                                args, distance_filter=FREE)[0][-1][1]
        self.assertNotEqual(off.reason, "STATION_REACHED_MARK")


class KTurnFixesTests(unittest.TestCase):
    def _lost_policy(self, **kwargs):
        policy = kturn_policy(**kwargs)
        t = started(policy)
        return policy, run_until(policy, [(150, RIGHT_LINE)] * 4, t)

    def test_forward_search_uses_a_fraction_of_max_steer(self):
        policy, t = self._lost_policy(reverse_settle_s=0.05, reverse_search_s=0.3)
        commands = run(policy, [(150, LOST)] * 40, start=t, dt=0.05)
        forward = [c for c in commands if c.reason == "LINE_RECOVERING"]
        self.assertTrue(forward)
        limit = policy._line.config.max_steer_deg  # noqa: SLF001
        self.assertTrue(all(0 < c.steer_deg <= limit * SEARCH_STEER_FRACTION + 1e-9 for c in forward))

    def test_total_maneuver_time_is_bounded(self):
        policy, t = self._lost_policy(reverse_settle_s=0.05, reverse_search_s=1.0)
        with mock.patch.object(line_drive, "MAX_MANEUVER_S", 0.6):
            commands = run(policy, [(150, LOST)] * 80, start=t, dt=0.05)
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        self.assertEqual(commands[-1].reason, "LINE_SEARCH_BUDGET_EXHAUSTED")

    def test_holds_inside_the_maneuver_keep_the_steer_reason(self):
        policy, t = self._lost_policy(reverse_settle_s=0.05, reverse_search_s=1.0)
        commands = run(policy, [(150, LOST)] * 40, start=t, dt=0.05)
        index = next(i for i, c in enumerate(commands) if c.reason == "LINE_REVERSING")
        invalid = policy.step(150, t + (index + 1) * 0.05, (None, None, None))
        self.assertEqual(invalid.reason, "LINE_RECOVERY_SETTLE")
        self.assertIn(invalid.reason, HOLD_STEER_REASONS)
        self.assertNotEqual(invalid.steer_deg, 0.0)

    def test_ultrasound_wait_in_forward_phase_keeps_the_steer_reason(self):
        policy, t = self._lost_policy(reverse_settle_s=0.05, reverse_search_s=0.2)
        now = t
        while policy.step(150, now, LOST).reason != "LINE_RECOVERING":
            now = round(now + 0.05, 6)
            self.assertLess(now, t + 5.0)
        waiting = policy.step(30, round(now + 0.05, 6), LOST)  # entre stop_cm y avoid_cm: no libre
        self.assertEqual(waiting.reason, "LINE_RECOVERY_SETTLE")
        self.assertNotEqual(waiting.steer_deg, 0.0)


class SimulatedReverseTests(unittest.TestCase):
    def _reach(self, track, **config):
        args = args_for("--linea-velocidad", "0.3", "--linea-marcha-atras",
                        "--linea-settle-s", "0.05", "--linea-marcha-atras-s", "0.8",
                        "--linea-perdida-max-s", "0.6")
        sim = SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0, **config)
        return run_mission_track(sim, track, args, distance_filter=FREE)[0][-1][1].reason

    def test_world_reverse_moves_backwards(self):
        now = [0.0]
        world = SimWorld(SimConfig(box_cm=0.0, wall_cm=300.0), clock=lambda: now[0])
        world.drive_backward(0.5)
        self.assertLess(world.speed_cm_s, 0)
        now[0] += 0.5
        self.assertLess(world.sensor_xy()[0], 0.0)

    def test_box_is_not_removed_while_reversing_but_is_when_stopped(self):
        now = [0.0]
        config = SimConfig(box_cm=30.0, wall_cm=300.0, remove_box_s=1.0)
        world = SimWorld(config, clock=lambda: now[0])
        world.drive_backward(0.1)
        for _ in range(30):
            now[0] += 0.1
            world.update()
        self.assertTrue(world.box_present or world.sensor_xy()[0] < 0)
        world.stop()
        for _ in range(30):
            now[0] += 0.1
            world.update()
        self.assertFalse(world.box_present)

    def test_sharp_curve_over_90_degrees_is_recovered(self):
        self.assertEqual(self._reach(Track(lead_cm=40.0, radius_cm=20.0, arc_deg=110.0, tail_cm=70.0)),
                         "STATION_REACHED_MARK")

    def test_zigzag_entry_with_lateral_offset_is_recovered(self):
        track = Track(lead_cm=40.0, radius_cm=22.0, arc_deg=95.0, tail_cm=70.0)
        for lateral in (-2.0, 2.0):
            with self.subTest(lateral=lateral):
                self.assertEqual(self._reach(track, start_lateral_cm=lateral),
                                 "STATION_REACHED_MARK")


class CliKTurnFlagTests(unittest.TestCase):
    def test_flags_reach_effective_settings(self):
        from robotica import mission_cli
        args = args_for("--linea-marcha-atras", "--linea-marcha-atras-s", "0.7",
                        "--linea-settle-s", "0.2")
        with mock.patch("robotica.mission_model.file_sha256", return_value="x"):
            settings = mission_cli._effective_settings(args, mission_cli._autonomy(args), None)
        self.assertEqual(settings["linea_marcha_atras"], True)
        self.assertEqual(settings["linea_marcha_atras_s"], 0.7)
        self.assertEqual(settings["linea_settle_s"], 0.2)

    def test_default_settle_when_marcha_atras(self):
        from robotica import mission_cli
        args = args_for("--linea-marcha-atras")
        with mock.patch("robotica.mission_model.file_sha256", return_value="x"):
            settings = mission_cli._effective_settings(args, mission_cli._autonomy(args), None)
        self.assertEqual(settings["linea_settle_s"], mission_cli.DEFAULT_REVERSE_SETTLE_S)
        self.assertGreater(settings["linea_settle_s"], DEFAULT_REVERSE_SETTLE_S)

    def test_settle_flag_requires_marcha_atras(self):
        from robotica import mission_cli
        args = mission_cli._parser().parse_args(
            ["--modo", "linea", "--simulado", "--linea-settle-s", "0.2"])
        with mock.patch("sys.stderr"):
            self.assertEqual(mission_cli._check_line_tuning(args), "LINEA_SETTLE_REQUIRES_MARCHA_ATRAS")

    def test_marcha_atras_allows_without_recuperar_linea(self):
        from robotica import mission_cli
        args = mission_cli._parser().parse_args(
            ["--modo", "linea", "--simulado", "--linea-marcha-atras", "--duracion-s", "25"])
        self.assertIsNone(mission_cli._check_line_tuning(args))


if __name__ == "__main__":
    unittest.main()
