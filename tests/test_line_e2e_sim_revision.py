"""Modo línea de punta a punta con la configuración REAL de la misión (mission_cli).

Las pruebas de test_line_e2e_sim.py usan clear_confirm_s=0,3; aquí se construye todo
con ``mission_cli._autonomy`` y ``mission_cli._line_follow_config`` para ``--modo linea``
con sus valores por defecto (confirmación de vía libre 2 s, tolerancia a huecos del
ultrasonido y tiempo de línea perdida de la misión).
"""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from unittest import mock

from test_line_e2e_sim import BLOCK_TRACK, TRACK, calibration

from robotica import mission_cli, simulation
from robotica.autonomy import MotionState
from robotica.grayscale_calibration import load_calibration
from robotica.line_drive import LineDrivePolicy
from robotica.line_follow import LineFollowPolicy
from robotica.simulation import SimConfig, SimWorld, write_sim_calibration

TICK_S = 0.1
LIMIT_S = 60.0
BASE_ARGS = ["--modo", "linea", "--simulado"]


def args_for(*extra):
    return mission_cli._parser().parse_args([*BASE_ARGS, *extra])


def mission_policy(args):
    marcha = bool(getattr(args, "linea_marcha_atras", False))
    reverse_s = ((getattr(args, "linea_marcha_atras_s", None) or mission_cli.DEFAULT_REVERSE_SEARCH_S)
                 if marcha else 0.0)
    settle_arg = getattr(args, "linea_settle_s", None)
    settle_s = ((mission_cli.DEFAULT_REVERSE_SETTLE_S if settle_arg is None else float(settle_arg))
                if marcha else 0.0)
    recover_s = ((args.recuperar_linea_s or mission_cli.DEFAULT_RECOVER_LINE_S)
                 if args.recuperar_linea else 0.0)
    return LineDrivePolicy(
        mission_cli._autonomy(args),
        LineFollowPolicy(calibration(), mission_cli._line_follow_config(args)),
        recover_s,
        min_station_drive_s=args.bahia_min_marcha_s or 0.0,
        reverse_search_s=reverse_s,
        reverse_settle_s=settle_s,
    )


def run_mission_track(config, track, args=None, distance_filter=None, gray_filter=None):
    """Bucle de la misión sobre SimWorld; devuelve (órdenes, mundo, instante de retirada del bloque)."""
    now = [1000.0]
    world = SimWorld(config, clock=lambda: now[0], track=track)
    policy = mission_policy(args or args_for())
    commands, elapsed, removed_at = [], 0.0, None
    while elapsed < LIMIT_S:
        distance = world.read_distance().value
        if distance_filter is not None:
            distance = distance_filter(elapsed, distance)
        gray = world.read_grayscale()
        if gray_filter is not None:
            gray = gray_filter(world, gray)
        command = policy.step(distance, elapsed, gray)
        commands.append((elapsed, command))
        if removed_at is None and config.box_cm > 0 and not world.box_present:
            removed_at = elapsed
        if command.state in (MotionState.STATION, MotionState.BLOCKED):
            break
        if command.speed > 0:
            world.set_steering(command.steer_deg)
            if command.reverse:
                world.drive_backward(command.speed)
            else:
                world.drive_forward(command.speed)
        else:
            world.stop()
            if str(command.reason).startswith("LINE_RECOVERY") or command.reason == "LINE_FOUND_REVERSING":
                world.set_steering(command.steer_deg)
        now[0] += TICK_S
        elapsed = round(elapsed + TICK_S, 6)
    return commands, world, removed_at


class MissionDefaultsTests(unittest.TestCase):
    def test_station_guard_reaches_real_factory_and_effective_settings(self):
        args = args_for("--bahia-min-marcha-s", "8")
        with mock.patch("robotica.grayscale_calibration.load_calibration", return_value=calibration()):
            policy = mission_cli._line_policy_factory(args)()
        for i in range(40):
            command = policy.step(150.0, i / 10, simulation.GRAY_MARK)
            if command.state is MotionState.BLOCKED:
                break
        self.assertEqual(command.reason, "EARLY_STATION_MARK")
        settings = mission_cli._effective_settings(args, mission_cli._autonomy(args), None)
        self.assertEqual(settings["bahia_min_marcha_s"], 8)

    def test_line_mode_defaults(self):
        autonomy = mission_cli._autonomy(args_for())
        self.assertEqual(autonomy.clear_confirm_s, 0.5)
        self.assertEqual(autonomy.max_blind_s, mission_cli.DEFAULT_LINE_MAX_BLIND_S)
        self.assertEqual(mission_cli._line_follow_config(args_for()).max_lost_s, mission_cli.DEFAULT_LINE_LOST_MAX_S)

    def test_other_modes_keep_zero_blind_tolerance(self):
        autonomy = mission_cli._autonomy(mission_cli._parser().parse_args(["--modo", "esperar", "--simulado"]))
        self.assertEqual((autonomy.max_blind_s, autonomy.clear_confirm_s), (0.0, 2.0))

    def test_flags_change_the_configuration(self):
        args = args_for("--via-libre-s", "3", "--max-ciego-s", "0.25", "--linea-perdida-max-s", "0.6")
        autonomy = mission_cli._autonomy(args)
        self.assertEqual((autonomy.clear_confirm_s, autonomy.max_blind_s), (3.0, 0.25))
        self.assertEqual(mission_cli._line_follow_config(args).max_lost_s, 0.6)
        self.assertEqual(mission_cli._max_obstacle_hold_s(args_for("--max-espera-obstaculo-s", "90")), 90.0)
        self.assertEqual(mission_cli._max_obstacle_hold_s(args_for()), 3600.0)

    def test_flag_ranges_are_validated(self):
        for extra in (["--max-ciego-s", "1.5"], ["--max-ciego-s", "-0.1"], ["--linea-perdida-max-s", "0"],
                      ["--linea-perdida-max-s", "1.5"], ["--via-libre-s", "0.1"],
                      ["--via-libre-s", "6"], ["--max-espera-obstaculo-s", "0"],
                      ["--max-espera-obstaculo-s", "3601"]):
            with self.subTest(extra=extra), mock.patch("sys.stderr"), self.assertRaises(SystemExit):
                args_for(*extra)

    def test_line_only_flags_are_rejected_in_other_modes(self):
        for flag, value in (("--max-ciego-s", "0.2"), ("--linea-perdida-max-s", "0.6")):
            with self.subTest(flag=flag), mock.patch("sys.stderr"):
                args = mission_cli._parser().parse_args(["--modo", "esperar", "--simulado", flag, value])
                self.assertEqual(mission_cli._check_line_tuning(args), "LINE_TUNING_REQUIRES_LINE_MODE")


class RealMissionConfigTrackTests(unittest.TestCase):
    def test_confirmed_early_mark_blocks_instead_of_inspecting(self):
        def decoy(world, values):
            return simulation.GRAY_MARK if 25 < world.sensor_xy()[0] < 38 else values

        args = args_for("--bahia-min-marcha-s", "8")
        config = SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0)
        commands, _, _ = run_mission_track(config, TRACK, args, gray_filter=decoy)
        self.assertEqual(commands[-1][1].state, MotionState.BLOCKED)
        self.assertEqual(commands[-1][1].reason, "EARLY_STATION_MARK")
        self.assertEqual(commands[-1][1].speed, 0)
        normal, _, _ = run_mission_track(config, TRACK, args)
        self.assertEqual(normal[-1][1].state, MotionState.STATION)

    def test_waiting_at_obstacle_does_not_spend_early_mark_guard(self):
        policy = mission_policy(args_for("--bahia-min-marcha-s", "8"))
        for i in range(90):
            self.assertEqual(policy.step(10, i / 10, simulation.GRAY_LINE).speed, 0)
        for i in range(90, 130):
            command = policy.step(150, i / 10, simulation.GRAY_MARK)
            if command.state is MotionState.BLOCKED:
                break
        self.assertEqual(command.reason, "EARLY_STATION_MARK")

    def test_curved_track_with_block_reaches_the_bay_and_waits_clear_confirm_s(self):
        config = SimConfig(box_cm=100.0, wall_cm=300.0, remove_box_s=3.0, adc_noise_std=0.0)
        commands, world, removed_at = run_mission_track(config, BLOCK_TRACK)
        self.assertEqual(commands[-1][1].state, MotionState.STATION)
        self.assertTrue(BLOCK_TRACK.in_bay(*world.sensor_xy()))
        self.assertLess(commands[-1][0], LIMIT_S)
        self.assertIsNotNone(removed_at)
        window = [c for t, c in commands if removed_at <= t < removed_at + 0.5]
        self.assertTrue(window)
        self.assertTrue(all(c.speed == 0.0 for c in window), "avanzó antes de clear_confirm_s")
        self.assertTrue(any(c.speed > 0 for t, c in commands if t >= removed_at + 0.5))

    def test_curved_track_without_block_reaches_the_bay(self):
        commands, _, _ = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0), TRACK)
        self.assertEqual(commands[-1][1].state, MotionState.STATION)
        self.assertLess(commands[-1][0], LIMIT_S)

    def test_block_never_removed_never_moves_again(self):
        config = SimConfig(box_cm=100.0, wall_cm=300.0, remove_box_s=None, adc_noise_std=0.0)
        commands, world, _ = run_mission_track(config, BLOCK_TRACK)
        self.assertTrue(world.box_present)
        stopped = next(i for i, (_, c) in enumerate(commands) if i > 25 and c.speed == 0)
        self.assertTrue(all(c.speed == 0.0 for _, c in commands[stopped:]))


class UltrasonicDropoutTests(unittest.TestCase):
    def test_isolated_no_echo_readings_do_not_stop_the_robot(self):
        # Ya en marcha, una lectura -1 por segundo (parado, cualquier -1 sigue reiniciando la confirmación).
        dropouts = lambda t, d: None if t > 3.0 and round(t * 10) % 10 == 5 else d
        commands, _, _ = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0), TRACK,
                                           distance_filter=dropouts)
        self.assertEqual(commands[-1][1].state, MotionState.STATION)
        moving_from = next(i for i, (_, c) in enumerate(commands) if c.speed > 0)
        self.assertFalse([c for _, c in commands[moving_from:] if c.state is MotionState.HOLD])

    def test_persistent_invalid_readings_still_stop(self):
        dead_after_4 = lambda t, d: None if t >= 4.0 else d
        commands, _, _ = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0), TRACK,
                                           distance_filter=dead_after_4)
        blind_limit = mission_cli.DEFAULT_LINE_MAX_BLIND_S
        late = [c for t, c in commands if t > 4.0 + blind_limit + TICK_S]
        self.assertTrue(late)
        self.assertTrue(all(c.speed == 0.0 for c in late))

    def test_no_ultrasound_at_all_never_moves(self):
        commands, _, _ = run_mission_track(SimConfig(box_cm=0.0, wall_cm=0.0, adc_noise_std=0.0), TRACK)
        self.assertTrue(all(c.speed == 0.0 for _, c in commands))


class LineGapTests(unittest.TestCase):
    @staticmethod
    def _gap(start_cm, end_cm):
        def gray(world, values):
            x, y = world.sensor_xy()
            if start_cm <= x < end_cm and abs(y) < 5.0:
                return simulation.GRAY_FLOOR
            return values
        return gray

    def test_four_cm_gap_on_the_straight_is_crossed(self):
        commands, _, _ = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0), TRACK,
                                               gray_filter=self._gap(30.0, 34.0))
        self.assertEqual(commands[-1][1].state, MotionState.STATION)

    def test_long_gap_still_blocks(self):
        commands, _, _ = run_mission_track(SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0), TRACK,
                                           gray_filter=self._gap(30.0, 45.0))
        self.assertEqual(commands[-1][1].state, MotionState.BLOCKED)
        self.assertEqual(commands[-1][1].speed, 0.0)


class SimCalibrationClampTests(unittest.TestCase):
    def test_real_values_with_tape_near_zero_give_a_loadable_calibration(self):
        with mock.patch.object(simulation, "GRAY_FLOOR", (793.0, 1086.0, 933.0)), \
                mock.patch.object(simulation, "GRAY_LINE", (6.0, 11.0, 403.0)), \
                mock.patch.object(simulation, "GRAY_MARK", (1127.0, 1400.0, 1439.0)), \
                tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "cal.json"
            write_sim_calibration(path)
            loaded = load_calibration(path)
        self.assertEqual(loaded.left.line.minimum, 0.0)
        self.assertEqual(loaded.left.line.mean, 6.0)


if __name__ == "__main__":
    unittest.main()
