"""Política pura del sorteo de obstáculos (AvoidManeuverPolicy): fases, lado, línea, guardas y velocidad."""

from __future__ import annotations

import unittest

from robotica.autonomy import MIN_SPEED, MotionState
from robotica.avoid_maneuver import (
    AVOID_BLOCKED, AVOID_LINE_NOT_FOUND, AVOID_MIN_POWER, MAX_AVOID_SPEED, AvoidConfig, AvoidManeuverPolicy,
)
from robotica.line_follow import ALL_LINE_REASON

FLOOR = (3000.0, 3000.0, 3000.0)
CENTER_LINE = (3000.0, 200.0, 3000.0)
LEFT_LINE = (200.0, 3000.0, 3000.0)
ALL_LINE = (200.0, 200.0, 200.0)
FREE_CM = 80.0


def classify(gray):
    if gray is None:
        return None
    return tuple("INVALID" if value is None else "LINE" if value < 1000 else "FLOOR" for value in gray)


def make(side="IZQUIERDA", *, steer=25.0, times=(1.0, 1.2, 3.0), stop_cm=25.0, speed=0.25, backup_s=0.0):
    # backup_s=0: las pruebas de fases/guardas comprueban la maniobra hacia delante tal cual era.
    config = AvoidConfig(side=side, steer_deg=steer, exit_s=times[0], parallel_s=times[1], return_max_s=times[2],
                         backup_s=backup_s)
    return AvoidManeuverPolicy(config, stop_cm=stop_cm, avoid_speed=speed, classify_gray=classify)


def drive(policy, until_s, *, distance=FREE_CM, gray=FLOOR, start_s=0.0, tick=0.1):
    """Ciclos de 0,1 s; ``gray`` y ``distance`` pueden ser funciones del tiempo. Devuelve [(t, orden)]."""
    out, t = [], start_s
    while t <= until_s + 1e-9:
        d = distance(t) if callable(distance) else distance
        g = gray(t) if callable(gray) else gray
        out.append((round(t, 2), policy.step(d, t, g)))
        t += tick
    return out


def at(commands, t):
    return next(command for time_s, command in commands if abs(time_s - t) < 1e-6)


class PhaseTests(unittest.TestCase):
    def test_left_side_exits_left_runs_straight_and_returns_right(self):
        policy = make("IZQUIERDA")
        commands = drive(policy, 3.0)
        self.assertEqual(at(commands, 0.5).steer_deg, -25.0)
        self.assertEqual(at(commands, 1.5).steer_deg, 0.0)
        self.assertEqual(at(commands, 2.5).steer_deg, 25.0)
        self.assertEqual(policy.maneuver_phase, "VUELTA")

    def test_right_side_mirrors_the_steering(self):
        commands = drive(make("DERECHA", steer=20.0), 3.0)
        self.assertEqual(at(commands, 0.5).steer_deg, 20.0)
        self.assertEqual(at(commands, 1.5).steer_deg, 0.0)
        self.assertEqual(at(commands, 2.5).steer_deg, -20.0)

    def test_phase_changes_exactly_at_the_configured_times(self):
        policy = make(times=(0.5, 0.7, 2.0))
        seen, t = {}, 0.0
        while t <= 3.0:
            policy.step(FREE_CM, round(t, 2), FLOOR)
            seen.setdefault(policy.maneuver_phase, round(t, 2))
            t += 0.1
        self.assertEqual(seen, {"SALIDA": 0.0, "PARALELO": 0.5, "VUELTA": 1.2})

    def test_time_is_relative_to_the_first_step(self):
        commands = drive(make(), 105.0, start_s=100.0)
        self.assertEqual(at(commands, 100.5).steer_deg, -25.0)
        self.assertEqual(at(commands, 101.5).steer_deg, 0.0)

    def test_every_moving_order_is_forward_and_within_the_speed_cap(self):
        for configured in (0.2, 0.25, 0.3, 0.6):
            commands = drive(make(speed=configured), 3.0)
            for _, command in commands:
                self.assertGreaterEqual(command.speed, MIN_SPEED)
                expected = max(AVOID_MIN_POWER, min(configured, MAX_AVOID_SPEED))  # mínimo 0,4: si no, una rueda se clava
                self.assertAlmostEqual(command.speed, expected)
                self.assertEqual(command.state, MotionState.CRUISE)

    def test_never_negative_speed_even_when_blocked(self):
        commands = drive(make(), 6.0)
        self.assertTrue(all(command.speed >= 0 for _, command in commands))


class LineDetectionTests(unittest.TestCase):
    def test_two_consecutive_line_readings_in_return_finish_the_maneuver(self):
        policy = make()
        commands = drive(policy, 3.0, gray=lambda t: CENTER_LINE if t >= 2.4 else FLOOR)
        done = [c for _, c in commands if c.reason == "AVOID_DONE"]
        self.assertTrue(policy.finished)
        self.assertEqual((done[0].speed, done[0].steer_deg, done[0].state), (0.0, 0.0, MotionState.HOLD))
        self.assertEqual(at(commands, 2.4).reason, "AVOID_VUELTA")  # la 1.ª lectura aún no basta
        self.assertEqual(at(commands, 2.5).reason, "AVOID_DONE")

    def test_a_single_line_reading_is_not_enough(self):
        policy = make()
        drive(policy, 3.0, gray=lambda t: CENTER_LINE if abs(t - 2.4) < 0.01 else FLOOR)
        self.assertFalse(policy.finished)

    def test_any_channel_counts_not_only_the_center(self):
        policy = make()
        drive(policy, 3.0, gray=lambda t: LEFT_LINE if t >= 2.4 else FLOOR)
        self.assertTrue(policy.finished)

    def test_line_under_the_robot_at_the_start_is_ignored_until_the_return(self):
        policy = make()
        drive(policy, 2.0, gray=CENTER_LINE)  # sale encima de la línea: SALIDA y PARALELO no la buscan
        self.assertFalse(policy.finished)

    def test_invalid_gray_readings_never_count_as_line(self):
        policy = make()
        drive(policy, 4.5, gray=None)
        self.assertFalse(policy.finished)


class GuardTests(unittest.TestCase):
    def test_return_phase_without_line_ends_as_line_not_found(self):
        policy = make()
        commands = drive(policy, 5.5)
        last = commands[-1][1]
        self.assertEqual((last.state, last.reason, last.speed), (MotionState.BLOCKED, AVOID_LINE_NOT_FOUND, 0.0))
        self.assertEqual(at(commands, 5.0).reason, "AVOID_VUELTA")  # la VUELTA dura hasta 1 + 1,2 + 3 = 5,2 s
        self.assertEqual(at(commands, 5.3).reason, AVOID_LINE_NOT_FOUND)

    def test_blocked_is_latched(self):
        policy = make()
        drive(policy, 5.5)
        later = policy.step(FREE_CM, 6.0, CENTER_LINE)
        self.assertEqual((later.state, later.reason), (MotionState.BLOCKED, AVOID_LINE_NOT_FOUND))

    def test_obstacle_closer_than_stop_and_than_entry_margin_blocks(self):
        policy = make(stop_cm=25.0)
        commands = drive(policy, 1.0, distance=lambda t: 24.0 if t < 0.3 else 16.0)
        self.assertEqual(at(commands, 0.2).state, MotionState.CRUISE)  # al empezar ya está a ~stop_cm
        blocked = at(commands, 0.3)
        self.assertEqual((blocked.state, blocked.reason, blocked.speed), (MotionState.BLOCKED, AVOID_BLOCKED, 0.0))

    def test_approach_within_the_entry_margin_does_not_block(self):
        commands = drive(make(stop_cm=25.0), 0.9, distance=lambda t: 24.0 if t < 0.3 else 18.0)
        self.assertTrue(all(c.state is MotionState.CRUISE for _, c in commands))

    def test_obstacle_at_entry_distance_does_not_block(self):
        commands = drive(make(stop_cm=25.0), 0.9, distance=24.0)
        self.assertTrue(all(c.state is MotionState.CRUISE for _, c in commands))

    def test_very_close_obstacle_after_free_entry_blocks(self):
        commands = drive(make(stop_cm=25.0), 1.0, distance=lambda t: FREE_CM if t < 0.5 else 15.0)
        self.assertEqual(at(commands, 0.5).reason, AVOID_BLOCKED)

    def test_first_reading_of_5_cm_does_not_disable_the_guard(self):
        commands = drive(make(stop_cm=25.0), 1.0, distance=lambda t: 5.0 if t < 0.05 else 40.0)
        self.assertEqual(at(commands, 0.0).reason, AVOID_BLOCKED)  # 5 < suelo absoluto de 10 cm
        # entrada ruidosa baja (12) con el resto libre: la mediana de 3 la corrige y 11 cm sigue bloqueando
        commands = drive(make(stop_cm=25.0), 1.0, distance=lambda t: 12.0 if t < 0.05 else (40.0 if t < 0.35 else 11.0))
        self.assertEqual(at(commands, 0.4).reason, AVOID_BLOCKED)

    def test_object_below_stop_cm_in_parallel_phase_blocks(self):
        commands = drive(make(stop_cm=25.0), 2.0, distance=lambda t: 24.0 if t >= 1.05 else FREE_CM)
        self.assertEqual(at(commands, 1.0).state, MotionState.CRUISE)
        self.assertEqual(at(commands, 1.1).reason, AVOID_BLOCKED)

    def test_object_below_stop_cm_in_return_phase_blocks(self):
        commands = drive(make(stop_cm=25.0), 3.0, distance=lambda t: 24.0 if t >= 2.5 else FREE_CM)
        self.assertEqual(at(commands, 2.5).reason, AVOID_BLOCKED)

    def test_sustained_invalid_distance_blocks_after_0_3_s(self):
        commands = drive(make(), 1.0, distance=lambda t: None if t >= 0.2 else FREE_CM)
        self.assertEqual(at(commands, 0.4).state, MotionState.CRUISE)  # 0,2 s sin lectura aún se toleran
        self.assertEqual(at(commands, 0.6).reason, AVOID_BLOCKED)

    def test_brief_invalid_distance_is_tolerated_and_resets(self):
        commands = drive(make(), 2.0, distance=lambda t: None if 0.2 <= t <= 0.3 or 0.8 <= t <= 0.9 else FREE_CM)
        self.assertTrue(all(c.state is MotionState.CRUISE for _, c in commands))

    def test_three_sensors_on_line_block_like_the_line_mode(self):
        commands = drive(make(), 1.0, gray=ALL_LINE)
        self.assertEqual(at(commands, 0.0).state, MotionState.CRUISE)
        self.assertEqual((at(commands, 0.1).state, at(commands, 0.1).reason), (MotionState.BLOCKED, ALL_LINE_REASON))

    def test_non_finite_time_blocks(self):
        command = make().step(FREE_CM, float("nan"), FLOOR)
        self.assertEqual(command.state, MotionState.BLOCKED)


class ClearAheadTests(unittest.TestCase):
    """17-dic: la SALIDA dura al menos exit_s y sigue girando mientras el ultrasonido vea el obstáculo."""

    def test_keeps_turning_while_the_obstacle_is_still_ahead(self):
        policy = make()  # stop_cm 25: libre por encima de 45 cm
        commands = drive(policy, 4.0, distance=lambda t: 30.0 if t < 2.0 - 1e-9 else FREE_CM)
        self.assertEqual(at(commands, 1.5).reason, "AVOID_SALIDA")  # antes cambiaba a PARALELO en 1,0 s
        self.assertEqual(at(commands, 2.0).reason, "AVOID_SALIDA")  # 1.ª lectura libre: aún no basta
        self.assertEqual(at(commands, 2.1).reason, "AVOID_PARALELO")  # 2.ª lectura libre
        self.assertEqual(at(commands, 3.2).reason, "AVOID_PARALELO")  # PARALELO dura 1,2 s desde ahí
        self.assertEqual(at(commands, 3.4).reason, "AVOID_VUELTA")

    def test_no_echo_counts_as_clear(self):
        commands = drive(make(), 2.0, distance=lambda t: 30.0 if t < 1.5 - 1e-9 else 400.0)
        self.assertEqual(at(commands, 1.5).reason, "AVOID_SALIDA")
        self.assertEqual(at(commands, 1.6).reason, "AVOID_PARALELO")

    def test_a_single_clear_reading_between_obstacle_readings_does_not_end_the_exit(self):
        commands = drive(make(), 2.0, distance=lambda t: FREE_CM if abs(t - 1.2) < 1e-6 else 30.0)
        self.assertEqual(at(commands, 1.3).reason, "AVOID_SALIDA")
        self.assertEqual(at(commands, 2.0).reason, "AVOID_SALIDA")

    def test_exit_is_capped_and_then_goes_on_as_before(self):
        commands = drive(make(), 3.5, distance=30.0)  # siempre lo ve, pero no se acerca
        self.assertEqual(at(commands, 2.9).reason, "AVOID_SALIDA")
        self.assertEqual(at(commands, 3.1).reason, "AVOID_PARALELO")

    def test_clear_before_exit_s_keeps_the_old_timing(self):
        always_free = drive(make(), 4.0)  # comportamiento de antes
        free_later = drive(make(), 4.0, distance=lambda t: 30.0 if t < 0.5 - 1e-9 else FREE_CM)
        self.assertEqual([(t, c.reason, c.steer_deg, c.speed) for t, c in free_later],
                         [(t, c.reason, c.steer_deg, c.speed) for t, c in always_free])

    def test_still_blocks_if_it_gets_too_close_while_turning_longer(self):
        policy = make()
        commands = drive(policy, 2.5, distance=lambda t: 30.0 if t < 1.8 - 1e-9 else 12.0)
        self.assertEqual(at(commands, 1.8).reason, AVOID_BLOCKED)
        self.assertEqual(at(commands, 1.8).speed, 0.0)


class BackupFirstTests(unittest.TestCase):
    """17-dic: si empieza pegado (< stop_cm - 5), primero marcha atrás recta hasta stop_cm (tope 1 s)."""

    def policy(self, side="IZQUIERDA"):
        return AvoidManeuverPolicy(AvoidConfig(side=side), stop_cm=25.0, avoid_speed=0.25, classify_gray=classify)

    def test_too_close_reverses_straight_first(self):
        commands = drive(self.policy(), 0.5, distance=12.0)
        first = at(commands, 0.0)
        self.assertEqual((first.reason, first.reverse, first.steer_deg), ("AVOID_ATRAS", True, 0.0))
        self.assertEqual(first.speed, AVOID_MIN_POWER)

    def test_reverse_ends_when_the_sensor_reads_enough_distance_then_turns_hard(self):
        commands = drive(self.policy(), 3.0, distance=lambda t: 12.0 if t < 0.4 - 1e-9 else FREE_CM)
        self.assertEqual(at(commands, 0.3).reason, "AVOID_ATRAS")
        exit_cmd = at(commands, 0.5)
        self.assertEqual((exit_cmd.reason, exit_cmd.reverse, exit_cmd.steer_deg), ("AVOID_SALIDA", False, -25.0))
        self.assertEqual(at(commands, 1.5).reason, "AVOID_PARALELO")  # 0,4 s atrás + 1 s de salida

    def test_reverse_is_capped_at_backup_s(self):
        commands = drive(self.policy(), 1.5, distance=lambda t: 12.0 if t < 1.0 - 1e-9 else 40.0)
        self.assertTrue(at(commands, 0.5).reverse)
        self.assertEqual(at(commands, 0.9).reason, "AVOID_ATRAS")
        self.assertFalse(at(commands, 1.1).reverse)

    def test_far_enough_skips_the_reverse_and_keeps_the_old_maneuver(self):
        old = drive(make(), 4.0)  # sin marcha atrás
        new = drive(self.policy(), 4.0)  # 80 cm: no retrocede
        self.assertEqual([(t, c.reason, c.steer_deg) for t, c in new], [(t, c.reason, c.steer_deg) for t, c in old])

    def test_at_the_normal_stop_distance_it_does_not_reverse(self):
        self.assertFalse(self.policy().step(24.0, 0.0, FLOOR).reverse)

    def test_no_echo_counts_as_far(self):
        self.assertFalse(self.policy().step(400.0, 0.0, FLOOR).reverse)

    def test_lifted_robot_stops_even_while_reversing(self):
        commands = drive(self.policy(), 0.5, distance=10.0, gray=ALL_LINE)
        self.assertEqual((commands[-1][1].reason, commands[-1][1].speed), (ALL_LINE_REASON, 0.0))

    def test_backup_time_is_validated(self):
        with self.assertRaises(ValueError):
            AvoidConfig(backup_s=5.0)


class ConfigTests(unittest.TestCase):
    def test_defaults_match_the_contract(self):
        config = AvoidConfig()
        self.assertEqual((config.side, config.steer_deg, config.exit_s, config.parallel_s, config.return_max_s),
                         ("IZQUIERDA", 25.0, 1.0, 1.2, 3.0))

    def test_out_of_range_values_are_rejected(self):
        for kwargs in ({"side": "ARRIBA"}, {"steer_deg": 9.0}, {"steer_deg": 36.0}, {"exit_s": 0.1},
                       {"exit_s": 3.5}, {"parallel_s": -0.1}, {"return_max_s": 0.2},
                       {"exit_s": 3.0, "parallel_s": 3.0, "return_max_s": 3.0}, {"steer_deg": float("nan")},
                       {"steer_deg": True}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                AvoidConfig(**kwargs)

    def test_policy_rejects_bad_inputs(self):
        with self.assertRaises(ValueError):
            AvoidManeuverPolicy(AvoidConfig(), stop_cm=25.0, avoid_speed=0.1, classify_gray=classify)
        with self.assertRaises(ValueError):
            AvoidManeuverPolicy(AvoidConfig(), stop_cm=0.0, avoid_speed=0.25, classify_gray=classify)
        with self.assertRaises(ValueError):
            AvoidManeuverPolicy(AvoidConfig(), stop_cm=25.0, avoid_speed=0.25, classify_gray=None)


if __name__ == "__main__":
    unittest.main()
