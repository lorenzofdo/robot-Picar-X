from __future__ import annotations

import json
import os
import tempfile
import unittest

from pathlib import Path

from robotica.autonomy import MIN_SPEED, AutonomyConfig, DriveMode, MotionState
from robotica.grayscale_calibration import load_calibration, save_calibration
from robotica.line_drive import LineDrivePolicy
from robotica.line_follow import LineFollowConfig, LineFollowPolicy, StationMode
from robotica.simulation import SimConfig, SimWorld, Track, write_sim_calibration
from test_line_follow import make_calibration, mark_readings, readings
from test_mission_runner import World, build, start_at

CENTERED = readings(0.0, 1.0, 0.0)


def drive_policy(**line_config):
    line_config.setdefault("station_mode", StationMode.MARK)
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
    return LineDrivePolicy(autonomy, LineFollowPolicy(make_calibration(), LineFollowConfig(**line_config)))


def run(policy, steps, *, start=0.0, dt=0.05):
    out, now = [], start
    for distance, gray in steps:
        out.append(policy.step(distance, now, gray))
        now = round(now + dt, 6)
    return out


def run_until(policy, steps, start, dt=0.05):
    run(policy, steps, start=start, dt=dt)
    return round(start + len(steps) * dt, 6)


def started(policy):
    run(policy, [(150, CENTERED)] * 8)  # vía libre confirmada (0,3 s)
    return 0.4


class LineDrivePolicyTests(unittest.TestCase):
    def test_follows_line_after_clear_path_confirmation(self):
        policy = drive_policy()
        first = policy.step(150, 0.0, CENTERED)
        self.assertEqual(first.speed, 0.0)  # arranca parado
        t = started(policy)
        command = policy.step(150, t, CENTERED)
        self.assertEqual(command.state, MotionState.CRUISE)
        self.assertGreaterEqual(command.speed, 0.20)
        self.assertAlmostEqual(command.steer_deg, 0.0, delta=1.0)

    def test_steers_towards_line(self):
        policy = drive_policy()
        t = started(policy)
        right_side = policy.step(150, t, readings(0.0, 0.3, 1.0))  # línea bajo el sensor derecho
        self.assertGreater(right_side.steer_deg, 0)

    def test_obstacle_has_priority_over_line(self):
        policy = drive_policy()
        t = started(policy)
        command = policy.step(15, t, CENTERED)
        self.assertEqual((command.speed, command.state), (0.0, MotionState.HOLD))

    def test_resumes_after_obstacle_removed(self):
        policy = drive_policy()
        t = started(policy)
        run(policy, [(15, CENTERED)] * 4, start=t)
        resumed = run(policy, [(150, CENTERED)] * 10, start=t + 0.2)
        self.assertGreater(resumed[-1].speed, 0)

    def test_station_mark_stops(self):
        policy = drive_policy(station_confirm_s=0.1)
        t = started(policy)
        commands = run(policy, [(150, mark_readings())] * 5, start=t)
        self.assertEqual(commands[-1].state, MotionState.STATION)
        self.assertEqual(commands[-1].speed, 0.0)
        after = run(policy, [(150, CENTERED)] * 5, start=t + 0.5)
        self.assertTrue(all(c.state is MotionState.STATION and c.speed == 0.0 for c in after))

    def test_line_lost_blocks_and_never_resumes(self):
        policy = drive_policy(max_lost_s=0.2)
        t = started(policy)
        lost = readings(0.0, 0.0, 0.0)
        commands = run(policy, [(150, lost)] * 10, start=t)
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        later = run(policy, [(150, CENTERED)] * 10, start=t + 1.0)
        self.assertTrue(all(c.speed == 0.0 and c.state is MotionState.BLOCKED for c in later))

    def test_flickering_sensor_cannot_extend_blind_driving(self):
        policy = drive_policy(max_lost_s=0.5)
        t = started(policy)
        lost, invalid = readings(0.0, 0.0, 0.0), (None, None, None)
        steps = [(150, lost)] * 3 + [(150, invalid)] + [(150, lost)] * 3 + [(150, invalid)]
        commands = run(policy, steps * 3, start=t)
        moving_after = [c for i, c in enumerate(commands) if i * 0.05 > 0.55 and c.speed > 0]
        self.assertEqual(moving_after, [])
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)

    def test_obstacle_wait_does_not_reset_unseen_line_timer(self):
        policy = drive_policy(max_lost_s=0.5)
        t = started(policy)
        lost = readings(0.0, 0.0, 0.0)
        run(policy, [(150, lost)] * 4, start=t)  # 0,15 s sin línea
        run(policy, [(15, lost)] * 10, start=t + 0.2)  # espera por obstáculo
        after = run(policy, [(150, lost)] * 20, start=t + 0.7)
        # Revisión 10 dic: la espera no suma tiempo sin línea (antes bloqueaba nada más
        # reanudar), pero tampoco lo pone a cero: solo queda lo que faltaba de max_lost_s.
        moving = [c for c in after if c.speed > 0.0]
        self.assertTrue(moving)
        self.assertLessEqual(0.15 + 0.05 * len(moving), 0.5 + 1e-9)
        self.assertEqual((after[-1].state, after[-1].reason), (MotionState.BLOCKED, "LINE_NOT_SEEN_TIMEOUT"))

    def test_invalid_grayscale_stops_that_cycle(self):
        policy = drive_policy()
        t = started(policy)
        command = policy.step(150, t, (None, None, None))
        self.assertEqual(command.speed, 0.0)

    def test_speed_never_negative(self):
        policy = drive_policy()
        for command in run(policy, [(150, readings(0.0, 0.2, 1.0)), (10, CENTERED), (None, None)] * 10):
            self.assertGreaterEqual(command.speed, 0.0)


def recovery_policy(recover_line_s=1.5, **line_config):
    line_config.setdefault("station_mode", StationMode.MARK)
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
    line = LineFollowPolicy(make_calibration(), LineFollowConfig(**line_config))
    return LineDrivePolicy(autonomy, line, recover_line_s)


RIGHT_LINE = readings(0.0, 0.3, 1.0)  # línea vista a la derecha
LOST = readings(0.0, 0.0, 0.0)


class LineRecoveryTests(unittest.TestCase):
    def lose_line(self, policy, distance=150, seconds=1.0):
        t = started(policy)
        t = run_until(policy, [(150, RIGHT_LINE)] * 4, t)
        return run(policy, [(distance, LOST)] * int(seconds / 0.05), start=t), t

    def test_invalid_recover_line_s_is_rejected(self):
        for value in (-0.1, 3.1, True, "1", float("nan")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                recovery_policy(value)

    def test_disabled_by_default_blocks_like_before(self):
        policy = drive_policy()
        t = started(policy)
        commands = run(policy, [(150, RIGHT_LINE)] * 4 + [(150, LOST)] * 20, start=t)
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        self.assertNotIn("LINE_RECOVERING", [c.reason for c in commands])

    def test_recovers_towards_the_last_side_at_minimum_speed(self):
        commands, _ = self.lose_line(recovery_policy())
        recovering = [c for c in commands if c.reason == "LINE_RECOVERING"]
        self.assertTrue(recovering)
        for command in recovering:
            self.assertEqual((command.speed, command.state), (MIN_SPEED, MotionState.CRUISE))
            self.assertGreater(command.steer_deg, 0)  # línea vista a la derecha
        self.assertTrue(all(c.speed >= 0 for c in commands))

    def test_resumes_normal_following_when_the_line_returns(self):
        policy = recovery_policy()
        commands, t = self.lose_line(policy, seconds=0.9)
        after = run(policy, [(150, CENTERED)] * 6, start=t + 0.95)  # 0,25 s continuos
        self.assertEqual((after[-1].state, after[-1].reason), (MotionState.CRUISE, "LINE_TRACKED"))
        self.assertNotEqual(commands[-1].state, MotionState.BLOCKED)

    def test_one_cycle_false_mark_does_not_end_recovery_nor_reset_time(self):
        policy = recovery_policy(1.0)
        commands, t = self.lose_line(policy, seconds=0.9)
        false_mark = policy.step(150, t + 0.9, CENTERED)
        self.assertEqual(false_mark.reason, "LINE_RECOVERING")
        # la recuperación sigue contando desde el inicio: agota 1,0 s pese a la marca
        later = run(policy, [(150, LOST)] * 20, start=t + 0.95)
        self.assertEqual((later[-1].state, later[-1].reason), (MotionState.BLOCKED, "LINE_RECOVERY_EXHAUSTED"))

    def test_interrupted_following_restarts_the_continuous_window(self):
        policy = recovery_policy(3.0)
        _, t = self.lose_line(policy, seconds=0.9)
        now = t + 0.9
        for gray in (CENTERED, CENTERED, CENTERED, LOST, CENTERED, CENTERED, CENTERED):
            command = policy.step(150, now, gray)
            now += 0.05
            self.assertEqual(command.reason, "LINE_RECOVERING")  # 0,1 s seguidos no bastan

    def test_blind_budget_exhaustion_blocks_and_latches(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        line = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK))
        policy = LineDrivePolicy(autonomy, line, 3.0, blind_budget_s=1.0)
        commands, t = self.lose_line(policy, seconds=2.0)
        self.assertEqual((commands[-1].state, commands[-1].reason),
                         (MotionState.BLOCKED, "LINE_BLIND_BUDGET_EXHAUSTED"))
        later = run(policy, [(150, CENTERED)] * 10, start=t + 2.5)
        self.assertTrue(all(c.state is MotionState.BLOCKED for c in later))

    def test_blind_budget_is_validated(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        line = LineFollowPolicy(make_calibration())
        for value in (0.0, -1.0, 4.1, True, "4", float("nan")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                LineDrivePolicy(autonomy, line, 1.0, blind_budget_s=value)

    def test_exhausted_recovery_blocks_and_stays_blocked(self):
        policy = recovery_policy(1.0)
        commands, t = self.lose_line(policy, seconds=3.0)
        self.assertEqual((commands[-1].state, commands[-1].reason), (MotionState.BLOCKED, "LINE_RECOVERY_EXHAUSTED"))
        later = run(policy, [(150, CENTERED)] * 10, start=t + 4.0)
        self.assertTrue(all(c.speed == 0.0 and c.state is MotionState.BLOCKED for c in later))

    def test_obstacle_during_recovery_stops_and_has_priority(self):
        policy = recovery_policy(3.0)
        commands, t = self.lose_line(policy, seconds=0.9)
        self.assertEqual(commands[-1].reason, "LINE_RECOVERING")
        stopped = policy.step(15, t + 0.9, LOST)
        self.assertEqual((stopped.speed, stopped.state), (0.0, MotionState.HOLD))

    def test_needs_valid_and_free_ultrasound_while_recovering(self):
        policy = recovery_policy(3.0)
        _, t = self.lose_line(policy, seconds=0.9)
        now = t + 0.9
        for distance in (None, 30):
            with self.subTest(distance=distance):
                command = policy.step(distance, now, LOST)
                self.assertEqual(command.speed, 0.0)
                self.assertNotEqual(command.state, MotionState.CRUISE)
                now += 0.05

    def test_does_not_start_without_free_ultrasound_or_known_side(self):
        commands, _ = self.lose_line(recovery_policy(), distance=30)  # dentro de avoid_cm
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        self.assertNotIn("LINE_RECOVERING", [c.reason for c in commands])
        policy = recovery_policy()
        t = started(policy)
        commands = run(policy, [(150, LOST)] * 30, start=t)  # nunca vio la línea de lado
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        self.assertNotIn("LINE_RECOVERING", [c.reason for c in commands])

    def test_limited_number_of_recoveries(self):
        policy = recovery_policy(0.3)
        t = started(policy)
        states = []
        for _ in range(5):
            commands = run(policy, [(150, RIGHT_LINE)] * 4 + [(150, LOST)] * 14 + [(150, RIGHT_LINE)] * 2,
                           start=t)
            states.append(commands[-1].state)
            t += 1.2
        self.assertEqual(states[-1], MotionState.BLOCKED)
        self.assertEqual(states[0], MotionState.CRUISE)

    def test_sensor_invalid_during_recovery_does_not_move(self):
        policy = recovery_policy(3.0)
        _, t = self.lose_line(policy, seconds=0.9)
        command = policy.step(150, t + 0.9, (None, None, None))
        self.assertEqual(command.speed, 0.0)


def sim_recovery_run(track, speed, recover_line_s, wall_cm=150.0):
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "cal.json"
        write_sim_calibration(path)
        calibration = load_calibration(path)
    now = [1000.0]
    world = SimWorld(SimConfig(box_cm=0.0, wall_cm=wall_cm, adc_noise_std=0.0), clock=lambda: now[0], track=track)
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=25.0, avoid_cm=45.0, clear_cm=60.0,
                              cruise_speed=speed, avoid_speed=speed, clear_confirm_s=0.3)
    policy = LineDrivePolicy(autonomy, LineFollowPolicy(calibration), recover_line_s)
    elapsed, command = 0.0, None
    while elapsed < 90.0:
        command = policy.step(world.read_distance().value, elapsed, world.read_grayscale())
        if command.state in (MotionState.STATION, MotionState.BLOCKED):
            break
        if command.speed > 0:
            world.set_steering(command.steer_deg)
            world.drive_forward(command.speed)
        else:
            world.stop()
        now[0] += 0.1
        elapsed += 0.1
    return command


class SimulatedSharpCurveTests(unittest.TestCase):
    def test_sharp_curve_blocks_without_recovery_and_arrives_with_it(self):
        track = Track(lead_cm=40.0, radius_cm=15.0, arc_deg=60.0, tail_cm=50.0)
        for speed in (0.20, 0.30):
            with self.subTest(speed=speed):
                plain = sim_recovery_run(track, speed, 0.0)
                self.assertEqual((plain.state, plain.reason), (MotionState.BLOCKED, "LINE_NOT_SEEN_TIMEOUT"))
                recovered = sim_recovery_run(track, speed, 1.5)
                self.assertEqual(recovered.state, MotionState.STATION)

    def test_curve_too_sharp_exhausts_the_recovery_and_blocks(self):
        track = Track(lead_cm=40.0, radius_cm=12.0, arc_deg=75.0, tail_cm=50.0)
        command = sim_recovery_run(track, 0.30, 1.5)
        self.assertEqual((command.state, command.reason), (MotionState.BLOCKED, "LINE_RECOVERY_EXHAUSTED"))


class MissionLineModeTests(unittest.TestCase):
    def _runner(self, world, gray_of_t, drive_s=10.0):
        runner = build(world, drive_s=drive_s)
        runner._config = type(runner._config)(drive_s=drive_s, require_station=True)
        runner._policy_factory = lambda: drive_policy(station_confirm_s=0.1)
        runner._hooks.read_grayscale = lambda: gray_of_t(world.t)
        return runner

    def test_reaches_station_and_inspects(self):
        world = World()
        runner = self._runner(world, lambda t: mark_readings() if t > 2.0 else CENTERED)
        start_at(world, 0.2)
        world.exit_at = 4.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        snap = world.bus.latest()
        self.assertEqual(snap["local_decision"], "OK")
        self.assertIn(("forward", 0.30), world.events)

    def test_station_not_reached_in_time_stops_without_inspection(self):
        world = World()
        runner = self._runner(world, lambda t: CENTERED, drive_s=2.0)
        start_at(world, 0.2)
        world.exit_at = 4.0
        self.assertEqual(runner.run(), "STOPPED:MISSION")
        self.assertEqual(world.arbiter.latched.reason, "STATION_NOT_REACHED")
        self.assertEqual(world.bus.latest()["local_decision"], "UNKNOWN")

    def test_grayscale_read_error_stops(self):
        world = World()

        def broken(t):
            raise OSError("i2c")

        runner = self._runner(world, broken)
        start_at(world, 0.2)
        world.exit_at = 2.0
        runner.run()
        self.assertEqual([e for e in world.events if e[0] == "forward"], [])


class MissionCliLineTests(unittest.TestCase):
    def test_line_mode_requires_servo_and_valid_calibration(self):
        from test_mission_cli import CONFIRMED, run_main

        code, out = run_main([*CONFIRMED, "--modo", "linea"])
        self.assertEqual((code, json.loads(out)["reason"]), (2, "LINEA_REQUIRES_VERIFIED_STEERING_SERVO"))
        code, out = run_main([*CONFIRMED, "--modo", "linea", "--servo-verificado",
                              "--calibracion-grises", "no-existe.json"])
        self.assertTrue(json.loads(out)["reason"].startswith("GRAYSCALE_CALIBRATION_INVALID"))
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "cal.json")
            save_calibration(path, make_calibration())
            code, out = run_main([*CONFIRMED, "--modo", "linea", "--servo-verificado",
                                  "--calibracion-grises", path, "--grises", "A0,A0,A2"])
            self.assertEqual(json.loads(out)["reason"], "INVALID_GRAYSCALE_CHANNELS")
            code, out = run_main([*CONFIRMED, "--modo", "linea", "--servo-verificado",
                                  "--calibracion-grises", path, "--grises", "A2,A1,A0"])
            self.assertEqual(json.loads(out)["reason"], "GRAYSCALE_CHANNELS_MISMATCH")


class LeaveStationDriveTests(unittest.TestCase):
    MARKS = mark_readings()

    def test_gate_prevents_station_then_opens_for_next_bay(self):
        policy = drive_policy()
        t = started(policy)
        policy.leave_station(0.5)
        commands = run(policy, [(150, self.MARKS)] * 20, start=t)
        self.assertTrue(all(c.state is MotionState.CRUISE for c in commands))
        t = round(t + 1.0, 6)
        t = run_until(policy, [(150, CENTERED)] * 20, t)
        commands = run(policy, [(150, self.MARKS)] * 10, start=t)
        self.assertEqual(commands[-1].state, MotionState.STATION)

    def test_closed_gate_with_sustained_marks_blocks_station_gate_stuck(self):
        policy = drive_policy()
        t = started(policy)
        policy.leave_station(0.5)
        commands = run(policy, [(150, self.MARKS)] * 40, start=t)
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        self.assertEqual(commands[-1].reason, "STATION_GATE_STUCK")
        self.assertEqual(commands[-1].speed, 0.0)

    def test_gate_stuck_is_not_recovered_even_with_recovery_enabled(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        line = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK))
        policy = LineDrivePolicy(autonomy, line, recover_line_s=2.0)
        t = started(policy)
        run(policy, [(150, readings(0.0, 0.3, 1.0))] * 3, start=t)  # recuerda un lado
        policy.leave_station(0.5)
        commands = run(policy, [(150, self.MARKS)] * 50, start=t + 0.2)
        self.assertEqual(commands[-1].reason, "STATION_GATE_STUCK")
        self.assertNotIn("LINE_RECOVERING", [c.reason for c in commands])

    def test_all_line_lifted_robot_blocks_without_recovery(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        line = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK, max_all_line_s=1.0))
        policy = LineDrivePolicy(autonomy, line, recover_line_s=2.0)
        t = started(policy)
        run(policy, [(150, readings(0.0, 0.3, 1.0))] * 3, start=t)  # recuerda un lado
        commands = run(policy, [(150, readings(1, 1, 1))] * 40, start=t + 0.2)  # levantado: 3×LÍNEA
        self.assertEqual(commands[-1].reason, "ALL_LINE_TIMEOUT")
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        self.assertEqual(commands[-1].speed, 0.0)
        self.assertNotIn("LINE_RECOVERING", [c.reason for c in commands])

    def test_gate_mark_time_counts_in_blind_budget(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        line = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK))
        policy = LineDrivePolicy(autonomy, line, recover_line_s=2.0, blind_budget_s=0.5)
        t = started(policy)
        policy.leave_station(0.5)
        commands = run(policy, [(150, self.MARKS)] * 20, start=t)
        self.assertEqual(commands[-1].reason, "LINE_BLIND_BUDGET_EXHAUSTED")

    def test_leave_station_is_noop_when_already_in_station(self):
        policy = drive_policy()
        t = started(policy)
        commands = run(policy, [(150, self.MARKS)] * 10, start=t)
        self.assertEqual(commands[-1].state, MotionState.STATION)
        policy.leave_station(0.5)
        self.assertEqual(policy.step(150, t + 1.0, CENTERED).state, MotionState.STATION)

    def test_leave_station_is_noop_when_blocked(self):
        policy = drive_policy()
        t = started(policy)
        commands = run(policy, [(150, (None, None, None))] * 40, start=t)
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        policy.leave_station(0.5)
        self.assertEqual(policy.step(150, t + 5.0, CENTERED).state, MotionState.BLOCKED)

    def test_gate_persists_after_obstacle_wait(self):
        policy = drive_policy()
        t = started(policy)
        policy.leave_station(5.0)
        t = run_until(policy, [(150, self.MARKS)] * 4, t)
        t = run_until(policy, [(10, self.MARKS)] * 6, t)  # obstáculo: se para y se reinicia la línea
        commands = run(policy, [(150, self.MARKS)] * 20, start=t)
        self.assertNotIn(MotionState.STATION, [c.state for c in commands])
        self.assertTrue(any(c.state is MotionState.CRUISE for c in commands))

    def test_delegates_to_inner_line_policy(self):
        line = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK))
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.3)
        policy = LineDrivePolicy(autonomy, line)
        policy.leave_station(1.5, 0.4)
        self.assertTrue(line.station_gate_closed)


if __name__ == "__main__":
    unittest.main()
