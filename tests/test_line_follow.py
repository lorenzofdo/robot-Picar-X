"""Pruebas de la política de seguimiento de línea; sin hardware ni SDK."""

import math
import random
import unittest

from robotica.autonomy import MAX_STEER_DEG
from robotica.grayscale_calibration import ChannelCalibration, GrayscaleCalibration, SurfaceStats
from robotica.line_follow import (
    LineFollowConfig,
    LineFollowPolicy,
    LineState,
    StationMode,
)


def stats(mean, std=5.0):
    return SurfaceStats(mean, std, mean - 3 * std, mean + 3 * std, 20)


def channel(name, floor, line, mark=None):
    return ChannelCalibration(name, stats(floor), stats(line), stats(mark) if mark is not None else None)


# Izquierdo y central: la línea da valores MENORES; derecho (A2): MAYORES (invertido).
FLOOR = {"L": 1200.0, "C": 1300.0, "R": 400.0}
LINE = {"L": 400.0, "C": 450.0, "R": 1300.0}
MARK = {"L": 2400.0, "C": 2500.0, "R": 2600.0}


def make_calibration(with_mark=True):
    marks = MARK if with_mark else {"L": None, "C": None, "R": None}
    return GrayscaleCalibration(
        channel("A0", FLOOR["L"], LINE["L"], marks["L"]),
        channel("A1", FLOOR["C"], LINE["C"], marks["C"]),
        channel("A2", FLOOR["R"], LINE["R"], marks["R"]),
    )


def readings(pl, pc, pr):
    """Lecturas ADC para posiciones 0 (suelo)..1 (línea) por sensor."""
    return tuple(FLOOR[k] + p * (LINE[k] - FLOOR[k]) for k, p in zip("LCR", (pl, pc, pr)))


def mark_readings():
    return MARK["L"], MARK["C"], MARK["R"]


def policy(**config):
    config.setdefault("station_mode", StationMode.OFF)
    return LineFollowPolicy(make_calibration(), LineFollowConfig(**config))


class ConfigTests(unittest.TestCase):
    def test_tuned_defaults_are_kept_after_the_simulation_sweep(self):
        config = LineFollowConfig()
        self.assertEqual((config.kp_deg, config.kd_deg_s), (22.0, 1.5))

    def test_defaults_are_valid(self):
        config = LineFollowConfig()
        self.assertLessEqual(config.max_steer_deg, MAX_STEER_DEG)
        self.assertEqual(config.station_mode, StationMode.MARK)

    def test_invalid_values_rejected(self):
        for kwargs in ({"kp_deg": 0}, {"kp_deg": float("nan")}, {"kd_deg_s": -1}, {"max_steer_deg": 26},
                       {"min_speed_factor": 0}, {"min_speed_factor": 1.5}, {"max_lost_s": 2},
                       {"station_confirm_s": 0}, {"d_filter": 0}, {"station_mode": "MARK"},
                       {"kp_deg": True}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                LineFollowConfig(**kwargs)

    def test_mark_mode_requires_marked_calibration(self):
        with self.assertRaises(ValueError):
            LineFollowPolicy(make_calibration(with_mark=False), LineFollowConfig())
        LineFollowPolicy(make_calibration(with_mark=False), LineFollowConfig(station_mode=StationMode.CROSS))

    def test_poor_calibration_rejected(self):
        bad = GrayscaleCalibration(channel("A0", 1200, 1210), channel("A1", 1300, 450), channel("A2", 400, 1300))
        with self.assertRaises(ValueError):
            LineFollowPolicy(bad, LineFollowConfig(station_mode=StationMode.OFF))


class FollowingTests(unittest.TestCase):
    def test_centered_line_goes_straight_at_full_speed(self):
        command = policy().step(*readings(0, 1, 0), 0.0)
        self.assertEqual(command.state, LineState.FOLLOWING)
        self.assertAlmostEqual(command.steer_deg, 0.0)
        self.assertAlmostEqual(command.speed_factor, 1.0)

    def test_line_on_left_steers_left(self):
        command = policy().step(*readings(1, 0.3, 0), 0.0)
        self.assertLess(command.steer_deg, 0)
        self.assertLess(command.error, 0)

    def test_line_on_right_steers_right_with_inverted_channel(self):
        # El canal derecho (A2) es invertido: la calibración lo compensa.
        command = policy().step(*readings(0, 0.3, 1), 0.0)
        self.assertGreater(command.steer_deg, 0)

    def test_steering_is_symmetric(self):
        a = policy().step(*readings(1, 0.5, 0), 0.0)
        b = policy().step(*readings(0, 0.5, 1), 0.0)
        self.assertAlmostEqual(a.steer_deg, -b.steer_deg)

    def test_steering_never_exceeds_limit(self):
        p = policy(kp_deg=100.0, kd_deg_s=20.0)
        for t, vals in enumerate((readings(1, 0, 0), readings(0, 0, 1), readings(1, 0, 0))):
            command = p.step(*vals, t * 0.02)
            self.assertLessEqual(abs(command.steer_deg), MAX_STEER_DEG)

    def test_curve_reduces_speed_within_range(self):
        straight = policy().step(*readings(0, 1, 0), 0.0)
        curve = policy().step(*readings(0, 0, 1), 0.0)
        self.assertLess(curve.speed_factor, straight.speed_factor)
        self.assertGreaterEqual(curve.speed_factor, 0.7 - 1e-9)
        self.assertGreater(curve.speed_factor, 0.0)

    def test_derivative_adds_lead_to_fast_error_change(self):
        p = policy(kp_deg=10.0, kd_deg_s=5.0, d_filter=1.0)
        p.step(*readings(0, 1, 0), 0.0)
        # El error pasa de 0 a +0.5 en 0.1 s: la derivada suma giro a la derecha.
        with_d = p.step(*readings(0, 0.7, 0.7), 0.1)
        no_d = policy(kp_deg=10.0, kd_deg_s=0.0).step(*readings(0, 0.7, 0.7), 0.0)
        self.assertGreater(with_d.steer_deg, no_d.steer_deg)

    def test_numeric_noise_values_in_calibration_range_are_clipped(self):
        command = policy().step(0.0, 4095.0, 0.0, 0.0)  # fuera del rango calibrado pero válidos
        self.assertIn(command.state, (LineState.FOLLOWING, LineState.LINE_LOST))
        self.assertLessEqual(abs(command.steer_deg), MAX_STEER_DEG)


class LostLineTests(unittest.TestCase):
    def test_brief_loss_holds_last_steer(self):
        p = policy(max_lost_s=0.5)
        followed = p.step(*readings(0, 0.2, 1), 0.0)
        lost = p.step(*readings(0, 0, 0), 0.1)
        self.assertEqual(lost.state, LineState.LINE_LOST)
        self.assertEqual(lost.steer_deg, followed.steer_deg)
        self.assertGreater(lost.speed_factor, 0)
        again = p.step(*readings(0, 1, 0), 0.3)
        self.assertEqual(again.state, LineState.FOLLOWING)

    def test_long_loss_stops_and_latches(self):
        p = policy(max_lost_s=0.5)
        p.step(*readings(0, 1, 0), 0.0)
        p.step(*readings(0, 0, 0), 0.1)
        stopped = p.step(*readings(0, 0, 0), 0.7)
        self.assertEqual(stopped.state, LineState.LINE_LOST)
        self.assertEqual(stopped.speed_factor, 0.0)
        self.assertEqual(stopped.steer_deg, 0.0)
        self.assertEqual(stopped.reason, "LINE_LOST_TIMEOUT")
        # Enclavado: ver la línea otra vez no reanuda solo.
        self.assertEqual(p.step(*readings(0, 1, 0), 0.8).speed_factor, 0.0)
        p.reset()
        self.assertGreater(p.step(*readings(0, 1, 0), 1.0).speed_factor, 0.0)


class SensorInvalidTests(unittest.TestCase):
    def test_invalid_readings_stop(self):
        for bad in (None, float("nan"), float("inf"), -1.0, 5000.0, "1000", True):
            with self.subTest(bad=bad):
                command = policy().step(bad, 450.0, 1300.0, 0.0)
                self.assertEqual(command.state, LineState.SENSOR_INVALID)
                self.assertEqual(command.speed_factor, 0.0)
                self.assertEqual(command.steer_deg, 0.0)

    def test_recovers_after_valid_readings_and_time_backwards_stops(self):
        p = policy()
        p.step(*readings(0, 1, 0), 1.0)
        self.assertEqual(p.step(None, None, None, 1.1).state, LineState.SENSOR_INVALID)
        self.assertEqual(p.step(*readings(0, 1, 0), 1.2).state, LineState.FOLLOWING)
        self.assertEqual(p.step(*readings(0, 1, 0), 1.0).state, LineState.SENSOR_INVALID)
        self.assertEqual(p.step(*readings(0, 1, 0), math.nan).speed_factor, 0.0)


class StationTests(unittest.TestCase):
    def test_mark_confirmed_by_time(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_confirm_s=0.3))
        first = p.step(*mark_readings(), 0.0)
        self.assertEqual(first.state, LineState.FOLLOWING)
        self.assertEqual(first.reason, "STATION_CONFIRMING")
        self.assertLessEqual(first.speed_factor, 0.7)
        arrived = p.step(*mark_readings(), 0.31)
        self.assertEqual(arrived.state, LineState.STATION)
        self.assertEqual(arrived.speed_factor, 0.0)
        # Enclavada.
        self.assertEqual(p.step(*readings(0, 1, 0), 0.4).state, LineState.STATION)
        p.reset()
        self.assertEqual(p.step(*readings(0, 1, 0), 1.0).state, LineState.FOLLOWING)

    def test_interrupted_mark_restarts_confirmation(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_confirm_s=0.3))
        p.step(*mark_readings(), 0.0)
        p.step(*readings(0, 1, 0), 0.2)  # la marca desaparece
        self.assertEqual(p.step(*mark_readings(), 0.35).state, LineState.FOLLOWING)
        self.assertEqual(p.step(*mark_readings(), 0.70).state, LineState.STATION)

    def test_partial_mark_is_not_a_station(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_confirm_s=0.1))
        left, center, _ = mark_readings()
        for i in range(10):
            # Sin canal en LÍNEA la marca no se sigue: línea perdida (y bloqueo tras max_lost_s), nunca bahía.
            self.assertNotEqual(p.step(left, center, FLOOR["R"], i * 0.05).state, LineState.STATION)

    def test_cross_mode_three_on_line(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.CROSS,
                                                                   station_confirm_s=0.2))
        p.step(*readings(0, 1, 0), 0.0)  # la banda solo cuenta tras ver la línea normal (test_bahia_cruce)
        self.assertEqual(p.step(*readings(1, 1, 1), 0.1).state, LineState.FOLLOWING)
        self.assertEqual(p.step(*readings(1, 1, 1), 0.35).state, LineState.STATION)

    def test_off_mode_never_declares_station(self):
        p = policy()
        for i in range(20):
            self.assertEqual(p.step(*readings(1, 1, 1), i * 0.1).state, LineState.FOLLOWING)


class AllLineBoundTests(unittest.TestCase):
    """Robot levantado, sombra o moqueta oscura: los tres canales en LÍNEA no pueden ir a ciegas sin fin."""

    def test_all_line_latches_after_max_all_line_s_in_mark_mode(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK, max_all_line_s=1.0))
        for i in range(10):
            self.assertEqual(p.step(*readings(1, 1, 1), i * 0.1).state, LineState.FOLLOWING)
        cmd = p.step(*readings(1, 1, 1), 1.1)
        self.assertEqual(cmd.state, LineState.LINE_LOST)
        self.assertEqual(cmd.reason, "ALL_LINE_TIMEOUT")
        self.assertEqual(cmd.speed_factor, 0.0)
        self.assertEqual(p.step(*readings(0, 1, 0), 1.2).state, LineState.LINE_LOST)  # enclavado

    def test_all_line_counter_resets_when_line_is_normal_again(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK, max_all_line_s=1.0))
        t = 0.0
        for _ in range(3):
            for _ in range(8):
                self.assertEqual(p.step(*readings(1, 1, 1), t).state, LineState.FOLLOWING)
                t += 0.1
            self.assertEqual(p.step(*readings(0, 1, 0), t).state, LineState.FOLLOWING)
            t += 0.1

    def test_invalid_readings_interleaved_do_not_reset_the_bound(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.MARK, max_all_line_s=1.0))
        reasons = []
        for i in range(20):
            gray = (None, None, None) if i % 4 == 3 else readings(1, 1, 1)
            reasons.append(p.step(*gray, i * 0.1).reason)
        self.assertIn("ALL_LINE_TIMEOUT", reasons)

    def test_off_mode_is_also_bounded(self):
        p = policy(max_all_line_s=0.5)
        p.step(*readings(1, 1, 1), 0.0)
        self.assertEqual(p.step(*readings(1, 1, 1), 0.6).reason, "ALL_LINE_TIMEOUT")

    def test_cross_mode_is_not_affected(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_mode=StationMode.CROSS,
                                                                   station_confirm_s=0.2, max_all_line_s=0.1))
        p.step(*readings(0, 1, 0), 0.0)  # ya armado: vio la línea normal antes de la banda
        p.step(*readings(1, 1, 1), 0.1)
        self.assertEqual(p.step(*readings(1, 1, 1), 0.35).state, LineState.STATION)

    def test_max_all_line_s_is_validated(self):
        for bad in (0, -1, 11, float("nan"), True):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    LineFollowConfig(max_all_line_s=bad)


# --- simulación cinemática --------------------------------------------------------

WHEELBASE_M = 0.095
SENSOR_AHEAD_M = 0.12  # delante del eje trasero
SENSOR_SPACING_M = 0.02
LINE_HALF_WIDTH_M = 0.0095  # cinta de ~1,9 cm
SENSOR_BLUR_M = 0.003
SERVO_TAU_S = 0.08
CONTROL_DT_S = 0.05
NOMINAL_SPEED_MS = 0.20
ADC_NOISE_STD = 25.0


class Track:
    """Recta, arco de radio R (90 grados, a izquierda o derecha) y recta final."""

    def __init__(self, radius=0.5, lead=0.5, tail=0.6, turn_left=True):
        self.radius, self.lead, self.tail, self.sign = radius, lead, tail, 1.0 if turn_left else -1.0
        self.arc_len = radius * math.pi / 2
        self.length = lead + self.arc_len + tail

    def distance(self, x, y):
        """Distancia mínima del punto a la línea (en espejo si gira a la derecha)."""
        y = y * self.sign
        best = _seg_dist(x, y, 0.0, 0.0, self.lead, 0.0)
        cx, cy = self.lead, self.radius
        angle = math.atan2(y - cy, x - cx)  # el arco va de -90 a 0 grados
        angle = min(0.0, max(-math.pi / 2, angle))
        px, py = cx + self.radius * math.cos(angle), cy + self.radius * math.sin(angle)
        best = min(best, math.hypot(x - px, y - py))
        end_x, end_y = self.lead + self.radius, self.radius
        return min(best, _seg_dist(x, y, end_x, end_y, end_x, end_y + self.tail))

    def progress_done(self, x, y):
        y = y * self.sign
        return y >= self.radius + self.tail - 0.16 and x > self.lead + self.radius - 0.1


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def simulate(policy_, track, *, seed=0, offset_m=0.01, heading_deg=5.0, noise=ADC_NOISE_STD,
             max_time_s=40.0, speed_ms=NOMINAL_SPEED_MS):
    """Devuelve (terminó, estado final, error lateral máximo del eje central en m, tiempo)."""
    rng = random.Random(seed)
    x, y, theta = 0.0, offset_m, math.radians(heading_deg)
    steer_actual = 0.0
    t = 0.0
    max_err = 0.0
    last_state = None
    while t < max_time_s:
        cos_t, sin_t = math.cos(theta), math.sin(theta)
        sensor_values = []
        for lateral in (SENSOR_SPACING_M, 0.0, -SENSOR_SPACING_M):  # izquierda = +y del robot
            sx = x + SENSOR_AHEAD_M * cos_t - lateral * sin_t
            sy = y + SENSOR_AHEAD_M * sin_t + lateral * cos_t
            d = track.distance(sx, sy)
            coverage = 1.0 / (1.0 + math.exp((d - LINE_HALF_WIDTH_M) / SENSOR_BLUR_M))
            sensor_values.append(coverage)
            max_err = max(max_err, d) if lateral == 0.0 else max_err
        raw = [FLOOR[k] + c * (LINE[k] - FLOOR[k]) + rng.gauss(0.0, noise)
               for k, c in zip("LCR", sensor_values)]
        raw = [min(4095.0, max(0.0, v)) for v in raw]
        command = policy_.step(*raw, t)
        last_state = command
        if command.state is not LineState.FOLLOWING and command.state is not LineState.LINE_LOST:
            return False, command, max_err, t
        if command.speed_factor == 0.0:
            return False, command, max_err, t
        if track.progress_done(x, y):
            return True, command, max_err, t
        # Dinámica: servo de primer orden y modelo de bicicleta (positivo = derecha = -yaw).
        alpha = 1.0 - math.exp(-CONTROL_DT_S / SERVO_TAU_S)
        steer_actual += alpha * (command.steer_deg - steer_actual)
        v = speed_ms * command.speed_factor
        theta -= v / WHEELBASE_M * math.tan(math.radians(steer_actual)) * CONTROL_DT_S
        x += v * math.cos(theta) * CONTROL_DT_S
        y += v * math.sin(theta) * CONTROL_DT_S
        t += CONTROL_DT_S
    return False, last_state, max_err, t


class SimulationTests(unittest.TestCase):
    def test_follows_smooth_curve_without_losing_line(self):
        for turn_left in (True, False):
            for seed in range(8):
                with self.subTest(turn_left=turn_left, seed=seed):
                    ok, command, max_err, _ = simulate(policy(), Track(radius=0.5, turn_left=turn_left),
                                                       seed=seed)
                    self.assertTrue(ok, f"no completó: {command}")
                    self.assertLess(max_err, 0.03)  # la línea siempre bajo el sensor central (±~1 cm + margen)

    def test_follows_with_initial_offset_and_heading_error(self):
        # Casos que parten de la línea y convergen; si el robot arranca ya divergiendo con la línea
        # fuera de los tres sensores (+-2 cm) no hay información para recuperarla y se detiene.
        for offset, heading in ((-0.015, 8.0), (0.015, -8.0), (0.0, 12.0), (0.02, 0.0)):
            with self.subTest(offset=offset, heading=heading):
                ok, command, _, _ = simulate(policy(), Track(), offset_m=offset, heading_deg=heading, seed=3)
                self.assertTrue(ok, f"no completó: {command}")

    def test_tolerates_higher_noise_and_speed(self):
        for seed in range(4):
            with self.subTest(seed=seed):
                ok, command, _, _ = simulate(policy(), Track(), seed=seed, noise=60.0, speed_ms=0.25)
                self.assertTrue(ok, f"no completó: {command}")

    def test_without_steering_the_robot_loses_the_line(self):
        # Sanidad de la simulación: con kp mínimo no se llega al final.
        weak = policy(kp_deg=0.01, kd_deg_s=0.0)
        ok, command, _, _ = simulate(weak, Track(), seed=0)
        self.assertFalse(ok)
        self.assertEqual(command.speed_factor, 0.0)


class LeaveStationGateTests(unittest.TestCase):
    def _gated(self, min_gap_s=1.0, clear_s=0.3, **config):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_confirm_s=0.3, **config))
        p.leave_station(min_gap_s, clear_s)
        return p

    def test_closed_gate_does_not_declare_station_with_three_marks(self):
        p = self._gated()
        for i in range(20):
            cmd = p.step(*mark_readings(), i * 0.05)
            self.assertEqual(cmd.state, LineState.FOLLOWING)
            self.assertAlmostEqual(cmd.steer_deg, 0.0)

    def test_gate_opens_after_clear_and_min_gap(self):
        p = self._gated(min_gap_s=1.0, clear_s=0.3)
        p.step(*mark_readings(), 0.0)
        for t in (0.1, 0.2, 0.3, 0.4, 0.5):
            p.step(*readings(0, 1, 0), t)
        self.assertTrue(p.station_gate_closed)  # clear_s cumplido pero no min_gap_s
        p.step(*readings(0, 1, 0), 1.1)
        self.assertFalse(p.station_gate_closed)
        p.step(*mark_readings(), 1.2)
        self.assertEqual(p.step(*mark_readings(), 1.55).state, LineState.STATION)

    def test_gate_stays_closed_until_clear_s_elapsed(self):
        p = self._gated(min_gap_s=0.5, clear_s=0.3)
        p.step(*mark_readings(), 0.0)
        p.step(*readings(0, 1, 0), 0.6)
        self.assertTrue(p.station_gate_closed)
        p.step(*readings(0, 1, 0), 0.95)
        self.assertFalse(p.station_gate_closed)

    def test_reset_does_not_reopen_gate(self):
        p = self._gated()
        p.step(*mark_readings(), 0.0)
        p.reset()
        self.assertTrue(p.station_gate_closed)
        for i in range(20):
            self.assertEqual(p.step(*mark_readings(), 0.1 + i * 0.05).state, LineState.FOLLOWING)

    def test_soft_reset_does_not_reopen_gate(self):
        p = self._gated()
        p.step(*mark_readings(), 0.0)
        p.step(float("nan"), 1, 1, 0.1)  # lectura inválida -> _soft_reset
        self.assertTrue(p.station_gate_closed)

    def test_flickering_mark_does_not_open_gate(self):
        p = self._gated(min_gap_s=0.1, clear_s=0.3)
        t = 0.0
        for _ in range(30):
            p.step(*readings(0, 1, 0), t)
            p.step(*mark_readings(), t + 0.1)
            t += 0.2
        self.assertTrue(p.station_gate_closed)

    def test_without_leave_station_behaviour_is_unchanged(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_confirm_s=0.3))
        self.assertFalse(p.station_gate_closed)
        p.step(*mark_readings(), 0.0)
        self.assertEqual(p.step(*mark_readings(), 0.31).state, LineState.STATION)

    def test_sustained_marks_with_closed_gate_latch_station_gate_stuck(self):
        p = self._gated(min_gap_s=0.5)
        states = [p.step(*mark_readings(), i * 0.1) for i in range(30)]
        self.assertEqual(states[10].state, LineState.FOLLOWING)  # 1,0 s: aún tolerado
        stuck = states[-1]
        self.assertEqual((stuck.state, stuck.speed_factor, stuck.reason),
                         (LineState.LINE_LOST, 0.0, "STATION_GATE_STUCK"))
        self.assertEqual(p.step(*readings(0, 1, 0), 3.5).reason, "STATION_GATE_STUCK")  # enclavado

    def test_mark_time_is_flagged_blind_and_resets_when_not_all_marks(self):
        p = self._gated(min_gap_s=0.5)
        self.assertEqual(p.step(*mark_readings(), 0.0).reason, "STATION_GATE_BLIND")
        for i in range(1, 12):
            p.step(*mark_readings(), i * 0.1)
        p.step(*readings(0, 1, 0), 1.2)  # una línea real rompe la racha
        for i in range(13, 25):
            self.assertEqual(p.step(*mark_readings(), i * 0.1).state, LineState.FOLLOWING)

    def test_max_mark_s_is_configurable_and_validated(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig(station_confirm_s=0.3))
        p.leave_station(0.5, 0.3, max_mark_s=0.4)
        cmds = [p.step(*mark_readings(), i * 0.1) for i in range(8)]
        self.assertEqual(cmds[-1].reason, "STATION_GATE_STUCK")
        for bad in (0.0, -1.0, float("nan"), 11.0, "x"):
            with self.assertRaises(ValueError):
                p.leave_station(0.5, 0.3, max_mark_s=bad)

    def test_invalid_arguments_are_rejected(self):
        p = LineFollowPolicy(make_calibration(), LineFollowConfig())
        for args in ((-1.0,), (float("nan"),), (1.0, 0.0), (1.0, -0.1), ("x",)):
            with self.assertRaises(ValueError):
                p.leave_station(*args)
        self.assertFalse(p.station_gate_closed)


if __name__ == "__main__":
    unittest.main()
