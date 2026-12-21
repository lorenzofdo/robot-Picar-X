from __future__ import annotations

import math
import tempfile
import unittest
from pathlib import Path

from robotica.autonomy import AutonomyConfig, AutonomyPolicy, DriveMode, MotionState
from robotica.camera_validation import validate_camera_image
from robotica.contracts import ObservationQuality
from robotica.control_bus import ControlBus
from robotica.grayscale_calibration import load_calibration
from robotica.line_drive import LineDrivePolicy
from robotica.line_follow import LineFollowPolicy, LineState
from robotica.mission_runner import MissionConfig, MissionHooks, MissionRunner
from robotica.simulation import (
    GRAY_FLOOR, GRAY_LINE, SimCamera, SimClassifier, SimConfig, SimWorld, Track, build_sim_jpeg,
    write_sim_calibration,
)
from robotica.stop_arbiter import StopArbiter
from robotica.web_panel_page import PAGE_HTML

TICK_S = 0.1


class FakeClock:
    def __init__(self) -> None:
        self.origin = self.now = 1000.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


def make_world(**kwargs) -> tuple[SimWorld, FakeClock]:
    clock = FakeClock()
    return SimWorld(SimConfig(**kwargs), clock=clock), clock


def autonomy(mode=DriveMode.ESPERAR) -> AutonomyConfig:
    return AutonomyConfig(mode=mode, stop_cm=25.0, avoid_cm=45.0, clear_cm=60.0)


def drive_with_policy(world, clock, policy, seconds, gray=False):
    """Un ciclo de misión mínimo: lee, decide con la política real y ordena."""
    end, last = clock.now + seconds, None
    while clock.now < end:
        distance = world.read_distance()
        value = distance.value if distance.quality is ObservationQuality.VALID else None
        elapsed = clock.now - clock.origin
        last = policy.step(value, elapsed, world.read_grayscale()) if gray else policy.step(value, elapsed)
        if last.speed > 0:
            world.set_steering(last.steer_deg)
            world.drive_forward(last.speed)
        else:
            world.stop()
            world.center()
        if last.state is MotionState.STATION:
            break
        clock.advance(TICK_S)
    return last


class WorldMotionTests(unittest.TestCase):
    def test_moves_with_the_order_and_logs_it(self):
        world, clock = make_world()
        world.drive_forward(0.30)
        clock.advance(4.0)
        x, y = world.sensor_xy()
        self.assertAlmostEqual(x, 0.30 * 25.0 * 4.0, places=3)
        self.assertAlmostEqual(y, 0.0, places=6)
        world.stop()
        clock.advance(3.0)
        self.assertAlmostEqual(world.sensor_xy()[0], 30.0, places=3)
        self.assertEqual([o.kind for o in world.orders], ["DRIVE", "STOP"])

    def test_accelerate_and_cm_s_scale_the_speed(self):
        world, clock = make_world(cm_s=40.0, accelerate=2.0)
        world.drive_forward(0.5)
        clock.advance(1.0)
        self.assertAlmostEqual(world.sensor_xy()[0], 40.0, places=3)

    def test_steering_curves_to_the_right_when_positive(self):
        world, clock = make_world()
        world.set_steering(20.0)
        world.drive_forward(0.3)
        clock.advance(3.0)
        self.assertLess(world.heading_deg, -5.0)
        self.assertLess(world.sensor_xy()[1], -0.5)

    def test_invalid_orders_are_rejected(self):
        world, _ = make_world()
        for bad in (0, -0.1, 1.5, float("nan"), True):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                world.drive_forward(bad)
        with self.assertRaises(ValueError):
            world.set_steering(float("inf"))

    def test_deterministic_with_the_same_seed(self):
        readings = []
        for _ in range(2):
            world, clock = make_world(seed=7)
            world.drive_forward(0.3)
            clock.advance(1.0)
            readings.append((world.read_distance().value, world.read_grayscale()))
        self.assertEqual(readings[0], readings[1])

    def test_battery_starts_at_8_1_and_drops_slowly(self):
        world, clock = make_world()
        self.assertEqual(world.read_battery(), 8.1)
        clock.advance(600.0)
        self.assertTrue(6.0 <= world.read_battery() < 8.1)

    def test_reset_returns_robot_and_box(self):
        world, clock = make_world(remove_box_s=1.0)
        world.drive_forward(0.3)
        clock.advance(5.0)
        world.reset()
        self.assertEqual(world.sensor_xy(), (0.0, 0.0))
        self.assertTrue(world.box_present)


class UltrasonicTests(unittest.TestCase):
    def test_distance_to_the_box_with_noise_below_half_a_cm(self):
        world, _ = make_world(box_cm=100.0)
        for _ in range(50):
            obs = world.read_distance()
            self.assertIs(obs.quality, ObservationQuality.VALID)
            self.assertAlmostEqual(obs.value, 100.0, delta=0.6)

    def test_distance_decreases_while_driving(self):
        world, clock = make_world()
        world.drive_forward(0.3)
        clock.advance(4.0)
        self.assertAlmostEqual(world.read_distance().value, 70.0, delta=0.6)

    def test_sees_the_wall_when_there_is_no_box(self):
        world, _ = make_world(box_cm=0.0, wall_cm=250.0)
        self.assertAlmostEqual(world.read_distance().value, 250.0, delta=0.6)

    def test_invalid_beyond_400_cm_or_with_nothing_ahead(self):
        for kwargs in ({"box_cm": 0.0, "wall_cm": 0.0}, {"box_cm": 0.0, "wall_cm": 450.0}):
            with self.subTest(kwargs=kwargs):
                world, _ = make_world(**kwargs)
                obs = world.read_distance()
                self.assertIs(obs.quality, ObservationQuality.INVALID)
                self.assertIsNone(obs.value)

    def test_stops_in_front_of_the_box_with_the_real_policy(self):
        world, clock = make_world(box_cm=100.0)
        last = drive_with_policy(world, clock, AutonomyPolicy(autonomy()), 25.0)
        self.assertEqual((last.state, last.reason), (MotionState.HOLD, "OBSTACLE_STOP_DISTANCE"))
        distance = world.read_distance().value
        self.assertTrue(20.0 <= distance <= 25.6, distance)
        self.assertEqual(world.speed_cm_s, 0.0)
        self.assertIn("STOP", [order.kind for order in world.orders])

    def test_box_is_removed_after_the_stop_and_the_robot_resumes(self):
        world, clock = make_world(box_cm=100.0, remove_box_s=20.0)
        policy = AutonomyPolicy(autonomy())
        drive_with_policy(world, clock, policy, 25.0)
        self.assertTrue(world.box_present)
        x_stopped = world.sensor_xy()[0]
        last = drive_with_policy(world, clock, policy, 12.0)
        self.assertFalse(world.box_present)
        self.assertEqual(last.state, MotionState.CRUISE)
        self.assertGreater(world.sensor_xy()[0], x_stopped + 2.0)

    def test_box_stays_while_the_robot_has_not_stopped_in_front_of_it(self):
        world, clock = make_world(box_cm=100.0, remove_box_s=0.5)
        world.drive_forward(0.3)
        clock.advance(5.0)  # a 37 cm de la caja y en marcha
        self.assertTrue(world.box_present)


class CameraAndAiTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name) / "fotos"
        self.tmp = Path(tmp.name)

    def test_generated_jpeg_is_valid_for_both_kinds(self):
        for residue in (False, True):
            path = self.tmp / f"x{residue}.jpg"
            path.write_bytes(build_sim_jpeg(residue, 3))
            check = validate_camera_image(path)
            self.assertTrue(check.ok, check.reason)
            self.assertEqual((check.width, check.height), (128, 96))

    def test_camera_writes_valid_jpegs(self):
        camera = SimCamera(self.folder, mode="ok")
        photo = camera.capture()
        self.assertTrue(validate_camera_image(photo).ok)
        self.assertEqual(photo.parent, self.folder)

    def test_ai_alternates_per_inspection_round(self):
        camera = SimCamera(self.folder, mode="alterna", photos_per_round=3)
        classify = SimClassifier(sleep=lambda _s: None)
        rounds = [[classify(camera.capture()) for _ in range(3)] for _ in range(3)]
        decisions = [{r.decision for r in votes} for votes in rounds]
        self.assertEqual(decisions, [{"OK"}, {"INCIDENCIA"}, {"OK"}])
        self.assertEqual(rounds[1][0].reason, "WASTE_DETECTED")
        self.assertNotEqual(rounds[1][0].category, "sin_residuo")
        self.assertEqual(rounds[0][0].category, "sin_residuo")

    def test_ai_fixed_modes(self):
        classify = SimClassifier(sleep=lambda _s: None)
        for mode, expected in (("ok", "OK"), ("incidencia", "INCIDENCIA")):
            with self.subTest(mode=mode):
                camera = SimCamera(self.folder, mode=mode, photos_per_round=1)
                self.assertEqual(classify(camera.capture()).decision, expected)

    def test_samples_dir_copies_real_photos_by_kind(self):
        samples = self.tmp / "muestras"
        for kind, content in (("limpio", b"\xff\xd8limpio"), ("residuo", b"\xff\xd8residuo")):
            (samples / kind).mkdir(parents=True)
            (samples / kind / "a.jpg").write_bytes(content)
        clean = SimCamera(self.folder, mode="ok", samples_dir=samples).capture()
        dirty = SimCamera(self.folder, mode="incidencia", samples_dir=samples).capture()
        self.assertEqual(clean.read_bytes(), b"\xff\xd8limpio")
        self.assertEqual(dirty.read_bytes(), b"\xff\xd8residuo")

    def test_samples_dir_without_images_falls_back_to_generated(self):
        (self.tmp / "muestras" / "limpio").mkdir(parents=True)
        photo = SimCamera(self.folder, mode="ok", samples_dir=self.tmp / "muestras").capture()
        self.assertTrue(validate_camera_image(photo).ok)

    def test_invalid_mode_is_rejected(self):
        with self.assertRaises(ValueError):
            SimCamera(self.folder, mode="siempre")


class GrayscaleTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.calibration_path = Path(tmp.name) / "cal.json"
        write_sim_calibration(self.calibration_path)
        self.calibration = load_calibration(self.calibration_path)

    def line_step(self, world, now=0.0):
        policy = LineFollowPolicy(self.calibration)
        return policy.step(*world.read_grayscale(), now)

    def test_calibration_file_is_valid_with_mark_and_channels(self):
        self.assertTrue(self.calibration.has_mark)
        self.assertEqual([c.channel for c in self.calibration.channels], ["A0", "A1", "A2"])
        self.assertEqual([c.polarity for c in self.calibration.channels], [-1, -1, 1])

    def test_readings_match_the_observed_floor_and_line_values(self):
        world, _ = make_world()
        world._rear_y = 20.0  # lejos de la línea: suelo
        floor = world.read_grayscale()
        for value, expected in zip(floor, GRAY_FLOOR):
            self.assertAlmostEqual(value, expected, delta=120)
        world._rear_y = 0.0  # el central sobre la línea
        self.assertAlmostEqual(world.read_grayscale()[1], GRAY_LINE[1], delta=120)

    def test_centered_on_the_line(self):
        world, _ = make_world()
        command = self.line_step(world)
        self.assertEqual(command.state, LineState.FOLLOWING)
        self.assertLess(abs(command.error), 0.1)

    def test_line_to_the_left_steers_left_and_to_the_right_steers_right(self):
        for offset, sign in ((-0.6, -1), (0.6, 1)):
            with self.subTest(offset=offset):
                world, _ = make_world()
                world._rear_y = offset  # y>0: robot a la izquierda de la línea => la línea queda a su derecha
                command = self.line_step(world)
                self.assertEqual(command.state, LineState.FOLLOWING)
                self.assertEqual(math.copysign(1, command.steer_deg), sign)

    def test_bay_band_is_seen_as_station(self):
        world, _ = make_world()
        track = world.track
        end_x, end_y = track.end_xy
        arc = math.radians(track.arc_deg)
        ux, uy = math.cos(arc), math.sin(arc)
        world._theta = arc
        sensor = (end_x + (track.tail_cm - 2.0) * ux, end_y + (track.tail_cm - 2.0) * uy)
        world._rear_x = sensor[0] - 12.0 * ux
        world._rear_y = sensor[1] - 12.0 * uy
        policy = LineFollowPolicy(self.calibration)
        states = [policy.step(*world.read_grayscale(), t * TICK_S).state for t in range(8)]
        self.assertEqual(states[-1], LineState.STATION)

    def test_full_track_reaches_station_with_the_real_line_drive_policy(self):
        world, clock = make_world(box_cm=0.0, wall_cm=250.0)
        policy = LineDrivePolicy(autonomy(DriveMode.LINEA), LineFollowPolicy(self.calibration))
        last = drive_with_policy(world, clock, policy, 90.0, gray=True)
        self.assertEqual(last.state, MotionState.STATION, last)
        end_x, end_y = world.track.end_xy
        arc = math.radians(world.track.arc_deg)
        x, y = world.sensor_xy()
        along = (x - end_x) * math.cos(arc) + (y - end_y) * math.sin(arc)
        self.assertGreater(along, world.track.tail_cm - world.track.band_depth_cm)

    def test_full_track_with_acceleration_still_reaches_station(self):
        world, clock = make_world(box_cm=0.0, wall_cm=250.0, accelerate=2.0)
        policy = LineDrivePolicy(autonomy(DriveMode.LINEA), LineFollowPolicy(self.calibration))
        last = drive_with_policy(world, clock, policy, 60.0, gray=True)
        self.assertEqual(last.state, MotionState.STATION, last)

    def test_start_offset_and_noise_options_default_to_the_previous_behaviour(self):
        world, _ = make_world()
        self.assertEqual((world._rear_y, world._theta), (0.0, 0.0))
        self.assertEqual(SimConfig().adc_noise_std, 25.0)

    def test_start_offset_moves_the_robot_and_zero_noise_is_noiseless(self):
        world, _ = make_world(start_lateral_cm=1.0, start_heading_deg=3.0, adc_noise_std=0.0)
        self.assertAlmostEqual(world._rear_y, 1.0)
        self.assertAlmostEqual(world.heading_deg, 3.0)
        world.reset()
        self.assertAlmostEqual(world._rear_y, 1.0)
        self.assertEqual(world.read_grayscale(), world.read_grayscale())

    def test_invalid_start_and_noise_options_are_rejected(self):
        for kwargs in ({"start_lateral_cm": 25.0}, {"start_heading_deg": 60.0}, {"adc_noise_std": -1.0},
                       {"start_lateral_cm": float("nan")}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                SimConfig(**kwargs)

    def test_track_distance_is_zero_on_the_line_and_grows_off_it(self):
        track = Track()
        self.assertAlmostEqual(track.distance(30.0, 0.0), 0.0)
        self.assertAlmostEqual(track.distance(30.0, 5.0), 5.0)
        self.assertFalse(track.in_bay(30.0, 0.0))


def _point_at_along(track: Track, along: float, across: float = 0.0) -> tuple[float, float]:
    end_x, end_y = track.end_xy
    arc = math.radians(track.arc_deg)
    ux, uy = math.cos(arc), math.sin(arc)
    return end_x + along * ux + across * uy, end_y + along * uy - across * ux


class PatrolTrackTests(unittest.TestCase):
    def test_legacy_in_bay_is_unchanged_without_marks(self):
        track = Track()
        self.assertEqual(track.mark_along_cm, ())
        self.assertTrue(track.in_bay(*_point_at_along(track, track.tail_cm)))
        self.assertTrue(track.in_bay(*_point_at_along(track, track.tail_cm - 11.9)))
        self.assertFalse(track.in_bay(*_point_at_along(track, track.tail_cm - 13.0)))
        self.assertFalse(track.in_bay(*_point_at_along(track, track.tail_cm, across=20.0)))

    def test_patrol_three_bays_has_three_bands_separated_by_line(self):
        track = Track.patrol(3)
        self.assertEqual(track.mark_along_cm, (40.0, 120.0, 200.0))
        self.assertAlmostEqual(track.tail_cm, 240.0)
        for mark in track.mark_along_cm:
            self.assertTrue(track.in_bay(*_point_at_along(track, mark)))
            self.assertTrue(track.in_bay(*_point_at_along(track, mark + 5.9)))
            self.assertFalse(track.in_bay(*_point_at_along(track, mark + 7.0)))
        for between in (80.0, 160.0, 230.0, 10.0):
            self.assertFalse(track.in_bay(*_point_at_along(track, between)))

    def test_patrol_with_exit_adds_one_more_mark(self):
        track = Track.patrol(2, with_exit=True)
        self.assertEqual(track.mark_along_cm, (40.0, 120.0, 200.0))
        self.assertAlmostEqual(track.tail_cm, 240.0)

    def test_patrol_custom_spacing_and_first_mark(self):
        track = Track.patrol(2, spacing_cm=100.0, first_mark_cm=30.0)
        self.assertEqual(track.mark_along_cm, (30.0, 130.0))
        self.assertAlmostEqual(track.tail_cm, 170.0)

    def test_patrol_rejects_invalid_bays(self):
        for bays in (0, 10, -1, True, 2.0):
            with self.subTest(bays=bays), self.assertRaises(ValueError):
                Track.patrol(bays)  # type: ignore[arg-type]
        for kwargs in ({"spacing_cm": 10.0}, {"first_mark_cm": -1.0}, {"spacing_cm": float("nan")}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                Track.patrol(2, **kwargs)

    def test_gray_sensors_read_mark_in_each_band_and_line_between(self):
        calibration_dir = tempfile.TemporaryDirectory()
        self.addCleanup(calibration_dir.cleanup)
        path = Path(calibration_dir.name) / "cal.json"
        write_sim_calibration(path)
        calibration = load_calibration(path)
        world, _ = make_world(adc_noise_std=0.0)
        track = Track.patrol(3)
        world.track = track
        arc = math.radians(track.arc_deg)
        world._theta = arc
        expectations = [(40.0, LineState.STATION), (80.0, LineState.FOLLOWING),
                        (120.0, LineState.STATION), (160.0, LineState.FOLLOWING),
                        (200.0, LineState.STATION)]
        for along, expected in expectations:
            with self.subTest(along=along):
                x, y = _point_at_along(track, along)
                world._rear_x = x - 12.0 * math.cos(arc)
                world._rear_y = y - 12.0 * math.sin(arc)
                policy = LineFollowPolicy(calibration)
                states = [policy.step(*world.read_grayscale(), t * TICK_S).state for t in range(8)]
                self.assertEqual(states[-1], expected)


class FullMissionTests(unittest.TestCase):
    """MissionRunner real sobre el mundo simulado, con reloj falso (sin esperas)."""

    def run_mission(self, mode="ok", **world_kwargs):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        clock = FakeClock()
        world = SimWorld(SimConfig(**world_kwargs), clock=clock)
        camera = SimCamera(Path(tmp.name), mode=mode, photos_per_round=3)
        arbiter = StopArbiter()
        bus = ControlBus(arbiter=arbiter, monotonic=clock)
        hooks = MissionHooks(
            read_distance=world.read_distance, drive=world, steering=world,
            capture_photo=camera.capture, classify=SimClassifier(sleep=lambda _s: None),
            station_photos=3, read_battery=world.read_battery,
        )

        def wait(seconds: float) -> None:
            clock.advance(seconds)
            bus.heartbeat()

        runner = MissionRunner(
            config=MissionConfig(drive_s=20.0, require_supervisor=False, station_by_obstacle_s=3.0),
            autonomy=autonomy(), hooks=hooks, bus=bus, arbiter=arbiter, monotonic=clock, wait=wait,
            should_exit=lambda: bus.latest().get("final_state") is not None,
        )
        bus.heartbeat()
        bus.submit_start("ensayo-1")
        return runner.run(), bus.latest(), world

    def test_station_by_obstacle_and_clean_inspection(self):
        outcome, snapshot, world = self.run_mission(mode="ok")
        self.assertEqual(outcome, "ROUTE_COMPLETED")
        self.assertEqual(snapshot["final_state"], "BAHIA_LIMPIA")
        self.assertEqual(snapshot["local_decision"], "OK")
        self.assertEqual(snapshot["local_photos"], 3)
        self.assertGreater(snapshot["battery_v"], 7.0)
        self.assertEqual(world.speed_cm_s, 0.0)
        self.assertIn("STOP", [order.kind for order in world.orders])

    def test_incident_inspection_opens_the_incident(self):
        outcome, snapshot, _ = self.run_mission(mode="incidencia")
        self.assertEqual((outcome, snapshot["final_state"]), ("ROUTE_COMPLETED", "INCIDENCIA_ABIERTA"))
        self.assertTrue(snapshot["waiting_incident_ack"])


class PageBannerTests(unittest.TestCase):
    def test_page_has_the_simulation_banner_hidden_by_default(self):
        self.assertIn('id="sim"', PAGE_HTML)
        self.assertIn("SIMULACI&Oacute;N &mdash; no hay robot", PAGE_HTML)
        self.assertIn('show("sim", s.simulated === true)', PAGE_HTML)
        self.assertIn('role="status" hidden>SIMULACI', PAGE_HTML)



class DarkSimulationTests(unittest.TestCase):
    def test_dark_mode_photos_are_dark_and_classified_imagen_oscura(self):
        import tempfile
        from robotica.image_brightness import mean_luminance
        from robotica.simulation import SimCamera, SimClassifier

        with tempfile.TemporaryDirectory() as tmp:
            camera = SimCamera(Path(tmp), mode="oscura", photos_per_round=1)
            photo = camera.capture()
            self.assertIn("POCA LUZ", camera.check_light())
            result = SimClassifier(sleep=lambda s: None)(photo)
            self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "IMAGEN_OSCURA"))
            luminance = mean_luminance(photo)
            if luminance is not None:  # sin Pillow no se puede medir
                self.assertLess(luminance, 35)

    def test_other_modes_have_light(self):
        import tempfile
        from robotica.simulation import SimCamera

        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(SimCamera(Path(tmp), mode="ok").check_light())



class SimRampTests(unittest.TestCase):
    def _drive(self, speed, seconds=6.0):
        from robotica.simulation import SimConfig, SimWorld

        clock = {"t": 0.0}
        world = SimWorld(SimConfig(box_cm=0, wall_cm=300, ramp_cm=50), clock=lambda: clock["t"])
        first = world.read_distance().value
        if speed > 0:
            world.drive_forward(speed)
        clock["t"] = seconds
        world.update()
        return world, first

    def test_ultrasonic_sees_the_ramp_like_an_obstacle(self):
        world, first = self._drive(0.0, 0.0)
        self.assertAlmostEqual(first, 68.0, delta=1.0)  # pie a 50 cm + ~18 cm de la superficie

    def test_normal_power_slips_at_the_foot(self):
        world, _ = self._drive(0.30, 12.0)  # 7,5 cm/s: llegaría a 90 cm sin la rampa
        self.assertFalse(world.on_ramp())
        self.assertAlmostEqual(world.sensor_xy()[0], 50.0, delta=0.5)

    def test_ramp_power_climbs_and_then_sees_beyond(self):
        world, _ = self._drive(0.40)
        self.assertTrue(world.on_ramp())
        self.assertGreater(world.read_distance().value, 150.0)


if __name__ == "__main__":
    unittest.main()
