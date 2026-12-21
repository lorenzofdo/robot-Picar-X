"""Mundo simulado: huecos, residuo en la ruta y fallo de la cámara del suelo."""

from __future__ import annotations

import unittest

from robotica.floor_hazard import CliffDetector
from robotica.floor_watch import FloorWatch
from robotica.simulation import (
    SimConfig, SimFloorGrabber, SimWorld, build_floor_frame, sim_floor_classify, write_sim_calibration,
)
from robotica.waste_classes import CLEAN_CLASS


class Clock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


def world_with(**kw) -> tuple[SimWorld, Clock]:
    clock = Clock()
    config = SimConfig(box_cm=0, wall_cm=0, adc_noise_std=0.0, **kw)
    return SimWorld(config, clock=clock), clock


def drive(world: SimWorld, clock: Clock, seconds: float) -> None:
    world.drive_forward(0.4)  # 10 cm/s
    clock.t += seconds
    world.update()


class SimHoleTests(unittest.TestCase):
    def test_grays_read_about_thirty_on_the_three_channels_over_a_hole(self):
        world, clock = world_with(hole_at_cm=(20.0,))
        self.assertGreater(min(world.read_grayscale()), 300)
        drive(world, clock, 2.5)  # 25 cm recorridos
        self.assertAlmostEqual(world.distance_travelled_cm, 25.0, places=1)
        self.assertEqual(world.read_grayscale(), (30.0, 30.0, 30.0))

    def test_grays_recover_after_the_hole(self):
        world, clock = world_with(hole_at_cm=(20.0,), hole_len_cm=15.0)
        drive(world, clock, 4.0)  # 40 cm: pasado el hueco (20-35)
        self.assertGreater(min(world.read_grayscale()), 100)

    def test_noise_keeps_values_low_but_not_constant(self):
        clock = Clock()
        world = SimWorld(SimConfig(box_cm=0, wall_cm=0, hole_at_cm=(0.0,)), clock=clock)
        values = {world.read_grayscale()[0] for _ in range(5)}
        self.assertGreater(len(values), 1)
        self.assertTrue(all(v < 200 for v in values))

    def test_sim_calibration_lets_the_cliff_detector_work(self):
        import tempfile
        from pathlib import Path
        from robotica.mission_floor import make_cliff_detector

        with tempfile.TemporaryDirectory() as tmp:
            calibration = write_sim_calibration(Path(tmp) / "c.json")
        from robotica.floor_hazard import HazardCalibrationError
        with self.assertRaises(HazardCalibrationError):  # el umbral por defecto (0,5 x suelo) queda sobre la línea
            CliffDetector.from_calibration(calibration)
        detector, _ = make_cliff_detector(calibration)
        self.assertIsInstance(detector, CliffDetector)
        for reading in ((30.0, 30.0, 30.0), (30.0, 30.0, 30.0)):
            detector, verdict = detector.update(reading)
        self.assertEqual(verdict.level.value, "STOP")
        _, line = CliffDetector.update(detector, (400.0, 450.0, 400.0))
        self.assertEqual(line.level.value, "NONE")

    def test_config_validation(self):
        for bad in ({"hole_at_cm": [1.0]}, {"hole_at_cm": (-1.0,)}, {"hole_len_cm": 0.0},
                    {"route_residue_at_cm": (float("nan"),)}, {"camera_fail_at_s": -1.0}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                SimConfig(**bad)


class SimFloorCameraTests(unittest.TestCase):
    def test_residue_is_visible_only_near_the_marked_distance(self):
        world, clock = world_with(route_residue_at_cm=(50.0,))
        grabber = SimFloorGrabber(world, clock=clock)
        self.assertEqual(sim_floor_classify(grabber.grab()).category, CLEAN_CLASS)
        drive(world, clock, 4.0)  # 40 cm
        near = sim_floor_classify(grabber.grab())
        self.assertEqual((near.category, near.confidence >= 0.75), ("plastico", True))
        drive(world, clock, 4.0)  # 80 cm
        self.assertEqual(sim_floor_classify(grabber.grab()).category, CLEAN_CLASS)

    def test_camera_gives_no_frame_after_the_failure_time(self):
        world, clock = world_with(camera_fail_at_s=5.0)
        grabber = SimFloorGrabber(world, clock=clock)
        self.assertIsNotNone(grabber.grab())
        clock.t = 4.9
        self.assertIsNotNone(grabber.grab())
        clock.t = 5.1
        self.assertIsNone(grabber.grab())

    def test_watch_over_the_sim_camera_detects_then_loses_the_camera(self):
        from robotica.camera_servo import NullCameraServo
        from robotica.floor_watch import WatchHealth

        world, clock = world_with(route_residue_at_cm=(0.0,), camera_fail_at_s=1.0)
        grabber = SimFloorGrabber(world, clock=clock)
        watch = FloorWatch(NullCameraServo(), grabber, sim_floor_classify, monotonic=clock, sleep=lambda s: None)
        watch._running = True
        obs = watch.step()
        self.assertEqual((obs.category, obs.usable), ("plastico", True))
        clock.t = 2.0
        for _ in range(3):
            self.assertIsNone(watch.step())
        self.assertEqual(watch.health(), WatchHealth.NO_FRAMES)

    def test_frames_are_valid_and_differ(self):
        clean, residue = build_floor_frame(False), build_floor_frame(True)
        self.assertNotEqual(clean.rgb, residue.rgb)
        self.assertEqual(len(clean.rgb), clean.width * clean.height * 3)


if __name__ == "__main__":
    unittest.main()
