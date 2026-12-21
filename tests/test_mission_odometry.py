"""Enganche de la odometría estimada en MissionRunner (patrulla, residuo en ruta, panel); sin hardware."""

from __future__ import annotations

import json
import unittest

from robotica.autonomy import DriveCommand, MotionState
from robotica.floor_hazard import HazardLevel
from robotica.mission_floor import FloorConfig
from robotica.odometry_tracker import OdometryTracker
from robotica.patrol import BayResult, PatrolTracker, PatrolConfig, format_patrol_summary

from test_mission_floor import make_runner, run
from test_mission_patrol import Rig
from test_mission_runner import World

CM_S_AT_FULL = 20.0  # 0,3 -> 6 cm/s


def make_tracker(world: World) -> OdometryTracker:
    return OdometryTracker(cm_per_s_at_speed=lambda s: s * CM_S_AT_FULL, monotonic=world.monotonic)


class BrokenTracker:
    def update(self, *args):
        raise RuntimeError("boom")

    def reset(self):
        raise RuntimeError("boom")

    def snapshot(self):
        raise RuntimeError("boom")


class WithoutOdometryTests(unittest.TestCase):
    def test_default_hook_is_none_and_nothing_changes_in_snapshot_or_bays(self):
        rig = Rig(bays=2)
        self.assertIsNone(rig.runner._hooks.odometry)
        rig.run()
        snap = rig.world.bus.latest()
        self.assertNotIn("odometria", snap)
        for bay in snap["patrulla"]["bahias"]:
            self.assertNotIn("distancia_cm", bay)
            self.assertNotIn("pos_cm", bay)

    def test_route_residue_has_no_distance_without_odometry(self):
        runner = make_runner(floor=FloorConfig(mode="observar"), watch_kw={"residue": ("plastico", 0.9)})
        run(runner)
        self.assertNotIn("distancia_cm", runner.snapshot()["vigilancia"]["residuos_en_ruta"][0])


class PatrolWithOdometryTests(unittest.TestCase):
    def rig(self, **kw) -> Rig:
        world = World()
        rig = Rig(bays=3, world=world, hooks={"odometry": make_tracker(world)}, **kw)
        return rig

    def test_bays_carry_growing_distance_and_position(self):
        rig = self.rig()
        rig.run()
        bays = rig.world.bus.latest()["patrulla"]["bahias"]
        distances = [b["distancia_cm"] for b in bays]
        self.assertEqual(len(distances), 3)
        self.assertGreater(distances[0], 0.0)
        self.assertTrue(distances[0] < distances[1] < distances[2], distances)
        xs = [b["pos_cm"][0] for b in bays]
        self.assertTrue(xs[0] < xs[1] < xs[2], xs)

    def test_stopped_time_between_bays_does_not_add_distance(self):
        rig = self.rig()
        rig.run()
        d1, d2, d3 = (b["distancia_cm"] for b in rig.world.bus.latest()["patrulla"]["bahias"])
        self.assertAlmostEqual(d2 - d1, d3 - d2, places=1)  # tramos iguales (4 ciclos) pese a la inspección

    def test_snapshot_exposes_estimated_odometry(self):
        rig = self.rig()
        rig.run()
        odo = rig.world.bus.latest()["odometria"]
        self.assertEqual(odo["fuente"], "estimada")
        self.assertGreater(odo["distancia_cm"], 0.0)
        json.dumps(odo)

    def test_new_round_restarts_from_zero(self):
        rig = self.rig()
        rig.runner._begin_round(2)
        self.assertEqual(rig.runner._hooks.odometry.snapshot().distancia_cm, 0.0)

    def test_failing_tracker_never_stops_the_mission_and_is_disabled_once(self):
        rig = Rig(bays=2, hooks={"odometry": BrokenTracker()})
        logs: list[str] = []
        rig.runner._hooks.log = logs.append
        self.assertEqual(rig.run(), "ROUTE_COMPLETED")
        self.assertEqual(sum(1 for line in logs if line.startswith("odometría desactivada")), 1)
        self.assertNotIn("odometria", rig.world.bus.latest())


class RouteResidueTests(unittest.TestCase):
    def test_residue_entry_has_distance_travelled(self):
        world = World()
        runner = make_runner(floor=FloorConfig(mode="observar"), world=world)
        runner._hooks.odometry = make_tracker(world)
        world.script.append((1.0, lambda: setattr(runner.watch, "residue", ("plastico", 0.9))))
        run(runner)
        entry = runner.snapshot()["vigilancia"]["residuos_en_ruta"][0]
        self.assertGreaterEqual(entry["t_s"], 0.9)
        self.assertAlmostEqual(entry["distancia_cm"], entry["t_s"] * 6.0, delta=1.5)  # 0,3 x 20 = 6 cm/s
        self.assertLess(entry["distancia_cm"], runner.snapshot()["odometria"]["distancia_cm"])


class BayResultTests(unittest.TestCase):
    def test_default_none_and_to_dict_only_with_distance(self):
        bare = BayResult(1, "B-1", "OK", None, None, 1, None, None, 1.0, 1.0, 2.0)
        self.assertIsNone(bare.distance_cm)
        self.assertNotIn("distancia_cm", bare.to_dict())
        with_odo = BayResult(1, "B-1", "OK", None, None, 1, None, None, 1.0, 1.0, 2.0,
                             distance_cm=42.5, pos_cm=(40.0, -3.0))
        self.assertEqual(with_odo.to_dict()["distancia_cm"], 42.5)
        self.assertEqual(with_odo.to_dict()["pos_cm"], [40.0, -3.0])

    def test_tracker_stores_distance_and_summary_text_marks_it_estimated(self):
        patrol = PatrolTracker(PatrolConfig(bays=1), lambda: 0.0)
        patrol.begin()
        patrol.bay_done(1, object(), 1.0, 1.0, distance_cm=37.4, pos_cm=(37.0, 1.0))
        text = format_patrol_summary(patrol.summary())
        self.assertIn("~37 cm (estimada)", text)


class PageAndTelemetryTests(unittest.TestCase):
    def test_page_has_card_and_renders_with_text_content_only(self):
        from robotica.web_panel_page import PAGE_HTML

        self.assertIn('id="c_odometria"', PAGE_HTML)
        body = PAGE_HTML.split("function renderOdometry", 1)[1].split("function renderHeader", 1)[0]
        self.assertIn("put(", body)
        self.assertNotIn("innerHTML", body)
        self.assertIn("ESTIMADA", PAGE_HTML)


if __name__ == "__main__":
    unittest.main()
