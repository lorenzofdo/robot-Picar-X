"""Sorteo del obstáculo dentro del MissionRunner: maniobra como tramo del bucle de conducción (mundo simulado)."""

from __future__ import annotations

import contextlib
import io
import unittest
from unittest import mock

from robotica.autonomy import AutonomyPolicy
from robotica.avoid_maneuver import MAX_AVOID_SPEED, AvoidConfig, AvoidManeuverPolicy
from robotica.mission_voice import voice_event_for
from robotica.voice import HIGH_PRIORITY, PHRASES
from test_mission_h4plus import command_at, events_of, forward_count
from test_mission_runner import World, build, start_at

FLOOR = (3000.0, 3000.0, 3000.0)
CENTER_LINE = (3000.0, 200.0, 3000.0)
FREE_CM = 150.0
NEAR_CM = 15.0


def classify(gray):
    if gray is None:
        return None
    return tuple("INVALID" if value is None else "LINE" if value < 1000 else "FLOOR" for value in gray)


class LineLegStub:
    """Política de línea de prueba: el obstáculo y la espera son los de AutonomyPolicy; ignora los grises."""

    def __init__(self, policy):
        self._policy = policy

    def step(self, distance_cm, now_s, gray=None):
        return self._policy.step(distance_cm, now_s)


class AvoidMissionTests(unittest.TestCase):
    def setUp(self):
        self.state = {"near": True, "line_from": 5.0}

    def _runner(self, *, avoid=True, factory=True, drive_s=30.0):
        world = World(lambda t: NEAR_CM if t >= 1.0 and self.state["near"] else FREE_CM)
        runner = build(world, drive_s=drive_s, obstacle_exam=True, avoid_enabled=avoid)
        runner._hooks.read_grayscale = lambda: (CENTER_LINE if world.t >= self.state["line_from"] else FLOOR)
        runner._policy_factory = lambda: LineLegStub(AutonomyPolicy(runner._autonomy))
        if factory:
            runner._avoid_policy_factory = lambda: AvoidManeuverPolicy(
                AvoidConfig(), stop_cm=runner._autonomy.stop_cm, avoid_speed=0.25, classify_gray=classify)
        start_at(world, 0.2)
        world.script.append((2.0, lambda: runner.join_exams(3.0)))
        return world, runner

    def _sortear_at(self, world, t=2.5):
        """SORTEAR con el bloque aún delante en la pregunta; en el instante de la orden el robot ya lo ha rodeado."""
        world.script.append((t, lambda: self.state.update(near=False)))
        command_at(world, t, "SORTEAR", "sortear-obs-1-o1")

    def test_avoid_without_the_option_is_rejected_and_never_moves(self):
        world, runner = self._runner(avoid=False)
        before = {}
        world.script.append((2.2, lambda: before.update(count=forward_count(world))))
        command_at(world, 2.5, "SORTEAR", "o1")
        world.exit_at = 4.0
        runner.run()
        log = events_of(runner)
        self.assertIn("COMMAND_REJECTED:o1:AVOID_DISABLED", log)
        self.assertFalse(any(event.startswith("AVOID_") for event in log))
        self.assertEqual(forward_count(world), before["count"])

    def test_avoid_finds_the_line_and_the_mission_goes_on_to_the_bay(self):
        world, runner = self._runner()
        self._sortear_at(world)
        probe = {}
        world.script.append((3.0, lambda: probe.update(snap=runner.snapshot(), armed=list(world.armed_calls))))
        world.exit_at = 90.0
        outcome = runner.run()
        log = events_of(runner)
        self.assertEqual(outcome, "ROUTE_COMPLETED")
        self.assertEqual(probe["snap"]["obstacle_prompt"]["state"], "AVOIDING")
        self.assertEqual(probe["snap"]["progress"]["phase"], "OBSTACULO")
        self.assertEqual(probe["armed"], [True, False, True])  # tramo de línea cerrado y desarmado antes de maniobrar
        for event in ("COMMAND_ACCEPTED:SORTEAR:sortear-obs-1-o1", "AVOID_STARTED:IZQUIERDA", "AVOID_PHASE:SALIDA",
                      "AVOID_PHASE:PARALELO", "AVOID_PHASE:VUELTA", "AVOID_DONE"):
            self.assertIn(event, log)
        self.assertLess(log.index("AVOID_STARTED:IZQUIERDA"), log.index("AVOID_DONE"))
        steers = [event[1] for event in world.events if event[0] == "steer"]
        self.assertIn(-25.0, steers)
        self.assertIn(25.0, steers)
        self.assertEqual(world.armed_calls.count(True), 3)  # línea, maniobra, línea nueva
        self.assertEqual(runner.prompt_snapshot()["state"], "NONE")
        self.assertTrue(all(event[1] <= MAX_AVOID_SPEED + 1e-9 for event in world.events if event[0] == "forward"
                            and event[1] != 0.30))  # la maniobra va despacio (16-dic: mínimo 0,4, tope 0,45)

    def test_stop_during_the_maneuver_stops_at_once_and_ends_the_mission(self):
        world, runner = self._runner()
        self._sortear_at(world)
        marks = {}
        world.script.append((3.0, lambda: world.bus.submit_stop("stop-1")))
        world.script.append((3.05, lambda: marks.update(count=forward_count(world))))
        world.exit_at = 12.0
        outcome = runner.run()
        self.assertEqual(outcome, "STOPPED:PANEL")
        self.assertEqual(forward_count(world), marks["count"])
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])
        self.assertNotIn("AVOID_DONE", events_of(runner))

    def test_pause_during_the_maneuver_stops_and_resume_goes_back_to_a_line_leg(self):
        world, runner = self._runner()
        self._sortear_at(world)
        command_at(world, 3.0, "PAUSA", "p1")
        probe = {}
        world.script.append((3.5, lambda: probe.update(snap=runner.snapshot(), tail=world.events[-2:],
                                                       count=forward_count(world))))
        world.script.append((4.5, lambda: probe.update(held=forward_count(world))))
        start_at(world, 5.0, "reanudar-1")
        world.exit_at = 90.0
        outcome = runner.run()
        log = events_of(runner)
        self.assertEqual(probe["tail"], [("stop",), ("center",)])
        self.assertTrue(probe["snap"]["paused"])
        self.assertEqual(probe["snap"]["obstacle_prompt"]["state"], "NONE")
        self.assertEqual(probe["held"], probe["count"])  # en pausa no avanza
        self.assertIn("PAUSE_RESUMED:reanudar-1", log)
        self.assertNotIn("AVOID_DONE", log)  # la maniobra cortada no se da por hecha
        self.assertEqual(outcome, "ROUTE_COMPLETED")  # al reanudar sigue un tramo de línea normal

    def test_after_pause_with_the_obstacle_still_there_the_robot_asks_again_stopped(self):
        world, runner = self._runner()
        self._sortear_at(world)
        command_at(world, 3.0, "PAUSA", "p1")
        world.script.append((4.0, lambda: self.state.update(near=True)))
        start_at(world, 5.0, "reanudar-1")
        marks = {}
        world.script.append((5.2, lambda: marks.update(count=forward_count(world))))
        world.script.append((8.0, lambda: (runner.join_exams(3.0),
                                           marks.update(later=forward_count(world),
                                                        prompt=runner.prompt_snapshot()["state"]))))
        world.exit_at = 9.0
        runner.run()
        self.assertEqual(marks["later"], marks["count"])
        self.assertEqual(marks["prompt"], "ASK")
        self.assertEqual(sum(1 for e in events_of(runner) if e.startswith("OBSTACLE_ASK:")), 2)

    def test_obstacle_during_the_maneuver_blocks_with_avoid_blocked(self):
        world, runner = self._runner()
        self._sortear_at(world)
        # 17-dic: la maniobra empieza 1 s marcha atrás (sin mirar delante); el obstáculo aparece ya de frente.
        world.script.append((4.0, lambda: self.state.update(near=True)))
        marks = {}
        world.script.append((4.5, lambda: marks.update(count=forward_count(world))))
        world.exit_at = 12.0
        outcome = runner.run()
        log = events_of(runner)
        self.assertEqual(outcome, "STOPPED:MISSION")
        self.assertIn("BLOCKED:AVOID_BLOCKED", log)
        self.assertEqual(forward_count(world), marks["count"])
        self.assertNotIn("AVOID_DONE", log)
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])

    def test_no_line_found_blocks_with_avoid_line_not_found(self):
        world, runner = self._runner()
        self.state["line_from"] = 1e9
        self._sortear_at(world)
        world.exit_at = 30.0
        outcome = runner.run()
        log = events_of(runner)
        self.assertEqual(outcome, "STOPPED:MISSION")
        self.assertIn("BLOCKED:AVOID_LINE_NOT_FOUND", log)
        self.assertNotIn("AVOID_DONE", log)
        self.assertEqual(world.events[-2:], [("stop",), ("center",)])
        self.assertEqual(runner.prompt_snapshot()["state"], "NONE")

    def test_sortear_not_matching_the_current_question_is_rejected_and_never_moves(self):
        world, runner = self._runner()
        before = {}
        world.script.append((2.2, lambda: before.update(count=forward_count(world))))
        command_at(world, 2.5, "SORTEAR", "o1")  # sin el id de la pregunta
        command_at(world, 2.6, "SORTEAR", "sortear-obs-9-x")  # pregunta antigua
        world.exit_at = 4.0
        runner.run()
        log = events_of(runner)
        self.assertIn("COMMAND_REJECTED:o1:AVOID_STALE_PROMPT", log)
        self.assertIn("COMMAND_REJECTED:sortear-obs-9-x:AVOID_STALE_PROMPT", log)
        self.assertFalse(any(e.startswith("AVOID_") for e in log))
        self.assertEqual(forward_count(world), before["count"])
        self.assertEqual(runner.prompt_snapshot()["state"], "ASK")

    def test_duplicate_sortear_does_not_launch_a_second_maneuver(self):
        world, runner = self._runner()
        self._sortear_at(world)
        command_at(world, 2.5, "SORTEAR", "sortear-obs-1-dup")
        world.exit_at = 90.0
        runner.run()
        log = events_of(runner)
        self.assertEqual(sum(1 for e in log if e.startswith("AVOID_STARTED:")), 1)
        self.assertEqual(sum(1 for e in log if e == "AVOID_DONE"), 1)

    def test_deferred_sortear_is_flushed_when_the_maneuver_starts(self):
        world, runner = self._runner()
        self._sortear_at(world)
        world.script.append((2.4, lambda: setattr(runner, "_deferred_commands", [
            type("C", (), {"kind": "SORTEAR", "intent_id": "sortear-obs-1-late",
                           "received_monotonic": 2.4})()])))
        world.exit_at = 90.0
        runner.run()
        self.assertEqual(sum(1 for e in events_of(runner) if e.startswith("AVOID_STARTED:")), 1)

    def test_enabled_without_a_maneuver_policy_is_still_rejected_and_asks_again(self):
        world, runner = self._runner(factory=False)
        command_at(world, 2.5, "SORTEAR", "sortear-obs-1-o1")
        world.exit_at = 4.0
        runner.run()
        self.assertIn("COMMAND_REJECTED:sortear-obs-1-o1:AVOID_NOT_IMPLEMENTED", events_of(runner))
        self.assertEqual(runner.prompt_snapshot()["state"], "ASK")


class AvoidVoiceTests(unittest.TestCase):
    def test_events_map_to_the_requested_phrases(self):
        expected = {"AVOID_STARTED:IZQUIERDA": ("SORTEO", "Sorteo el obstáculo"),
                    "AVOID_DONE": ("SORTEO_HECHO", "Línea encontrada. Sigo"),
                    "BLOCKED:AVOID_LINE_NOT_FOUND": ("SORTEO_FALLA", "No encuentro la línea. Me paro"),
                    "BLOCKED:AVOID_BLOCKED": ("SORTEO_BLOQUEO", "Algo delante. Me paro")}
        for event, (voice_event, phrase) in expected.items():
            with self.subTest(event=event):
                self.assertEqual(voice_event_for(event), voice_event)
                self.assertEqual(PHRASES[voice_event], phrase)
        self.assertIn("SORTEO_FALLA", HIGH_PRIORITY)
        self.assertIn("SORTEO_BLOQUEO", HIGH_PRIORITY)
        self.assertIsNone(voice_event_for("AVOID_PHASE:SALIDA"))


class AvoidCliTests(unittest.TestCase):
    @staticmethod
    def parse(*argv):
        from robotica import mission_cli

        return mission_cli, mission_cli._parser().parse_args(["--simulado", *argv])

    def test_defaults_are_left_25_degrees_and_1_1_2_3_seconds(self):
        cli, args = self.parse("--modo", "linea", "--sortear-obstaculos")
        config = cli._avoid_config(args)
        self.assertEqual((config.side, config.steer_deg, config.exit_s, config.parallel_s, config.return_max_s),
                         ("IZQUIERDA", 25.0, 1.0, 1.2, 3.0))

    def test_options_are_parsed_into_the_config(self):
        cli, args = self.parse("--modo", "linea", "--sortear-obstaculos", "--sortear-lado", "derecha",
                               "--sortear-giro-grados", "20", "--sortear-tiempos", "1.5,0.5,4")
        config = cli._avoid_config(args)
        self.assertEqual((config.side, config.steer_deg, config.exit_s, config.parallel_s, config.return_max_s),
                         ("DERECHA", 20.0, 1.5, 0.5, 4.0))

    def test_invalid_values_are_rejected_by_the_parser(self):
        from robotica import mission_cli

        for argv in (["--sortear-giro-grados", "9"], ["--sortear-giro-grados", "36"],
                     ["--sortear-tiempos", "1,2"], ["--sortear-tiempos", "0.1,1,3"],
                     ["--sortear-tiempos", "3,3,3"], ["--sortear-tiempos", "a,b,c"], ["--sortear-lado", "arriba"]):
            with self.subTest(argv=argv), self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                mission_cli._parser().parse_args(["--simulado", *argv])

    def test_options_need_the_avoid_switch(self):
        cli, line_only = self.parse("--modo", "linea", "--servo-verificado", "--sortear-lado", "derecha")
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(cli._validate(line_only), "AVOID_OPTIONS_REQUIRE_AVOID_OBSTACLES")

    def test_options_are_rejected_outside_line_mode(self):
        cli, outside = self.parse("--sortear-giro-grados", "20")
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertIsNotNone(cli._validate(outside))

    def test_effective_settings_stamp_the_avoid_parameters(self):
        cli, args = self.parse("--modo", "linea", "--sortear-obstaculos", "--sortear-lado", "derecha",
                               "--sortear-tiempos", "1.5,0.5,4")
        with mock.patch("robotica.mission_model.file_sha256", return_value="x"):
            settings = cli._effective_settings(args, cli._autonomy(args), None)
        self.assertEqual((settings["sortear_lado"], settings["sortear_giro_grados"], settings["sortear_tiempos_s"]),
                         ("DERECHA", 25.0, [1.5, 0.5, 4.0]))

    def test_avoid_factory_exists_only_in_line_mode_with_the_switch(self):
        cli, plain = self.parse("--modo", "linea")
        self.assertIsNone(cli._avoid_policy_factory(plain))
        _, outside = self.parse()
        self.assertIsNone(cli._avoid_policy_factory(outside))


if __name__ == "__main__":
    unittest.main()
