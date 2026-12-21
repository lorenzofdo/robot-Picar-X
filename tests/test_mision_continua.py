"""Misión continua (--mision-continua): pausas reanudables, PARADA con rearme, REINICIAR, MODO y VELOCIDAD."""

from __future__ import annotations

import unittest

from robotica.autonomy import DriveCommand, MotionState
from test_mission_runner import World, build, start_at

CRUISE = DriveCommand(0.30, 0.0, MotionState.CRUISE, "CRUISE")


class Cruiser:
    """Política de prueba: avanza siempre; anota las velocidades que le llegan en caliente."""

    def __init__(self, speed=None):
        self.made_with = speed
        self.hot_speeds: list[float] = []

    def step(self, distance, now_s):
        return CRUISE

    def set_cruise_speed(self, speed):
        self.hot_speeds.append(speed)
        return speed

    def leave_station(self, min_gap_s):
        self.left_gap_s = min_gap_s


class OneShot(Cruiser):
    """Avanza hasta ``at_s`` y entonces devuelve ``final`` (BLOCKED, STATION...)."""

    def __init__(self, at_s, final):
        super().__init__()
        self.at_s, self.final = at_s, final

    def step(self, distance, now_s):
        return self.final if now_s >= self.at_s else CRUISE


def lost_line():
    return DriveCommand(0.0, 0.0, MotionState.BLOCKED, "LINE_LOST_TIMEOUT")


def bay():
    return DriveCommand(0.0, 0.0, MotionState.STATION, "STATION")


def first_then_cruise(first):
    """Fábrica: el primer tramo usa ``first``; los siguientes, un Cruiser."""
    made: list = []

    def factory(speed=None):
        policy = first if not made else Cruiser(speed)
        made.append(policy)
        return policy
    return factory, made


def make(world, factory=None, **extra):
    runner = build(world, drive_s=20.0, continuous=True, **extra)
    if factory is not None:
        runner._mode_factories["RECTO"] = factory
    return runner


def at(world, t, action):
    world.script.append((t, action))


def forwards_after(world, mark):
    return [e for e in world.events[mark:] if e[0] == "forward"]


class MisionContinuaTests(unittest.TestCase):
    def test_obstacle_removed_resumes_alone_and_mission_does_not_end(self):
        world = World(distances=lambda t: 15.0 if 1.0 <= t < 2.0 else 150.0)
        runner = make(world)
        marks = {}
        start_at(world, 0.2)
        at(world, 1.5, lambda: marks.update(held=len(world.events)))
        world.exit_at = 5.0
        outcome = runner.run()
        self.assertEqual(outcome, "STOPPED:OPERATOR_SIGNAL")
        self.assertTrue(forwards_after(world, marks["held"] + 1))  # sigue sola, sin SEGUIR
        self.assertEqual(world.armed_calls, [True, False])  # un único tramo

    def test_line_lost_pauses_and_continuar_resumes(self):
        world = World()
        factory, made = first_then_cruise(OneShot(1.0, lost_line()))
        runner = make(world, factory)
        seen = {}
        start_at(world, 0.2)
        at(world, 3.0, lambda: seen.update(snap=world.bus.latest(), mark=len(world.events)))
        at(world, 3.2, lambda: world.bus.submit_start("reanudar-1"))
        world.exit_at = 5.0
        runner.run()
        snap = seen["snap"]
        self.assertEqual((snap["motivo_pausa"], snap["puede_continuar"], snap["stop_latched"]),
                         ("LINEA_PERDIDA", True, False))
        self.assertEqual(len(made), 2)
        self.assertTrue(forwards_after(world, seen["mark"]))
        self.assertEqual(world.armed_calls, [True, False, True, False])

    def test_bay_inspects_then_pauses_and_continuar_leaves_it(self):
        world = World()
        factory, made = first_then_cruise(OneShot(0.5, bay()))
        runner = make(world, factory)
        seen = {}
        start_at(world, 0.2)
        at(world, 3.0, lambda: seen.update(snap=world.bus.latest(), mark=len(world.events)))
        at(world, 3.2, lambda: world.bus.submit_start("reanudar-1"))
        world.exit_at = 5.0
        runner.run()
        self.assertEqual((seen["snap"]["motivo_pausa"], seen["snap"]["local_decision"]), ("BAHIA", "OK"))
        self.assertTrue(forwards_after(world, seen["mark"]))
        self.assertIsNone(world.bus.latest()["final_state"])
        # El tramo tras la bahía sale de la marca antes de poder declarar otra (no repite la inspección).
        self.assertEqual(getattr(made[1], "left_gap_s", None), 0.5)
        self.assertFalse(hasattr(made[0], "left_gap_s"))

    def test_panel_stop_needs_supervisor_rearm_then_continuar(self):
        world = World()
        runner = make(world)
        state = {"ready": (True, "OK")}
        runner._hooks.supervisor_ready = lambda: state["ready"]
        runner._hooks.request_external_stop = lambda reason, confirmada=False: (
            state.update(ready=(False, "LATCHED")) or True)
        seen = {}
        start_at(world, 0.2)
        at(world, 1.0, lambda: world.bus.submit_stop("p1"))
        at(world, 2.0, lambda: (seen.update(snap=world.bus.latest()), world.bus.submit_start("reanudar-1")))
        at(world, 2.5, lambda: state.update(ready=(True, "OK")))
        at(world, 2.6, lambda: (seen.update(mark=len(world.events)), world.bus.submit_start("reanudar-2")))
        at(world, 4.0, lambda: seen.update(latched=world.arbiter()))
        world.exit_at = 5.0
        runner.run()
        snap = seen["snap"]
        self.assertEqual((snap["motivo_pausa"], snap["stop_latched"], snap["can_finish"]), ("PARADA", True, True))
        self.assertTrue(any("SUPERVISOR_NOT_READY" in e["event"] for e in runner.events_log()))
        self.assertFalse(seen["latched"])  # rearmado con el supervisor listo
        self.assertTrue(forwards_after(world, seen["mark"]))

    def test_restart_closes_round_and_waits_for_new_start(self):
        world = World()
        runner = make(world)
        seen = {}
        start_at(world, 0.2)
        at(world, 1.0, lambda: world.bus.submit_command("REINICIAR", "r1"))
        at(world, 1.8, lambda: seen.update(snap=world.bus.latest(), mark=len(world.events)))
        at(world, 2.0, lambda: world.bus.submit_start("inicio-2"))
        world.exit_at = 4.0
        runner.run()
        snap = seen["snap"]
        self.assertEqual((snap["ha_empezado"], snap["puede_reiniciar"], snap["ronda"]), (False, False, 2))
        self.assertIn("RESTARTED", [e["event"] for e in runner.events_log()])
        self.assertTrue(forwards_after(world, seen["mark"]))  # nueva ronda en marcha

    def test_restart_with_latched_stop_starts_with_a_single_press(self):
        world = World()
        runner = make(world)
        seen = {}
        start_at(world, 0.2)
        at(world, 1.0, lambda: world.bus.submit_stop("p1"))
        at(world, 1.6, lambda: world.bus.submit_command("REINICIAR", "r1"))
        at(world, 2.4, lambda: seen.update(before=world.bus.latest(), mark=len(world.events)))
        at(world, 2.6, lambda: world.bus.submit_start("reanudar-unica"))
        at(world, 3.6, lambda: seen.update(after=world.bus.latest()))
        world.exit_at = 4.5
        runner.run()
        self.assertEqual((seen["before"]["ronda"], seen["before"]["ha_empezado"]), (2, False))
        self.assertTrue(seen["after"]["ha_empezado"])  # una pulsación: rearma y arranca
        self.assertTrue(forwards_after(world, seen["mark"]))
        self.assertIn("START_ACCEPTED:reanudar-unica", [e["event"] for e in runner.events_log()])

    def test_mode_change_pauses_and_next_leg_uses_new_mode(self):
        world = World()
        line = Cruiser()
        runner = make(world)
        runner._mode_factories["LINEA"] = lambda speed=None: line
        seen = {}
        start_at(world, 0.2)
        at(world, 1.0, lambda: world.bus.submit_mode("LINEA", "m1"))
        at(world, 1.1, lambda: world.bus.submit_mode("RAMPA", "m2"))
        at(world, 2.0, lambda: (seen.update(snap=world.bus.latest()), world.bus.submit_start("reanudar-1")))
        world.exit_at = 4.0
        runner.run()
        snap = seen["snap"]
        self.assertEqual((snap["modo"]["actual"], snap["motivo_pausa"]), ("LINEA", "CAMBIO_MODO"))
        events = [e["event"] for e in runner.events_log()]
        self.assertIn("MODE_CHANGED:LINEA", events)
        self.assertIn("COMMAND_REJECTED:m2:MODE_UNAVAILABLE", events)
        self.assertEqual(world.bus.submit_mode("X", "m3").reason, "INVALID_MODE")
        self.assertEqual(snap["modo"]["disponibles"], ["LINEA", "RECTO"])

    def test_speed_applies_hot_and_to_next_legs(self):
        world = World()
        factory, made = first_then_cruise(OneShot(1.5, lost_line()))
        runner = make(world, factory)
        seen = {}
        start_at(world, 0.2)
        at(world, 0.8, lambda: world.bus.submit_speed(0.5, "v1"))
        at(world, 3.0, lambda: (seen.update(snap=world.bus.latest()), world.bus.submit_start("reanudar-1")))
        world.exit_at = 4.0
        runner.run()
        self.assertEqual(made[0].hot_speeds, [0.5])  # política activa, en caliente
        self.assertEqual(made[1].made_with, 0.5)  # y la del tramo siguiente
        self.assertEqual(seen["snap"]["velocidad"]["actual"], 0.5)
        self.assertEqual(world.bus.submit_speed(0.1, "v2").reason, "INVALID_SPEED")
        self.assertEqual(world.bus.submit_speed(True, "v3").reason, "INVALID_SPEED")

    def test_terminar_ends_the_mission_cleanly_while_driving(self):
        world = World()
        runner = make(world)
        start_at(world, 0.2)
        at(world, 1.0, lambda: world.bus.submit_command("TERMINAR", "t1"))
        world.exit_at = 10.0
        outcome = runner.run()
        self.assertEqual(outcome, "ROUTE_COMPLETED")
        self.assertLess(world.t, 2.0)
        self.assertEqual(world.armed_calls, [True, False])
        self.assertFalse(world.arbiter())

    def test_snapshot_keys_always_present_and_commands_rejected_without_continuous(self):
        world = World()
        runner = build(world, drive_s=5.0)  # sin continua: comportamiento de siempre
        start_at(world, 0.2)
        at(world, 0.5, lambda: world.bus.submit_command("REINICIAR", "r1"))
        world.exit_at = 1.5
        runner.run()
        snap = world.bus.latest()
        for key in ("modo", "velocidad", "continua", "puede_continuar", "motivo_pausa", "puede_reiniciar",
                    "ha_empezado"):
            self.assertIn(key, snap)
        self.assertFalse(snap["continua"])
        self.assertIn("COMMAND_REJECTED:r1:CONTINUOUS_OFF", [e["event"] for e in runner.events_log()])




class DialogoAbiertoTests(unittest.TestCase):
    """Un diálogo del navegador congela los latidos un momento: CONTINUAR justo después no se pierde."""

    def test_continuar_tras_un_corte_breve_de_latidos_reanuda(self):
        world = World()
        runner = make(world)
        seen = {}
        start_at(world, 0.2)
        at(world, 1.0, lambda: world.bus.submit_command("PAUSA", "p1"))
        at(world, 2.0, lambda: setattr(world, "heartbeat", False))  # diálogo abierto
        at(world, 2.8, lambda: setattr(world, "heartbeat", True))
        at(world, 2.85, lambda: (seen.update(mark=len(world.events)), world.bus.submit_start("reanudar-1")))
        world.exit_at = 6.0
        runner.run()
        log = runner.events_log()
        self.assertFalse(any("LINK_NOT_STABLE" in e["event"] for e in log))
        self.assertTrue(forwards_after(world, seen["mark"]))


class CarreraParadaContinuarTests(unittest.TestCase):
    """R1: una PARADA que llega entre el latido de pausa y CONTINUAR nunca se libera."""

    def test_parada_tras_el_latido_rechaza_el_continuar(self):
        from types import SimpleNamespace
        from robotica.mission_link_resume import ContinuousMixin
        from robotica.stop_arbiter import StopArbiter, StopSource

        arbiter = StopArbiter()
        runner = SimpleNamespace(_arbiter=arbiter, _notified_stop=None, _pause_history_len=0,
                                 rejected=[], _continue_problem=lambda *a: None)
        runner._reject = lambda ident, why: runner.rejected.append(why) or False
        arbiter.request(StopSource.PANEL, "PARADA")  # llega después del último latido
        accepted = ContinuousMixin._try_continue(runner, SimpleNamespace(intent_id="reanudar-x"), 0.0, True, "MANUAL")
        self.assertFalse(accepted)
        self.assertEqual(runner.rejected, ["STOP_REQUESTED_DURING_PAUSE"])
        self.assertIsNotNone(arbiter.latched)


if __name__ == "__main__":
    unittest.main()
