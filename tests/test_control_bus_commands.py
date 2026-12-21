"""Órdenes del panel que no mueven nada: PAUSA, EXAMINAR, SORTEAR y SEGUIR en el ControlBus."""

from __future__ import annotations

import unittest

from robotica.control_bus import COMMAND_KINDS, MAX_PENDING_COMMANDS, ControlBus
from robotica.stop_arbiter import StopArbiter


def make_bus() -> ControlBus:
    return ControlBus(arbiter=StopArbiter())


class ControlBusCommandTests(unittest.TestCase):
    def test_valid_command_is_queued_and_taken_in_order(self):
        bus = make_bus()
        first = bus.submit_command("PAUSA", "p-1")
        second = bus.submit_command("EXAMINAR", "e_2")
        taken = bus.take_commands()
        self.assertEqual((first.accepted, first.reason), (True, "COMMAND_QUEUED"))
        self.assertTrue(second.accepted)
        self.assertEqual([(c.kind, c.intent_id) for c in taken], [("PAUSA", "p-1"), ("EXAMINAR", "e_2")])

    def test_take_commands_empties_the_queue(self):
        bus = make_bus()
        bus.submit_command("SEGUIR", "s1")
        bus.take_commands()
        self.assertEqual(bus.take_commands(), ())

    def test_unknown_kind_is_rejected(self):
        reply = make_bus().submit_command("AVANZAR", "x1")
        self.assertEqual((reply.accepted, reply.reason), (False, "INVALID_COMMAND"))

    def test_invalid_intent_id_is_rejected(self):
        bus = make_bus()
        for bad in ("", "a b", "x" * 65, "../x", None):
            reply = bus.submit_command("PAUSA", bad)  # type: ignore[arg-type]
            self.assertEqual(reply.reason, "INVALID_INTENT_ID", bad)
        self.assertEqual(bus.take_commands(), ())

    def test_queue_is_bounded(self):
        bus = make_bus()
        replies = [bus.submit_command("PAUSA", f"p{i}") for i in range(MAX_PENDING_COMMANDS + 1)]
        self.assertTrue(all(r.accepted for r in replies[:-1]))
        self.assertEqual(replies[-1].reason, "TOO_MANY_PENDING_COMMANDS")

    def test_command_kinds_contract(self):
        self.assertEqual(COMMAND_KINDS, frozenset({"PAUSA", "EXAMINAR", "SORTEAR", "SEGUIR", "VISTAS_FRENTE", "VISTAS_VARIAS",
                                                "TERMINAR", "REINICIAR"}))

    def test_commands_never_touch_the_stop_arbiter(self):
        arbiter = StopArbiter()
        bus = ControlBus(arbiter=arbiter)
        bus.submit_command("PAUSA", "p1")
        self.assertFalse(arbiter())


if __name__ == "__main__":
    unittest.main()
