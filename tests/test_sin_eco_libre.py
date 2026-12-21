"""--sin-eco-es-libre: sin eco del ultrasonido el robot avanza; una lectura válida cercana sigue parando."""

from __future__ import annotations

import unittest

from robotica.mission_cli import _parser as build_parser
from robotica.mission_runner import MissionConfig
from test_mission_runner import World, build, start_at


def _forward(world) -> list:
    return [e for e in world.events if e[0] == "forward" and e[1] > 0]


class SinEcoLibreTests(unittest.TestCase):
    def test_sin_eco_por_defecto_el_robot_no_avanza(self):
        world = World(distances=lambda t: None)
        runner = build(world, drive_s=3.0)
        start_at(world, 0.2)
        world.exit_at = 3.0
        runner.run()
        self.assertEqual(_forward(world), [])
        self.assertTrue(any("SIN LECTURA VÁLIDA" in line for line in runner.logs))

    def test_sin_eco_con_la_opcion_el_robot_avanza(self):
        world = World(distances=lambda t: None)
        runner = build(world, drive_s=3.0, no_echo_is_clear=True)
        start_at(world, 0.2)
        world.exit_at = 5.0
        runner.run()
        self.assertTrue(_forward(world))
        self.assertFalse(any("SIN LECTURA VÁLIDA" in line for line in runner.logs))

    def test_con_la_opcion_una_lectura_valida_cercana_sigue_parando(self):
        # sin eco hasta 1,5 s; después una mano a 10 cm (por debajo de stop_cm=20)
        world = World(distances=lambda t: None if t < 1.5 else 10.0)
        runner = build(world, drive_s=10.0, no_echo_is_clear=True)
        start_at(world, 0.2)
        world.exit_at = 3.0
        runner.run()
        self.assertTrue(_forward(world))
        last_move = max(i for i, e in enumerate(world.events) if e[0] == "forward" and e[1] > 0)
        self.assertIn(("stop",), world.events[last_move:])
        self.assertEqual(world.bus.latest()["sensors"]["speed"], 0.0)

    def test_config_exige_booleano(self):
        with self.assertRaises(ValueError):
            MissionConfig(drive_s=2.0, no_echo_is_clear="si")

    def test_opcion_cli(self):
        args = build_parser().parse_args(["--modo", "linea", "--sin-eco-es-libre"])
        self.assertTrue(args.sin_eco_es_libre)
        self.assertFalse(build_parser().parse_args(["--modo", "linea"]).sin_eco_es_libre)


if __name__ == "__main__":
    unittest.main()
