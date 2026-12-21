"""Modo SORTEAR de la misión continua: rodea con el ultrasonido y, si se encaja, retrocede y reintenta."""

from __future__ import annotations

import unittest

from robotica.autonomy import MIN_SPEED, AutonomyConfig, DriveMode
from robotica.avoid_drive import BACKUP_S, MAX_BACKUPS, SortearDrive, sortear_config
from robotica.control_bus import MODES
from robotica.mission_cli import _mode_policy_factories, _parser

BASE = AutonomyConfig(mode=DriveMode.ESPERAR, stop_cm=40, avoid_cm=45, clear_cm=60, clear_confirm_s=0.5)
FREE = 200.0


def started(policy: SortearDrive) -> float:
    t = 0.0
    for _ in range(8):  # vía libre confirmada
        policy.step(FREE, t)
        t += 0.1
    return t


class SortearConfigTests(unittest.TestCase):
    def test_la_esquiva_empieza_con_margen_antes_de_la_parada(self):
        config = sortear_config(BASE)
        self.assertIs(config.mode, DriveMode.SORTEAR)
        self.assertGreaterEqual(config.avoid_cm - config.stop_cm, 30)
        self.assertGreater(config.clear_cm, config.avoid_cm)


class SortearDriveTests(unittest.TestCase):
    def test_al_acercarse_gira_para_rodear(self):
        policy = SortearDrive(sortear_config(BASE))
        t = started(policy)
        command = policy.step(60.0, t)
        self.assertGreater(command.speed, 0)
        self.assertNotEqual(command.steer_deg, 0)
        self.assertFalse(command.reverse)

    def test_encajado_delante_retrocede_despacio_y_reintenta(self):
        policy = SortearDrive(sortear_config(BASE))
        t = started(policy)
        commands = []
        for _ in range(12):
            commands.append(policy.step(30.0, t))  # por debajo de la parada
            t += 0.1
        backing = [c for c in commands if c.reverse]
        self.assertTrue(backing)
        self.assertTrue(all(c.speed == MIN_SPEED for c in backing))
        t += BACKUP_S
        after = policy.step(60.0, t)  # tras retroceder ve el obstáculo más lejos: esquiva hacia delante
        self.assertFalse(after.reverse)
        self.assertGreater(after.speed, 0)
        self.assertNotEqual(after.steer_deg, 0)

    def test_no_retrocede_al_arrancar_mientras_confirma_via_libre(self):
        policy = SortearDrive(sortear_config(BASE))
        self.assertFalse(any(policy.step(FREE, 0.1 * i).reverse for i in range(30)))

    def test_retrocesos_acotados(self):
        policy = SortearDrive(sortear_config(BASE))
        t = started(policy)
        for _ in range(400):
            policy.step(20.0, t)
            t += 0.1
        self.assertEqual(policy.backups, MAX_BACKUPS)
        self.assertFalse(policy.step(20.0, t).reverse)


class SortearWiringTests(unittest.TestCase):
    def test_modo_en_el_bus_y_en_las_fabricas(self):
        self.assertIn("SORTEAR", MODES)
        args = _parser().parse_args(["--simulado", "--modo", "esperar", "--mision-continua"])
        factories = _mode_policy_factories(args, None)
        self.assertIsInstance(factories["SORTEAR"](None), SortearDrive)
        self.assertIsInstance(factories["SORTEAR"](0.5), SortearDrive)


if __name__ == "__main__":
    unittest.main()
