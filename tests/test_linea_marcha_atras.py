"""--linea-marcha-atras: al perder la línea retrocede despacio buscándola en vez de pararse."""

from __future__ import annotations

import unittest

from test_line_follow import make_calibration, readings
from test_mission_runner import World, build

from robotica.autonomy import MIN_SPEED, AutonomyConfig, DriveCommand, DriveMode, MotionState
from robotica.line_drive import MAX_REVERSES, LineDrivePolicy
from robotica.line_follow import LineFollowConfig, LineFollowPolicy
from robotica.mission_cli import _parser

FREE = 150.0
LOST = readings(0, 0, 0)


def policy(reverse_s: float = 1.5) -> LineDrivePolicy:
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=40, clear_cm=60, clear_confirm_s=0.5,
                              cruise_speed=0.4)
    line = LineFollowPolicy(make_calibration(), LineFollowConfig(max_lost_s=0.5))
    return LineDrivePolicy(autonomy, line, reverse_search_s=reverse_s)


def drive_until_reverse(p: LineDrivePolicy, t0: float = 0.0) -> tuple[DriveCommand, float]:
    t = t0
    for _ in range(8):  # vía libre confirmada (0,5 s) con la línea vista a la derecha
        p.step(FREE, t, readings(0, 0.3, 1))
        t += 0.1
    command = p.step(FREE, t, LOST)
    while not command.reverse and command.state is not MotionState.BLOCKED and t < t0 + 5:
        t += 0.1
        command = p.step(FREE, t, LOST)
    return command, t


class PolicyTests(unittest.TestCase):
    def test_sin_la_opcion_se_bloquea_como_siempre(self):
        command, _ = drive_until_reverse(policy(0.0))
        self.assertEqual(command.state, MotionState.BLOCKED)
        self.assertFalse(command.reverse)

    def test_pierde_la_linea_y_retrocede_despacio_girando_al_contrario(self):
        command, _ = drive_until_reverse(policy())
        self.assertTrue(command.reverse)
        self.assertEqual(command.speed, MIN_SPEED)
        self.assertEqual(command.reason, "LINE_REVERSING")
        self.assertLess(command.steer_deg, 0)  # la vio a la derecha: atrás con la dirección a la izquierda

    def test_al_encontrarla_vuelve_a_seguir_hacia_delante(self):
        p = policy()
        _, t = drive_until_reverse(p)
        found = p.step(FREE, t + 0.1, readings(0, 1, 0))
        self.assertEqual((found.reason, found.reverse, found.speed), ("LINE_FOUND_REVERSING", False, 0.0))
        forward = p.step(FREE, t + 0.2, readings(0, 1, 0))
        self.assertGreater(forward.speed, 0)
        self.assertFalse(forward.reverse)

    def test_marcha_atras_a_pulsos_para_y_mira_los_grises(self):
        p = policy()
        _, t = drive_until_reverse(p)
        commands = [p.step(FREE, t + 0.05 * i, LOST) for i in range(1, 16)]
        moving = [c for c in commands if c.reverse and c.speed > 0]
        paused = [c for c in commands if c.speed == 0 and c.reason == "LINE_RECOVERY_SETTLE"]
        self.assertTrue(moving and paused)  # alterna mover y parar
        self.assertTrue(all(c.steer_deg < 0 for c in paused))  # en la pausa mantiene la dirección
        # Si en una pausa ve la línea, deja de retroceder.
        found = p.step(FREE, t + 0.85, readings(0, 1, 0))
        self.assertFalse(found.reverse)

    def test_si_no_la_encuentra_se_bloquea(self):
        p = policy(0.5)
        _, t = drive_until_reverse(p)
        command = p.step(FREE, t + 0.6, LOST)
        self.assertEqual((command.state, command.reason), (MotionState.BLOCKED, "LINE_REVERSE_EXHAUSTED"))

    def test_como_mucho_tres_busquedas(self):
        p = policy()
        t = 0.0
        for attempt in range(MAX_REVERSES):
            command, t = drive_until_reverse(p, t)
            self.assertTrue(command.reverse, attempt)
            p.step(FREE, t + 0.1, readings(0, 1, 0))
            t += 0.2
        command, _ = drive_until_reverse(p, t)
        self.assertEqual(command.state, MotionState.BLOCKED)

    def test_tras_recuperarla_y_seguirla_los_intentos_vuelven_a_empezar(self):
        # Pista larga con muchas curvas: cada pérdida resuelta no gasta intentos de la siguiente.
        p = policy()
        t = 0.0
        for attempt in range(MAX_REVERSES * 3):
            command, t = drive_until_reverse(p, t)
            self.assertTrue(command.reverse, attempt)
            for _ in range(25):  # la encuentra y la sigue 2,5 s sin cortes
                t += 0.1
                p.step(FREE, t, readings(0, 1, 0))
            t += 0.1

    def test_obstaculo_delante_para_aunque_este_buscando(self):
        p = policy()
        _, t = drive_until_reverse(p)
        self.assertEqual(p.step(10.0, t + 0.1, LOST).speed, 0.0)

    def test_tiempo_validado(self):
        for bad in (-1, 3.5, True):
            with self.assertRaises(ValueError):
                policy(bad)


class _ReverseWorld(World):
    def drive_backward(self, speed):
        self.events.append(("backward", speed))


class RunnerTests(unittest.TestCase):
    def _run(self, world):
        runner = build(world, drive_s=3.0)
        runner._apply(DriveCommand(MIN_SPEED, -10.0, MotionState.CRUISE, "LINE_REVERSING", reverse=True))

    def test_runner_manda_marcha_atras(self):
        world = _ReverseWorld()
        self._run(world)
        self.assertIn(("backward", MIN_SPEED), world.events)
        self.assertFalse([e for e in world.events if e[0] == "forward"])

    def test_motor_sin_marcha_atras_para_en_vez_de_avanzar(self):
        world = World()
        self._run(world)
        self.assertFalse([e for e in world.events if e[0] == "forward"])


class CliTests(unittest.TestCase):
    def test_opciones(self):
        args = _parser().parse_args(["--modo", "linea", "--linea-marcha-atras", "--linea-marcha-atras-s", "2"])
        self.assertTrue(args.linea_marcha_atras)
        self.assertEqual(args.linea_marcha_atras_s, 2.0)


if __name__ == "__main__":
    unittest.main()
