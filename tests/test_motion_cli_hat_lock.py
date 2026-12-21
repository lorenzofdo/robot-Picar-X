"""Los CLI de banco que mueven motores toman hat_lock y salen con 2 si la HAT está ocupada."""

from __future__ import annotations

import io
import json
import unittest
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from unittest.mock import MagicMock, patch

from robotica import (center_wheels_cli, controlled_drive_cli, guarded_motion_cli,
                      supervised_advance_cli, supervised_turn_cli, terminal_drive_cli)
from robotica.hat_lock import EXIT_HAT_BUSY

D6 = ["--cableado-verificado", "--zona-despejada-confirmada", "--interruptor-hat-accesible",
      "--entiendo-limites-d6"]

# nombre -> (módulo, argv confirmado, acepta stdout=, atributos de hardware a vigilar)
CASES = {
    "controlled_drive": (controlled_drive_cli,
                         ["run", "--session", "hl", *D6, "--avance-fisico-supervisado"], False,
                         ["RobotHatV4MotionBackend"]),
    "supervised_turn": (supervised_turn_cli,
                        ["--direccion", "LEFT", *D6, "--giro-fisico-supervisado"], False,
                        ["RobotHatV4MotionBackend"]),
    "supervised_advance": (supervised_advance_cli,
                           ["--ultrasonido", "D2:D3", "--umbral-obstaculo-cm", "25", *D6,
                            "--referencia-plana-confirmada", "--avance-fisico-supervisado"], False,
                           ["RobotHatV4MotionBackend", "RobotHatV4ReadOnlyBackend"]),
    "terminal_drive": (terminal_drive_cli,
                       ["--ultrasonido", "D2:D3", "--umbral-obstaculo-cm", "25", "--recorrido-s", "3",
                        "--cableado-verificado", "--zona-despejada-confirmada",
                        "--interruptor-hat-accesible", "--avance-fisico-supervisado"], True, []),
    "guarded_motion": (guarded_motion_cli,
                       ["--ultrasonido", "D2:D3", "--umbral-obstaculo-cm", "25", "--cableado-verificado",
                        "--pulso-fisico", "--entiendo-limites-d5", "--enlace-local-confirmado"], True, []),
    "center_wheels": (center_wheels_cli,
                      ["--ruedas-elevadas", "--interruptor-hat-accesible"], True, []),
}


def _busy(mode, report, path=None):
    report("La HAT ya la usa mision (PID 7)")
    return None


class MotionCliHatLockTests(unittest.TestCase):
    def run_main(self, name, acquire):
        module, argv, takes_out, watched = CASES[name]
        out, err = io.StringIO(), io.StringIO()
        with patch("robotica.hat_lock.acquire_or_report", acquire), redirect_stderr(err), redirect_stdout(out):
            mocks = {attr: patch.object(module, attr, MagicMock()) for attr in watched}
            with ExitStack() as stack:
                started = {attr: stack.enter_context(p) for attr, p in mocks.items()}
                code = module.main(argv, stdout=out) if takes_out else module.main(argv)
        return code, out.getvalue() + err.getvalue(), started

    def test_busy_hat_exits_with_2_without_touching_hardware(self):
        for name in CASES:
            with self.subTest(cli=name):
                code, text, mocks = self.run_main(name, _busy)
                self.assertEqual(code, EXIT_HAT_BUSY)
                self.assertEqual(json.loads(text.strip().splitlines()[-1])["reason"], "HAT_BUSY")
                for mock in mocks.values():
                    mock.assert_not_called()

    def test_acquires_lock_and_releases_it_after_the_motion(self):
        lock = MagicMock()
        modes = []

        def take(mode, report, path=None):
            modes.append(mode)
            return lock

        for name, attr, patched in (
            ("supervised_turn", "execute_supervised_turn", {"outcome": MagicMock(value="COMPLETED"),
                                                            "reason": "X", "direction": "LEFT"}),
            ("controlled_drive", "execute_controlled_drive", {"outcome": MagicMock(value="OPERATOR_STOP"),
                                                              "reason": "X"}),
        ):
            with self.subTest(cli=name):
                lock.reset_mock()
                module = CASES[name][0]
                result = MagicMock(**patched)
                with patch.object(module, attr, return_value=result), \
                        patch.object(module, "RobotHatV4MotionBackend"), \
                        patch("robotica.hat_lock.acquire_or_report", take), \
                        redirect_stdout(io.StringIO()):
                    code = module.main(CASES[name][1])
                self.assertEqual(code, 0)
                lock.release.assert_called_once()
        self.assertEqual(len(modes), 2)

    def test_lock_is_released_when_the_motion_raises(self):
        lock = MagicMock()
        module = supervised_turn_cli
        with patch.object(module, "execute_supervised_turn", side_effect=RuntimeError("x")), \
                patch.object(module, "RobotHatV4MotionBackend"), \
                patch("robotica.hat_lock.acquire_or_report", lambda m, r, p=None: lock), \
                redirect_stdout(io.StringIO()):
            with self.assertRaises(RuntimeError):
                module.main(CASES["supervised_turn"][1])
        lock.release.assert_called_once()

    def test_missing_confirmations_do_not_take_the_lock(self):
        take = MagicMock()
        with patch("robotica.hat_lock.acquire_or_report", take), redirect_stdout(io.StringIO()):
            self.assertEqual(supervised_turn_cli.main(["--direccion", "LEFT"]), 2)
        take.assert_not_called()


if __name__ == "__main__":
    unittest.main()
