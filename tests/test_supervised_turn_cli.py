from __future__ import annotations

from contextlib import redirect_stdout
import io
import json
import unittest
from unittest.mock import MagicMock, patch

from robotica.supervised_turn import SupervisedTurnOutcome, SupervisedTurnResult
from robotica import supervised_turn_cli


class SupervisedTurnCliTests(unittest.TestCase):
    def test_missing_confirmations_never_constructs_hardware_backend(self):
        output = io.StringIO()
        with patch.object(supervised_turn_cli, "RobotHatV4MotionBackend") as backend:
            with redirect_stdout(output):
                code = supervised_turn_cli.main(["--direccion", "LEFT"])
        self.assertEqual(code, 2)
        self.assertEqual(json.loads(output.getvalue())["reason"], "SUPERVISED_PHYSICAL_CONFIRMATION_REQUIRED")
        backend.assert_not_called()

    def test_confirmed_turn_uses_an_explicit_bounded_calibration_pulse(self):
        output = io.StringIO()
        result = SupervisedTurnResult(SupervisedTurnOutcome.COMPLETED, "PULSE_COMPLETED", "RIGHT")
        args = [
            "--direccion", "RIGHT", "--velocidad-fraccion", "0.15", "--duracion-ms", "1000",
            "--cableado-verificado", "--zona-despejada-confirmada",
            "--interruptor-hat-accesible", "--giro-fisico-supervisado", "--entiendo-limites-d6",
        ]
        with patch.object(supervised_turn_cli, "execute_supervised_turn", return_value=result) as execute, \
                patch("robotica.hat_lock.acquire_or_report", lambda mode, report, path=None: MagicMock()):

            with redirect_stdout(output):
                code = supervised_turn_cli.main(args)
        self.assertEqual(code, 0)
        self.assertEqual(execute.call_args.kwargs["direction"], "RIGHT")
        self.assertEqual(execute.call_args.kwargs["limits"].speed_fraction, 0.15)
        self.assertEqual(execute.call_args.kwargs["limits"].duration.total_seconds(), 1.0)

