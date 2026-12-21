from __future__ import annotations

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from robotica.controlled_drive import ControlledDriveOutcome, ControlledDriveResult
from robotica import controlled_drive_cli


class ControlledDriveCliTests(unittest.TestCase):
    def test_stop_creates_session_marker_without_constructing_hardware(self):
        session = "unit-stop"
        marker = controlled_drive_cli._marker(session)
        marker.unlink(missing_ok=True)
        output = io.StringIO()
        try:
            with patch.object(controlled_drive_cli, "RobotHatV4MotionBackend") as backend:
                with redirect_stdout(output):
                    code = controlled_drive_cli.main(["stop", "--session", session])
            self.assertEqual(code, 0)
            self.assertTrue(marker.exists())
            self.assertEqual(json.loads(output.getvalue())["outcome"], "STOP_REQUESTED")
            backend.assert_not_called()
        finally:
            marker.unlink(missing_ok=True)

    def test_run_requires_physical_confirmations_before_hardware(self):
        output = io.StringIO()
        with patch.object(controlled_drive_cli, "RobotHatV4MotionBackend") as backend:
            with redirect_stdout(output):
                code = controlled_drive_cli.main(["run", "--session", "unit-run"])
        self.assertEqual(code, 2)
        self.assertEqual(json.loads(output.getvalue())["reason"], "SUPERVISED_PHYSICAL_CONFIRMATION_REQUIRED")
        backend.assert_not_called()

    def test_confirmed_run_reports_operator_stop(self):
        output = io.StringIO()
        result = ControlledDriveResult(ControlledDriveOutcome.OPERATOR_STOP, "STOP_REQUEST_FILE")
        args = [
            "run", "--session", "unit-run", "--cableado-verificado", "--zona-despejada-confirmada",
            "--interruptor-hat-accesible", "--avance-fisico-supervisado", "--entiendo-limites-d6",
        ]
        with patch.object(controlled_drive_cli, "execute_controlled_drive", return_value=result) as execute, \
                patch("robotica.hat_lock.acquire_or_report", lambda mode, report, path=None: MagicMock()):

            with redirect_stdout(output):
                code = controlled_drive_cli.main(args)
        self.assertEqual(code, 0)
        self.assertEqual(execute.call_args.kwargs["limits"].max_duration.total_seconds(), 5)
        self.assertEqual(json.loads(output.getvalue())["outcome"], "OPERATOR_STOP")

