"""Pruebas del inventario local de posibles arranques automáticos.

No ejecutan comandos reales del sistema ni usan hardware. El informe sirve para
inspección humana: no demuestra que no existan otros mecanismos de arranque.
"""

from __future__ import annotations

import sys
from pathlib import Path
import unittest

from robotica import startup_audit


class StartupAuditTests(unittest.TestCase):
    def test_collects_every_allowlisted_check_without_shell_or_hardware(self):
        calls: list[tuple[str, ...]] = []

        def runner(command: tuple[str, ...]) -> startup_audit.CommandOutput:
            calls.append(command)
            return startup_audit.CommandOutput(returncode=0, stdout="resultado", stderr="")

        report = startup_audit.collect_startup_audit(runner)

        self.assertEqual(len(report.entries), len(startup_audit.STARTUP_CHECKS))
        self.assertEqual(calls, [check.command for check in startup_audit.STARTUP_CHECKS])
        self.assertTrue(all(entry.status == "OBSERVED" for entry in report.entries))
        forbidden = {"picarx", "robot_hat", "gpio", "pwm", "servo", "motor"}
        self.assertTrue(all(forbidden.isdisjoint(part.lower() for part in command) for command in calls))
        self.assertFalse(any("pip" in part.lower() or "python" in part.lower()
                             for command in calls for part in command))
        root_cron = next(check.command for check in startup_audit.STARTUP_CHECKS if check.key == "root_crontab")
        self.assertEqual(root_cron[:2], ("sudo", "-n"))

    def test_command_failure_is_reported_and_does_not_abort_the_other_checks(self):
        def runner(command: tuple[str, ...]) -> startup_audit.CommandOutput:
            if command[0] == "sudo":
                return startup_audit.CommandOutput(returncode=1, stdout="", stderr="sudo: se requiere contraseña")
            return startup_audit.CommandOutput(returncode=0, stdout="ok", stderr="")

        report = startup_audit.collect_startup_audit(runner)

        root_cron = next(entry for entry in report.entries if entry.key == "root_crontab")
        self.assertEqual(root_cron.status, "UNAVAILABLE")
        self.assertIn("código 1", root_cron.detail)
        self.assertEqual(len(report.entries), len(startup_audit.STARTUP_CHECKS))

    def test_runner_error_becomes_unknown_instead_of_raising(self):
        def runner(command: tuple[str, ...]) -> startup_audit.CommandOutput:
            raise FileNotFoundError(command[0])

        report = startup_audit.collect_startup_audit(runner)

        self.assertTrue(all(entry.status == "UNKNOWN" for entry in report.entries))
        self.assertTrue(all("FileNotFoundError" in entry.detail for entry in report.entries))

    def test_unicode_decode_error_becomes_unknown_instead_of_raising(self):
        error = UnicodeDecodeError("utf-8", b"\xff", 0, 1, "byte invalid")

        def runner(command: tuple[str, ...]) -> startup_audit.CommandOutput:
            raise error

        report = startup_audit.collect_startup_audit(runner)

        self.assertTrue(all(entry.status == "UNKNOWN" for entry in report.entries))
        self.assertTrue(all("UnicodeDecodeError" in entry.detail for entry in report.entries))

    def test_rendered_report_states_its_limits_and_does_not_claim_safety(self):
        report = startup_audit.collect_startup_audit(
            lambda command: startup_audit.CommandOutput(0, "", "")
        )

        rendered = startup_audit.render_report(report)

        self.assertIn("solo lectura", rendered)
        self.assertIn("no demuestra", rendered.lower())
        self.assertIn("No publicar", rendered)
        self.assertNotIn("autoriza movimiento", rendered)

    def test_module_imports_no_hardware_libraries(self):
        root = Path(__file__).resolve().parents[1] / "src"
        code = (
            "import sys; sys.path.insert(0, sys.argv[1]); import robotica.startup_audit; "
            "blocked={'picarx','robot_hat','RPi','gpiozero','smbus','smbus2','spidev','pigpio'}; "
            "print(sorted(name for name in sys.modules if name.split('.')[0] in blocked))"
        )
        result = __import__("subprocess").run(
            [sys.executable, "-I", "-S", "-c", code, str(root)],
            capture_output=True,
            check=True,
            text=True,
        )
        self.assertEqual(result.stdout.strip(), "[]")


if __name__ == "__main__":
    unittest.main()
