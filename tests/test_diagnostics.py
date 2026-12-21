"""Comprueba el diagnóstico de software con entradas controladas, sin hardware.

Estas pruebas no leen la Raspberry real: sustituyen archivos y comandos por
valores conocidos para comprobar cómo se interpretan.
"""

import ast
import contextlib
import io
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

from robotica import diagnostics


ROOT = Path(__file__).resolve().parents[1]
UNKNOWN = diagnostics.UNKNOWN

GOOD_FILES = {
    "/proc/device-tree/model": ("Raspberry Pi 5 Model B Rev 1.1", ""),
    "/proc/meminfo": ("MemTotal:        8255824 kB\nMemFree: 1 kB", ""),
}
GOOD_COMMANDS = {
    "measure_temp": ("temp=43.3'C", ""),
    "get_throttled": ("throttled=0x0", ""),
}


def collect_with(files=None, commands=None):
    """Ejecuta collect() con respuestas elegidas por argumento, no por orden."""
    files = {**GOOD_FILES, **(files or {})}
    commands = {**GOOD_COMMANDS, **(commands or {})}
    with patch.object(diagnostics, "_read_text", side_effect=lambda path: files[path]), \
         patch.object(diagnostics, "_run_vcgencmd", side_effect=lambda arg: commands[arg]):
        return diagnostics.collect()


class CollectTests(unittest.TestCase):
    def test_collects_valid_system_readings(self):
        result = collect_with()
        self.assertEqual(result["modelo"], "Raspberry Pi 5 Model B Rev 1.1")
        self.assertEqual(result["memoria_total"], "8255824 kB")
        self.assertEqual(result["temperatura_soc"], "43.3 °C")
        self.assertEqual(result["throttled"], "0x0")

    def test_unknown_values_keep_their_reason(self):
        result = collect_with(
            files={"/proc/device-tree/model": (None, "no existe")},
            commands={"measure_temp": (None, "vcgencmd no encontrado")},
        )
        self.assertEqual(result["modelo"], f"{UNKNOWN} (no existe)")
        self.assertEqual(result["temperatura_soc"], f"{UNKNOWN} (vcgencmd no encontrado)")

    def test_unexpected_formats_are_unknown(self):
        cases = {
            "memoria_total": dict(files={"/proc/meminfo": ("MemFree: 1 kB", "")}),
            "temperatura_soc": dict(commands={"measure_temp": ("temp=nan'C", "")}),
            "throttled": dict(commands={"get_throttled": ("throttled=0xZ", "")}),
        }
        for field, overrides in cases.items():
            with self.subTest(field=field):
                self.assertEqual(collect_with(**overrides)[field], f"{UNKNOWN} (formato inesperado)")

    def test_memory_in_other_units_is_unknown(self):
        result = collect_with(files={"/proc/meminfo": ("MemTotal: 100 MB", "")})
        self.assertEqual(result["memoria_total"], f"{UNKNOWN} (formato inesperado)")

    def test_empty_model_is_unknown(self):
        result = collect_with(files={"/proc/device-tree/model": ("", "")})
        self.assertEqual(result["modelo"], f"{UNKNOWN} (vacío)")

    def test_temperature_formats(self):
        cases = {
            "temp=-5.0'C": "-5.0 °C",
            "temp=43'C": "43 °C",
            "temp=43,3'C": None,
            "temp= 43.3'C": None,
        }
        for raw, expected in cases.items():
            with self.subTest(raw=raw):
                value = collect_with(commands={"measure_temp": (raw, "")})["temperatura_soc"]
                if expected is None:
                    self.assertTrue(value.startswith(UNKNOWN))
                else:
                    self.assertEqual(value, expected)

    def test_throttled_keeps_raw_value_and_rejects_other_formats(self):
        cases = {"throttled=0x50005": "0x50005", "throttled=0X5": None, "throttled=5": None}
        for raw, expected in cases.items():
            with self.subTest(raw=raw):
                value = collect_with(commands={"get_throttled": (raw, "")})["throttled"]
                if expected is None:
                    self.assertTrue(value.startswith(UNKNOWN))
                else:
                    self.assertEqual(value, expected)


class ThrottledTests(unittest.TestCase):
    def test_zero_means_no_flag_since_boot(self):
        self.assertIn("ningún indicador", diagnostics.describe_throttled("0x0"))

    def test_active_and_past_flags_are_named(self):
        text = diagnostics.describe_throttled("0x50005")
        for expected in ("falta de tensión ahora", "limitación activa ahora",
                         "falta de tensión desde el arranque", "limitación desde el arranque"):
            with self.subTest(expected=expected):
                self.assertIn(expected, text)

    def test_each_documented_bit_has_its_meaning(self):
        # Textos escritos a mano, no copiados de la tabla del código.
        expected = {
            0: "falta de tensión ahora",
            1: "frecuencia ARM limitada ahora",
            2: "limitación activa ahora",
            3: "límite térmico suave ahora",
            16: "falta de tensión desde el arranque",
            17: "frecuencia ARM limitada desde el arranque",
            18: "limitación desde el arranque",
            19: "límite térmico suave desde el arranque",
        }
        for bit, meaning in expected.items():
            with self.subTest(bit=bit):
                self.assertEqual(diagnostics.describe_throttled(hex(1 << bit)), meaning)

    def test_unknown_bits_are_reported(self):
        self.assertIn("bits no documentados", diagnostics.describe_throttled("0x100"))

    def test_invalid_value_is_not_described(self):
        self.assertEqual(diagnostics.describe_throttled(UNKNOWN), "")


class ReadTextTests(unittest.TestCase):
    def test_strips_nulls(self):
        with patch.object(diagnostics.Path, "read_text", return_value="Raspberry Pi\x00\n"):
            self.assertEqual(diagnostics._read_text("/proc/device-tree/model"), ("Raspberry Pi", ""))

    def test_errors_return_reason(self):
        cases = {
            FileNotFoundError(): "no existe",
            PermissionError(): "sin permiso de lectura",
            UnicodeDecodeError("utf-8", b"\xff", 0, 1, "invalid"): "texto no válido",
            OSError(): "error de lectura (OSError)",
        }
        for error, reason in cases.items():
            with self.subTest(error=type(error).__name__), \
                 patch.object(diagnostics.Path, "read_text", side_effect=error):
                self.assertEqual(diagnostics._read_text("/proc/meminfo"), (None, reason))


class CommandTests(unittest.TestCase):
    def test_errors_return_reason(self):
        failure = subprocess.CalledProcessError(255, ["vcgencmd"], stderr="VCHI initialization failed\n")
        cases = {
            FileNotFoundError(): "vcgencmd no encontrado",
            subprocess.TimeoutExpired("vcgencmd", 3): "tiempo agotado",
            failure: "VCHI initialization failed",
            PermissionError(): "error al ejecutar vcgencmd (PermissionError)",
        }
        for error, reason in cases.items():
            with self.subTest(error=type(error).__name__), \
                 patch.object(diagnostics.subprocess, "run", side_effect=error):
                value, why = diagnostics._run_vcgencmd("measure_temp")
                self.assertIsNone(value)
                self.assertIn(reason, why)

    def test_permission_failure_mentions_video_group(self):
        failure = subprocess.CalledProcessError(255, ["vcgencmd"], stderr="")
        with patch.object(diagnostics.subprocess, "run", side_effect=failure):
            self.assertIn("grupo video", diagnostics._run_vcgencmd("measure_temp")[1])

    def test_command_has_no_shell_and_timeout(self):
        with patch.object(diagnostics.subprocess, "run") as run:
            run.return_value.stdout = "throttled=0x0\n"
            self.assertEqual(diagnostics._run_vcgencmd("get_throttled"), ("throttled=0x0", ""))
        args, kwargs = run.call_args
        self.assertEqual(args[0], ["vcgencmd", "get_throttled"])
        self.assertEqual(kwargs["timeout"], 3)
        self.assertTrue(kwargs["capture_output"])
        self.assertNotIn("shell", kwargs)

    def test_only_expected_files_and_commands_are_used(self):
        paths = []

        def fake_read(self, *args, **kwargs):
            paths.append(str(self).replace("\\", "/"))
            return ""

        def forbidden(*args, **kwargs):
            raise AssertionError(f"acceso no previsto: {args!r}")

        with patch.object(diagnostics.Path, "read_text", fake_read), \
             patch.object(diagnostics.subprocess, "run") as run, \
             patch("builtins.open", forbidden), \
             patch.object(diagnostics.subprocess, "Popen", forbidden), \
             patch("os.system", forbidden), patch("os.popen", forbidden):
            run.return_value.stdout = ""
            diagnostics.collect()
        self.assertEqual(sorted(paths), ["/proc/device-tree/model", "/proc/meminfo"])
        self.assertEqual({tuple(c.args[0]) for c in run.call_args_list},
                         {("vcgencmd", "measure_temp"), ("vcgencmd", "get_throttled")})


class OutputTests(unittest.TestCase):
    def render(self, **overrides):
        data = {"fecha_local": "fecha", "modelo": "modelo", "memoria_total": "1 kB",
                "temperatura_soc": "1 °C", "throttled": "0x0", **overrides}
        output = io.StringIO()
        with patch.object(diagnostics, "collect", return_value=data), contextlib.redirect_stdout(output):
            diagnostics.main()
        return output.getvalue()

    def test_output_states_limits(self):
        text = self.render().lower()
        for expected in ("no autoriza movimiento", "reloj no verificado", "lectura puntual",
                         "no mide batería", "falta de tensión", "por temperatura"):
            with self.subTest(expected=expected):
                self.assertIn(expected, text)

    def test_output_does_not_restrict_throttled_to_5v_input(self):
        self.assertNotIn("solo la entrada de 5 v", self.render().lower())

    def test_output_never_claims_safety_or_approval(self):
        text = self.render().lower()
        for forbidden in ("seguro", "aprobado", "superad", "validado"):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, text)


class NoHardwareImportTests(unittest.TestCase):
    def test_diagnostics_imports_only_standard_modules(self):
        tree = ast.parse((ROOT / "src" / "robotica" / "diagnostics.py").read_text(encoding="utf-8"))
        imported = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported.update(alias.name.split(".")[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom):
                imported.add((node.module or "").split(".")[0])
        self.assertEqual(imported, {"__future__", "datetime", "pathlib", "re", "subprocess"})

    def test_modules_do_not_import_hardware_libraries(self):
        code = (
            "import sys; sys.path.insert(0, 'src'); "
            "import robotica.diagnostics, robotica.safety; "
            "bad = sorted(m for m in sys.modules if m.split('.')[0] in "
            "{'RPi', 'gpiozero', 'smbus', 'smbus2', 'picarx', 'robot_hat', 'spidev', "
            "'pigpio', 'picamera2', 'vilib'}); "
            "assert not bad, bad"
        )
        result = subprocess.run([sys.executable, "-I", "-S", "-B", "-c", code], cwd=ROOT,
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
