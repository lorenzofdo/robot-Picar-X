"""Pruebas de la calibración de grises con lector inyectado; sin SDK ni motores."""

import contextlib
from datetime import datetime, timezone
import io
import json
from pathlib import Path
import random
import tempfile
import unittest

from robotica import grayscale_calibration as gc
from robotica.hardware_sensors import RawSensorReading

NOW = datetime(2026, 11, 23, 12, 0, tzinfo=timezone.utc)
ADC = {"izquierdo": "A0", "central": "A1", "derecho": "A2"}
# Valores medios por superficie y canal; el derecho (A2) está invertido.
SURFACES = {
    "SUELO": {"izquierdo": 1200.0, "central": 1300.0, "derecho": 400.0},
    "LINEA": {"izquierdo": 400.0, "central": 450.0, "derecho": 1300.0},
    "MARCA": {"izquierdo": 2400.0, "central": 2500.0, "derecho": 2600.0},
}


class FakeSurfaceReader:
    """Lector que devuelve ruido gaussiano alrededor de la superficie actual."""

    def __init__(self, std=4.0, overrides=None, fail_on=None, seed=1):
        self.surface = None
        self.std = std
        self.overrides = overrides or {}
        self.fail_on = fail_on
        self.rng = random.Random(seed)
        self.calls = 0

    def prompt(self, surface):
        self.surface = surface

    def __call__(self):
        self.calls += 1
        base = {**SURFACES[self.surface], **self.overrides.get(self.surface, {})}
        out = {name: self.rng.gauss(mean, self.std) for name, mean in base.items()}
        if self.fail_on == (self.surface, self.calls):
            out["central"] = None
        return out


def run(reader, **kwargs):
    kwargs.setdefault("samples", 20)
    return gc.calibrate(reader, ADC, interval_s=0.0, prompt=reader.prompt, sleep=lambda s: None, **kwargs)


class StatsTests(unittest.TestCase):
    def test_mean_std_range(self):
        stats = gc.SurfaceStats.from_samples([10.0, 12.0, 14.0, 16.0, 18.0])
        self.assertAlmostEqual(stats.mean, 14.0)
        self.assertAlmostEqual(stats.std, 3.1622776, places=5)
        self.assertEqual((stats.minimum, stats.maximum, stats.n), (10.0, 18.0, 5))

    def test_rejects_few_or_invalid_samples(self):
        with self.assertRaises(gc.CalibrationError):
            gc.SurfaceStats.from_samples([1.0, 2.0])
        with self.assertRaises(gc.CalibrationError):
            gc.SurfaceStats.from_samples([1.0, 2.0, 3.0, 4.0, 5000.0])
        with self.assertRaises(gc.CalibrationError):
            gc.SurfaceStats.from_samples([1.0, 2.0, 3.0, 4.0, float("nan")])


class CalibrateTests(unittest.TestCase):
    def test_polarity_per_channel(self):
        cal = run(FakeSurfaceReader())
        self.assertEqual([c.polarity for c in cal.channels], [-1, -1, 1])
        self.assertEqual([c.channel for c in cal.channels], ["A0", "A1", "A2"])

    def test_threshold_midpoint_and_margin(self):
        cal = run(FakeSurfaceReader())
        for channel in cal.channels:
            self.assertAlmostEqual(channel.threshold, (channel.floor_value + channel.line_value) / 2)
            self.assertGreater(channel.margin, 50)
        self.assertFalse(cal.has_mark)
        self.assertIsNone(cal.left.mark_value)

    def test_position_respects_polarity(self):
        cal = run(FakeSurfaceReader())
        self.assertAlmostEqual(cal.left.position(cal.left.line_value), 1.0)
        self.assertAlmostEqual(cal.right.position(cal.right.line_value), 1.0)
        self.assertAlmostEqual(cal.right.position(cal.right.floor_value), 0.0)
        self.assertAlmostEqual(cal.right.position(cal.right.threshold), 0.5)
        self.assertEqual(cal.right.position(10000.0), 1.0)  # recortado
        self.assertEqual(cal.left.position(10000.0), 0.0)

    def test_with_mark(self):
        cal = run(FakeSurfaceReader(), with_mark=True)
        self.assertTrue(cal.has_mark)
        self.assertAlmostEqual(cal.center.mark_value, 2500.0, delta=10)
        self.assertEqual(cal.center.classify(2490.0, use_mark=True), "MARCA")
        self.assertEqual(cal.center.classify(460.0, use_mark=True), "LINEA")
        self.assertEqual(cal.center.classify(1290.0, use_mark=True), "SUELO")

    def test_rejects_insufficient_margin_with_clear_message(self):
        # Canal central con línea casi igual al suelo.
        reader = FakeSurfaceReader(overrides={"LINEA": {"central": 1290.0}})
        with self.assertRaises(gc.CalibrationError) as ctx:
            run(reader)
        message = str(ctx.exception)
        self.assertIn("rechazada", message)
        self.assertIn("central (A1)", message)
        self.assertNotIn("izquierdo", message)

    def test_rejects_noisy_channel_by_sigma_even_with_large_separation(self):
        reader = FakeSurfaceReader(std=250.0)  # separación 800 pero margen < 3
        with self.assertRaises(gc.CalibrationError):
            run(reader)

    def test_rejects_mark_equal_to_line(self):
        reader = FakeSurfaceReader(overrides={"MARCA": {"izquierdo": 405.0}})
        with self.assertRaises(gc.CalibrationError) as ctx:
            run(reader, with_mark=True)
        self.assertIn("marca", str(ctx.exception))

    def test_invalid_reading_aborts(self):
        reader = FakeSurfaceReader(fail_on=("LINEA", 25))  # lectura 5 de la línea
        with self.assertRaises(gc.CalibrationError) as ctx:
            run(reader)
        self.assertIn("central", str(ctx.exception))

    def test_prompt_order(self):
        seen = []
        reader = FakeSurfaceReader()
        gc.calibrate(reader, ADC, samples=5, with_mark=True, sleep=lambda s: None,
                     prompt=lambda s: (seen.append(s), reader.prompt(s)))
        self.assertEqual(seen, ["SUELO", "LINEA", "MARCA"])


class JsonTests(unittest.TestCase):
    def test_round_trip(self):
        cal = run(FakeSurfaceReader(), with_mark=True)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "calibracion_grises.json"
            gc.save_calibration(path, cal)
            loaded = gc.load_calibration(path)
            data = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(loaded, cal)
        center = data["canales"]["central"]
        for key in ("valor_suelo", "valor_linea", "valor_marca", "umbral", "polaridad", "margen", "canal"):
            self.assertIn(key, center)
        self.assertEqual(data["canales"]["derecho"]["polaridad"], 1)
        self.assertEqual(data["canales"]["izquierdo"]["polaridad"], -1)

    def test_round_trip_without_mark_has_null_mark(self):
        cal = run(FakeSurfaceReader())
        data = cal.to_dict(NOW)
        self.assertIsNone(data["canales"]["central"]["valor_marca"])
        self.assertEqual(gc.GrayscaleCalibration.from_dict(json.loads(json.dumps(data))), cal)

    def test_tampered_or_invalid_files_rejected(self):
        cal = run(FakeSurfaceReader())
        good = cal.to_dict(NOW)
        tampered = json.loads(json.dumps(good))
        tampered["canales"]["derecho"]["polaridad"] = -1
        missing = json.loads(json.dumps(good))
        del missing["canales"]["central"]
        wrong_version = {**good, "version": 99}
        for bad in (tampered, missing, wrong_version, [], {"version": 1}):
            with self.subTest(bad=str(bad)[:40]), self.assertRaises(gc.CalibrationError):
                gc.GrayscaleCalibration.from_dict(bad)

    def test_load_rejects_poor_margin_and_missing_file(self):
        poor = gc.GrayscaleCalibration(
            gc.ChannelCalibration("A0", gc.SurfaceStats(1200, 5, 1190, 1210, 20), gc.SurfaceStats(1210, 5, 1200, 1220, 20)),
            run(FakeSurfaceReader()).center, run(FakeSurfaceReader()).right)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "c.json"
            gc.save_calibration(path, poor)
            with self.assertRaises(gc.CalibrationError):
                gc.load_calibration(path)
            with self.assertRaises(gc.CalibrationError):
                gc.load_calibration(Path(tmp) / "no_existe.json")
            path.write_text("{no es json", encoding="utf-8")
            with self.assertRaises(gc.CalibrationError):
                gc.load_calibration(path)


class FakeAdc:
    def __init__(self, value):
        self.value = value

    def read(self):
        return self.value


class FakeSdk:
    """SDK falso: ADC cuyo valor depende de la superficie actual."""

    def __init__(self):
        self.surface_index = -1
        self.rng = random.Random(7)
        self.created = []

    def ADC(self, channel):
        self.created.append(channel)
        name = {"A0": "izquierdo", "A1": "central", "A2": "derecho"}[channel]
        sdk = self

        class Adc:
            def read(self_inner):
                surface = ("SUELO", "LINEA", "MARCA")[sdk.surface_index]
                return int(sdk.rng.gauss(SURFACES[surface][name], 3))

        return Adc()


class CliTests(unittest.TestCase):
    def run_cli(self, argv, sdk=None, inputs=None):
        sdk = sdk or FakeSdk()
        iterator = iter(inputs if inputs is not None else [None] * 5)

        def fake_input(prompt):
            next(iterator)
            sdk.surface_index += 1
            return ""

        out = io.StringIO()
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            code = gc.main(argv, module_loader=lambda: sdk, clock=lambda: NOW, sleep=lambda s: None,
                           stdout=out, input_fn=fake_input)
        return code, out.getvalue(), err.getvalue(), sdk

    def test_cli_writes_calibration(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "calibracion_grises.json"
            code, out, _, sdk = self.run_cli(["--cableado-verificado", "--con-marca", "--muestras", "10",
                                              "--salida", str(path)])
            self.assertEqual(code, 0, out)
            self.assertTrue(gc.load_calibration(path).has_mark)
            self.assertEqual(sorted(sdk.created), ["A0", "A1", "A2"])
            self.assertIn("polaridad", out)

    def test_cli_custom_channels(self):
        sdk = FakeSdk()
        # A5 sustituye al canal derecho: el SDK falso no lo conoce -> fallo de lectura, nunca éxito.
        with tempfile.TemporaryDirectory() as tmp:
            code, _, err, _ = self.run_cli(["--cableado-verificado", "--derecho", "A5", "--muestras", "5",
                                            "--salida", str(Path(tmp) / "x.json")], sdk=sdk)
            self.assertEqual(code, 1)
            self.assertFalse((Path(tmp) / "x.json").exists())
            self.assertIn("inválida", err)

    def test_cli_requires_wiring_declaration_and_distinct_channels(self):
        for argv in (["--muestras", "5"], ["--cableado-verificado", "--izquierdo", "A1"]):
            with self.subTest(argv=argv), self.assertRaises(SystemExit) as ctx, \
                    contextlib.redirect_stderr(io.StringIO()):
                self.run_cli(argv)
            self.assertEqual(ctx.exception.code, 2)

    def test_cli_does_not_overwrite_without_flag(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "c.json"
            path.write_text("previo", encoding="utf-8")
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                self.run_cli(["--cableado-verificado", "--salida", str(path)])
            self.assertEqual(path.read_text(encoding="utf-8"), "previo")
            code, *_ = self.run_cli(["--cableado-verificado", "--muestras", "5", "--salida", str(path),
                                     "--sobrescribir"])
            self.assertEqual(code, 0)

    def test_cli_rejects_without_writing(self):
        sdk = FakeSdk()
        original = SURFACES["LINEA"]["central"]
        SURFACES["LINEA"]["central"] = 1295.0
        try:
            with tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / "c.json"
                code, _, err, _ = self.run_cli(["--cableado-verificado", "--muestras", "5",
                                                "--salida", str(path)], sdk=sdk)
                self.assertEqual(code, 1)
                self.assertIn("rechazada", err)
                self.assertFalse(path.exists())
        finally:
            SURFACES["LINEA"]["central"] = original

    def test_cli_interrupt_returns_130(self):
        out, err = io.StringIO(), io.StringIO()

        def interrupted(prompt):
            raise EOFError

        with contextlib.redirect_stderr(err):
            code = gc.main(["--cableado-verificado", "--salida", "no_se_crea.json"], module_loader=FakeSdk,
                           clock=lambda: NOW, sleep=lambda s: None, stdout=out, input_fn=interrupted)
        self.assertEqual(code, 130)
        self.assertFalse(Path("no_se_crea.json").exists())

    def test_module_never_references_actuators(self):
        source = Path(gc.__file__).read_text(encoding="utf-8")
        for forbidden in ("Picarx", "PWM", "Servo", "Motor", "import robot_hat", "import picarx"):
            self.assertNotIn(forbidden, source.replace("Picarx()", "").replace("PWM, servos ni motores", ""),
                             forbidden)


if __name__ == "__main__":
    unittest.main()


class AddFloorsTests(unittest.TestCase):
    """--anadir-suelos: se mantiene suelo y cinta calibrados y se miden 1-2 suelos más."""

    def _reader(self, floors):
        reader = FakeSurfaceReader()
        for n, values in enumerate(floors, start=2):
            SURFACES.setdefault(f"SUELO{n}", values)
            reader.overrides[f"SUELO{n}"] = values
        return reader

    def test_keeps_line_and_uses_floor_closest_to_line(self):
        base = run(FakeSurfaceReader())
        darker = {"izquierdo": 900.0, "central": 1000.0, "derecho": 700.0}
        lighter = {"izquierdo": 1500.0, "central": 1600.0, "derecho": 200.0}
        reader = self._reader([darker, lighter])
        cal, measured = gc.add_floors(base, reader, 2, interval_s=0.0, prompt=reader.prompt, sleep=lambda s: None)
        self.assertEqual(len(measured), 2)
        for name, old, new in zip(gc.CHANNEL_NAMES, base.channels, cal.channels):
            self.assertEqual(new.line, old.line)  # la cinta no se toca
            self.assertAlmostEqual(new.floor_value, darker[name], delta=10)  # el suelo más parecido a la cinta
        # Un suelo más claro que el umbral sigue siendo SUELO.
        self.assertEqual(cal.left.classify(lighter["izquierdo"], use_mark=False), gc.SURFACE_FLOOR)

    def test_rejects_floor_that_looks_like_tape(self):
        base = run(FakeSurfaceReader())
        reader = self._reader([{"izquierdo": 410.0, "central": 460.0, "derecho": 1290.0}])
        with self.assertRaises(gc.CalibrationError):
            gc.add_floors(base, reader, 1, interval_s=0.0, prompt=reader.prompt, sleep=lambda s: None)
        with self.assertRaises(gc.CalibrationError):
            gc.add_floors(base, reader, 3, interval_s=0.0, prompt=reader.prompt, sleep=lambda s: None)
