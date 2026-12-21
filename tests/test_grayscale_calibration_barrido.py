"""Calibración de la LÍNEA por barrido (cinta estrecha): el robot se desliza de lado cruzando la cinta.

Datos sintéticos construidos con los valores REALES del 3 dic 2026 (A0/A1/A2): suelo
~793/1086/933 y cinta estrecha bajo el sensor ~6/11/403.
"""

from __future__ import annotations

import io
import json
import math
import random
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from robotica import grayscale_calibration as gc
from robotica.grayscale_calibration import (
    FORMAT_VERSION,
    CalibrationError,
    SurfaceStats,
)

FLOOR = {"izquierdo": 793.0, "central": 1086.0, "derecho": 933.0}
TAPE = {"izquierdo": 6.0, "central": 11.0, "derecho": 403.0}
OFFSET_CM = {"izquierdo": -2.0, "central": 0.0, "derecho": 2.0}  # separación entre sensores
CHANNELS = {"izquierdo": "A0", "central": "A1", "derecho": "A2"}


def coverage(distance_cm: float) -> float:
    """Fracción de cinta (1,9 cm de ancho) vista por el sensor a esa distancia de su eje."""
    return 1.0 / (1.0 + math.exp((abs(distance_cm) - 0.95) / 0.1))


def floor_reader(seed=1, noise=8.0):
    rng = random.Random(seed)
    return lambda: {n: FLOOR[n] + rng.gauss(0.0, noise) for n in FLOOR}


def sweep_reader(samples, seed=2, noise=8.0, start_cm=-5.0, end_cm=5.0):
    """Lecturas al deslizar el robot de ``start_cm`` a ``end_cm`` respecto a la cinta."""
    rng = random.Random(seed)
    state = {"i": 0}

    def read():
        x = start_cm + (end_cm - start_cm) * state["i"] / max(1, samples - 1)
        state["i"] += 1
        return {n: min(4095.0, max(0.0, FLOOR[n] + coverage(x + OFFSET_CM[n]) * (TAPE[n] - FLOOR[n])
                                   + rng.gauss(0.0, noise))) for n in FLOOR}  # el ADC satura en 0..4095
    return read


def sequenced(*readers):
    """Cambia de lector en cada aviso (suelo, línea, marca)."""
    current = {"reader": None}
    queue = list(readers)

    def prompt(surface):
        current["reader"] = queue.pop(0)

    return (lambda: current["reader"](), prompt)


class LineSweepStatsTests(unittest.TestCase):
    def test_sweep_keeps_the_darkest_samples_of_each_channel(self):
        floor = gc.collect_surface(floor_reader(), samples=20, interval_s=0.0, sleep=lambda s: None, surface="SUELO")
        line = gc.collect_line_sweep(sweep_reader(100), samples=100, interval_s=0.0, sleep=lambda s: None,
                                     floor=floor)
        for name in FLOOR:
            with self.subTest(name=name):
                self.assertAlmostEqual(line[name].mean, TAPE[name], delta=40.0)
                self.assertGreaterEqual(line[name].n, gc.MIN_SAMPLES)
                self.assertLess(line[name].std, 40.0)

    def test_sweep_respects_inverted_polarity(self):
        floor = {"izquierdo": SurfaceStats(400.0, 8.0, 380.0, 420.0, 20)}
        values = iter([{"izquierdo": 400.0 + 900.0 * coverage(-5 + 10 * i / 59)} for i in range(60)])
        line = gc.collect_line_sweep(lambda: next(values), samples=60, interval_s=0.0, sleep=lambda s: None,
                                     floor=floor, names=("izquierdo",))
        self.assertGreater(line["izquierdo"].mean, 1200.0)

    def test_invalid_reading_aborts_the_sweep(self):
        floor = gc.collect_surface(floor_reader(), samples=20, interval_s=0.0, sleep=lambda s: None, surface="SUELO")
        reader = sweep_reader(60)
        calls = {"n": 0}

        def broken():
            calls["n"] += 1
            values = reader()
            if calls["n"] == 30:
                values["central"] = None
            return values

        with self.assertRaises(CalibrationError):
            gc.collect_line_sweep(broken, samples=60, interval_s=0.0, sleep=lambda s: None, floor=floor)

    def test_sample_count_is_bounded(self):
        floor = gc.collect_surface(floor_reader(), samples=20, interval_s=0.0, sleep=lambda s: None, surface="SUELO")
        for samples in (gc.MIN_SWEEP_SAMPLES - 1, gc.MAX_SWEEP_SAMPLES + 1):
            with self.subTest(samples=samples), self.assertRaises(CalibrationError):
                gc.collect_line_sweep(sweep_reader(100), samples=samples, interval_s=0.0, sleep=lambda s: None,
                                      floor=floor)


class CalibrateWithSweepTests(unittest.TestCase):
    def test_narrow_tape_calibration_is_valid_and_uses_the_tape_values(self):
        read, prompt = sequenced(floor_reader(), sweep_reader(80))
        calibration = gc.calibrate(read, CHANNELS, samples=20, interval_s=0.05, sleep=lambda s: None,
                                   prompt=prompt, line_sweep_s=4.0)
        for name, channel in zip(gc.CHANNEL_NAMES, calibration.channels):
            self.assertAlmostEqual(channel.line_value, TAPE[name], delta=40.0)
            self.assertEqual(channel.polarity, -1)

    def test_sweep_that_never_crosses_the_tape_is_rejected(self):
        read, prompt = sequenced(floor_reader(), sweep_reader(80, start_cm=-9.0, end_cm=-6.0))
        with self.assertRaises(CalibrationError):
            gc.calibrate(read, CHANNELS, samples=20, interval_s=0.05, sleep=lambda s: None, prompt=prompt,
                         line_sweep_s=4.0)

    def test_old_static_mode_is_unchanged(self):
        line = lambda: dict(TAPE)
        read, prompt = sequenced(floor_reader(), line)
        calibration = gc.calibrate(read, CHANNELS, samples=20, interval_s=0.05, sleep=lambda s: None, prompt=prompt)
        self.assertEqual(calibration.center.line.std, 0.0)


class SweepCliTests(unittest.TestCase):
    def test_cli_sweep_writes_a_compatible_file(self):
        prompts = []
        read, prompt = sequenced(floor_reader(), sweep_reader(80))

        class Backend:
            def read(self, binding):
                return None

        def fake_input(text):
            prompts.append(text)
            return ""

        original = gc.calibrate

        def fake_calibrate(read_triplet, adc_channels, **kwargs):
            kwargs["prompt"]("SUELO")
            self.assertEqual(kwargs["line_sweep_s"], 4.0)
            return original(read, adc_channels, samples=kwargs["samples"], interval_s=kwargs["interval_s"],
                                sleep=lambda s: None, prompt=prompt, line_sweep_s=kwargs["line_sweep_s"])

        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "cal.json"
            gc.calibrate = fake_calibrate
            try:
                code = gc.main(["--cableado-verificado", "--linea-barrido", "--salida", str(target)],
                               backend=Backend(), sleep=lambda s: None, stdout=io.StringIO(), input_fn=fake_input)
            finally:
                gc.calibrate = original
            self.assertEqual(code, 0)
            data = json.loads(target.read_text(encoding="utf-8"))
            self.assertEqual(data["version"], FORMAT_VERSION)
            gc.load_calibration(target)

    def test_sweep_prompt_explains_the_movement(self):
        texts = []
        args = gc._parser().parse_args(["--cableado-verificado", "--linea-barrido", "--barrido-s", "5"])
        self.assertEqual(args.barrido_s, 5.0)
        gc._prompt_text("LINEA", args.barrido_s if args.linea_barrido else None, texts.append)
        self.assertIn("5 s", texts[0])
        self.assertIn("cruzando la cinta", texts[0])

    def test_sweep_duration_is_validated(self):
        for value in ("0.5", "31", "nan"):
            with self.subTest(value=value), mock.patch("sys.stderr"), self.assertRaises(SystemExit):
                gc.main(["--cableado-verificado", "--linea-barrido", "--barrido-s", value, "--salida", "x.json"])


if __name__ == "__main__":
    unittest.main()
