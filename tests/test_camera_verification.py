"""Lectura y contraste de registros/verificacion_servo_camara.json (eje, signo y rango medidos en banco)."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from robotica.camera_verification import CameraVerificationError, load_camera_verification


def entry(channel="P0", axis="pan", ok=True, invert=False, positive=10.0, negative=-10.0, state="completa"):
    return {"canal": channel, "eje": axis, "estado": state,
            "rango_util": {"positivo_deg": positive, "negativo_deg": negative, "minimo_visible_deg": 5.0},
            "conclusion": {"canal": channel, "eje": axis, "ok": ok, "invertir_sugerido": invert if ok else None}}


class LoadVerificationTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.path = Path(self._tmp.name) / "verificacion.json"

    def write(self, entries):
        self.path.write_text(json.dumps(entries), encoding="utf-8")

    def code(self, pan="P0", tilt="P2"):
        with self.assertRaises(CameraVerificationError) as ctx:
            load_camera_verification(self.path, pan, tilt)
        return ctx.exception.code

    def test_returns_measured_axes_inversion_and_limits(self):
        self.write([entry("P0", "pan", invert=True, positive=10.0, negative=-5.0),
                    entry("P2", "tilt", positive=10.0, negative=-10.0)])
        result = load_camera_verification(self.path, "P0", "P2")
        self.assertEqual((result.pan.channel, result.pan.invert, result.pan.limits), ("P0", True, (-5.0, 10.0)))
        self.assertEqual((result.tilt.channel, result.tilt.invert, result.tilt.limits), ("P2", False, (-10.0, 10.0)))

    def test_works_with_pins_swapped_between_axes(self):
        self.write([entry("P2", "pan"), entry("P0", "tilt")])
        result = load_camera_verification(self.path, "P2", "P0")
        self.assertEqual((result.pan.channel, result.tilt.channel), ("P2", "P0"))

    def test_missing_file(self):
        self.assertEqual(self.code(), "CAMERA_VERIFICATION_MISSING")

    def test_unreadable_or_not_a_list(self):
        self.path.write_text("{no json", encoding="utf-8")
        self.assertEqual(self.code(), "CAMERA_VERIFICATION_MISSING")
        self.write({"canal": "P0"})
        self.assertEqual(self.code(), "CAMERA_VERIFICATION_MISSING")

    def test_channel_without_entry(self):
        self.write([entry("P0", "pan")])
        self.assertEqual(self.code(), "CAMERA_VERIFICATION_MISSING_CHANNEL:P2")

    def test_last_entry_of_the_channel_decides(self):
        self.write([entry("P0", "pan"), entry("P2", "tilt"), entry("P0", "pan", ok=False)])
        self.assertEqual(self.code(), "CAMERA_VERIFICATION_NOT_OK:P0")
        self.write([entry("P0", "pan", ok=False), entry("P2", "tilt"), entry("P0", "pan")])
        self.assertIsNotNone(load_camera_verification(self.path, "P0", "P2"))

    def test_aborted_run_is_not_ok_even_with_ok_flag(self):
        self.write([entry("P0", "pan", state="abortada"), entry("P2", "tilt")])
        self.assertEqual(self.code(), "CAMERA_VERIFICATION_NOT_OK:P0")

    def test_axis_must_match_the_pin_role(self):
        self.write([entry("P0", "tilt"), entry("P2", "pan")])
        self.assertEqual(self.code(), "CAMERA_VERIFICATION_AXIS_MISMATCH:P0")

    def test_zero_width_range_is_not_ok(self):
        self.write([entry("P0", "pan", positive=0.0, negative=0.0), entry("P2", "tilt")])
        self.assertEqual(self.code(), "CAMERA_VERIFICATION_NOT_OK:P0")

    def test_malformed_entries_are_ignored_not_fatal(self):
        self.write(["texto", None, {"canal": "P0"}, entry("P0", "pan"), entry("P2", "tilt")])
        self.assertIsNotNone(load_camera_verification(self.path, "P0", "P2"))

    def test_non_numeric_range_is_not_ok(self):
        bad = entry("P0", "pan")
        bad["rango_util"]["positivo_deg"] = "diez"
        self.write([bad, entry("P2", "tilt")])
        self.assertEqual(self.code(), "CAMERA_VERIFICATION_NOT_OK:P0")


if __name__ == "__main__":
    unittest.main()
