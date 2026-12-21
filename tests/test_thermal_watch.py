"""Pruebas de lógica; no verifican temperaturas ni el robot real."""
import unittest
from unittest.mock import patch
from robotica import thermal_watch


class ThermalWatchTests(unittest.TestCase):
    @patch("robotica.thermal_watch.diagnostics._run_vcgencmd")
    def test_ok_and_historical_warning(self, run):
        run.side_effect = [("temp=43.3'C", ""), ("throttled=0x10000", "")]
        ok, text = thermal_watch.sample(70)
        self.assertTrue(ok)
        self.assertIn("desde el arranque", text)

    @patch("robotica.thermal_watch.diagnostics._run_vcgencmd")
    def test_active_flags_and_threshold_stop(self, run):
        for temperature, flags in [("temp=70.0'C", "throttled=0x0"), ("temp=43.3'C", "throttled=0x1")]:
            run.side_effect = [(temperature, ""), (flags, "")]
            self.assertFalse(thermal_watch.sample(70)[0])

    @patch("robotica.thermal_watch.diagnostics._run_vcgencmd")
    def test_missing_or_invalid_reading_stops(self, run):
        for temperature, flags in [(None, "throttled=0x0"), ("temp=43.3'C", None), ("temp=999'C", "throttled=0x0"), ("temp=43.3'C", "throttled=0x10")]:
            run.side_effect = [(temperature, ""), (flags, "")]
            self.assertFalse(thermal_watch.sample(70)[0])

    def test_limit_required_and_invalid_parameters_rejected(self):
        for args in ([], ["--limite", "nan"], ["--limite", "80"], ["--limite", "70", "--intervalo", "0"]):
            with self.subTest(args=args), self.assertRaises(SystemExit):
                thermal_watch.main(args)
