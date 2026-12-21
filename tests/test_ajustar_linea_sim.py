"""Pruebas de tools/ajustar_linea_sim.py (barrido en simulación)."""

import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import ajustar_linea_sim as tool  # noqa: E402
from robotica.grayscale_calibration import load_calibration  # noqa: E402
from robotica.line_follow import LineFollowConfig  # noqa: E402
from robotica.simulation import write_sim_calibration  # noqa: E402


def calibration():
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "cal.json"
        write_sim_calibration(path)
        return load_calibration(path)


class ScenarioTests(unittest.TestCase):
    def test_scenarios_cover_radii_lengths_noise_and_offsets(self):
        scenarios = tool.build_scenarios()
        self.assertEqual({s.radius_cm for s in scenarios}, {40.0, 60.0, 100.0})
        self.assertTrue(all(2.0 <= s.length_cm / 100 <= 2.5 for s in scenarios))
        self.assertEqual({s.noise_std for s in scenarios}, {0.0, 25.0})
        self.assertGreater(len({(s.start_lateral_cm, s.start_heading_deg) for s in scenarios}), 1)
        for scenario in scenarios:
            self.assertGreater(scenario.track().tail_cm, scenario.track().band_depth_cm)

    def test_default_config_reaches_the_bay_on_every_scenario(self):
        cal = calibration()
        for scenario in tool.build_scenarios((225.0,)):
            with self.subTest(scenario=scenario):
                result = tool.run_scenario(cal, LineFollowConfig(), 0.30, scenario)
                self.assertTrue(result.success, result)
                self.assertLess(result.max_error_cm, 3.0)

    def test_run_is_deterministic(self):
        cal, scenario = calibration(), tool.build_scenarios((225.0,))[1]
        self.assertEqual(tool.run_scenario(cal, LineFollowConfig(), 0.25, scenario),
                         tool.run_scenario(cal, LineFollowConfig(), 0.25, scenario))

    def test_too_low_gain_loses_the_line(self):
        cal = calibration()
        combo = tool.evaluate_combo(cal, 12.0, 0.0, 0.30, tool.build_scenarios((225.0,)))
        self.assertLess(combo.success_rate, 1.0)


class ReportTests(unittest.TestCase):
    def test_sweep_is_sorted_by_success_then_error(self):
        combos = tool.sweep(calibration(), (12.0, 22.0), (1.5,), (0.30,), tool.build_scenarios((225.0,)))
        self.assertEqual([c.kp for c in combos], [22.0, 12.0])
        self.assertGreater(combos[0].success_rate, combos[1].success_rate)

    def test_main_fast_prints_table_and_recommendation(self):
        out = io.StringIO()
        self.assertEqual(tool.main(["--rapido", "--filas", "5"], out), 0)
        text = out.getvalue()
        self.assertIn("| # | kp | kd | velocidad | éxito |", text)
        self.assertIn("Recomendación", text)
        rows = [line for line in text.splitlines() if line.startswith("| ") and not line.startswith("| #")]
        self.assertEqual(len(rows), 5)

    def test_negative_rows_rejected(self):
        with patch("sys.stderr", io.StringIO()):
            self.assertEqual(tool.main(["--filas", "-1"], io.StringIO()), 2)


if __name__ == "__main__":
    unittest.main()
