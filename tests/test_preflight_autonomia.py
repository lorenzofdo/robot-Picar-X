"""Pruebas del preflight H4: no importa SDK ni mueve el robot."""

import tempfile
import unittest
from pathlib import Path

from robotica.preflight_autonomia import PreflightReaders, Verdict, run_preflight


class _PreflightBase(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.model = self.root / "modelo.tflite"
        self.model.write_bytes(b"model")
        self.zones = self.root / "zonas.json"
        self.zones.write_text('{"mapa":{"ancho_cm":100,"alto_cm":100},"zonas":[]}', encoding="utf-8")

    def readers(self, **changes):
        values = dict(
            camera=lambda: (bytes([120, 120, 120]) * 10, 10, 1),
            ultrasonic=lambda: 40.0,
            grayscale=lambda: (500.0, 600.0, 700.0),
            calibration=lambda: True,
            battery=lambda: 7.7,
            disk_free=lambda: 1_000_000_000,
            temperature=lambda: 42.0,
            api_configured=lambda: True,
            app_alive=lambda: True,
        )
        values.update(changes)
        return PreflightReaders(**values)


class PreflightAutonomiaTests(_PreflightBase):
    def test_go_with_all_sources_valid(self) -> None:
        report = run_preflight(self.readers(), model_path=self.model, zones_path=self.zones)
        self.assertEqual(report.verdict, Verdict.GO)
        self.assertTrue(all(item.status == "OK" for item in report.checks))

    def test_no_go_when_ultrasonic_or_model_fails(self) -> None:
        report = run_preflight(self.readers(ultrasonic=lambda: None),
                               model_path=self.root / "missing.tflite", zones_path=self.zones)
        self.assertEqual(report.verdict, Verdict.NO_GO)
        self.assertIn("ultrasonido", {item.name for item in report.checks if item.status == "FALLO"})

    def test_ultrasonic_reports_valid_ratio_and_dispersion(self) -> None:
        values = iter((30.0, 31.0, None, 30.0, 29.0, 30.0, 30.0, 30.0, 30.0, 30.0))
        report = run_preflight(self.readers(ultrasonic=lambda: next(values)),
                               model_path=self.model, zones_path=self.zones)
        check = next(item for item in report.checks if item.name == "ultrasonido")
        self.assertEqual(check.status, "OK")
        self.assertEqual(check.values["validas"], 9)
        self.assertEqual(check.values["dispersión_cm"], 2.0)


class UltrasonidoYBateriaTests(_PreflightBase):
    def run_pf(self, **changes):
        sleeps: list[float] = []
        report = run_preflight(self.readers(**changes), model_path=self.model, zones_path=self.zones,
                               sleep=sleeps.append)
        return report, sleeps

    def check(self, report, name):
        return next(item for item in report.checks if item.name == name)

    def test_pausa_entre_disparos_del_ultrasonido(self) -> None:
        _, sleeps = self.run_pf()
        self.assertGreaterEqual(len(sleeps), 9)
        self.assertTrue(all(value >= 0.06 for value in sleeps))

    def test_hardware_busy_intermitente_se_reintenta(self) -> None:
        calls = iter(range(1000))

        def flaky() -> float:
            if next(calls) % 3 == 0:
                raise RuntimeError("HardwareBusy")
            return 40.0

        report, _ = self.run_pf(ultrasonic=flaky)
        self.assertEqual(self.check(report, "ultrasonido").status, "OK")

    def test_bateria_70_v_ya_no_aprueba(self) -> None:
        report, _ = self.run_pf(battery=lambda: 7.0)
        self.assertEqual(self.check(report, "batería").status, "FALLO")

    def test_bateria_una_lectura_none_no_da_fallo(self) -> None:
        values = iter((None, 7.6, 7.7))
        report, _ = self.run_pf(battery=lambda: next(values))
        self.assertEqual(self.check(report, "batería").status, "OK")

    def test_bateria_sin_lecturas_validas_es_fallo(self) -> None:
        report, _ = self.run_pf(battery=lambda: None)
        self.assertEqual(self.check(report, "batería").status, "FALLO")


if __name__ == "__main__":
    unittest.main()
