"""Pruebas del flujo H2 que encadena lectura y pulso protegido sin HAT real."""

from __future__ import annotations

import io
import json
import unittest

from robotica import h2_demo_cli


BASE = [
    "--ultrasonido", "D2:D3",
    "--gris-izquierdo", "A0",
    "--gris-central", "A1",
    "--gris-derecho", "A2",
    "--cableado-verificado",
    "--umbral-obstaculo-cm", "25",
]


class H2DemoCliTests(unittest.TestCase):
    def run_main(self, argv, *, probe_code=0, probe_document=None, motion_code=0, motion_document=None):
        calls: list[tuple[str, list[str]]] = []
        out = io.StringIO()

        def probe_runner(args, stdout):
            calls.append(("probe", list(args)))
            print(json.dumps(probe_document or {"all_requested_valid": probe_code == 0}), file=stdout)
            return probe_code

        def motion_runner(args, stdout):
            calls.append(("motion", list(args)))
            print(json.dumps(motion_document or {"outcome": "COMPLETED"}), file=stdout)
            return motion_code

        code = h2_demo_cli.main(argv, probe_runner=probe_runner, motion_runner=motion_runner, stdout=out)
        return code, json.loads(out.getvalue()), calls

    def test_unverified_cableado_blocks_before_any_reader_or_motion(self):
        code, document, calls = self.run_main([
            "--ultrasonido", "D2:D3", "--umbral-obstaculo-cm", "25",
        ])

        self.assertEqual(code, 2)
        self.assertEqual(document, {"outcome": "ERROR", "reason": "CABLEADO_UNVERIFIED"})
        self.assertEqual(calls, [])

    def test_physical_mode_needs_confirmations_before_probe(self):
        code, document, calls = self.run_main([*BASE, "--pulso-fisico"])

        self.assertEqual(code, 2)
        self.assertEqual(document, {"outcome": "ERROR", "reason": "PHYSICAL_CONFIRMATION_REQUIRED"})
        self.assertEqual(calls, [])

    def test_invalid_sensor_probe_blocks_motion(self):
        code, document, calls = self.run_main(
            BASE,
            probe_code=1,
            probe_document={"all_requested_valid": False, "readings": []},
        )

        self.assertEqual(code, 1)
        self.assertEqual(document["outcome"], "SENSOR_BLOCKED")
        self.assertEqual(document["sensor_probe"]["all_requested_valid"], False)
        self.assertEqual(calls, [("probe", [*BASE[:-2], "--muestras", "3", "--intervalo", "0.2", "--json"])])

    def test_read_only_flow_reruns_ultrasonic_guard_without_physical_pulse(self):
        code, document, calls = self.run_main(BASE)

        self.assertEqual(code, 0)
        self.assertEqual(document["outcome"], "COMPLETED")
        self.assertFalse(document["physical_pulse_requested"])
        self.assertEqual([name for name, _ in calls], ["probe", "motion"])
        self.assertNotIn("--pulso-fisico", calls[1][1])
        self.assertIn("--enlace-local-confirmado", calls[1][1])

    def test_physical_flow_forwards_only_explicit_confirmations_after_valid_probe(self):
        code, document, calls = self.run_main([
            *BASE,
            "--pulso-fisico", "--entiendo-limites-d5", "--enlace-local-confirmado",
        ])

        self.assertEqual(code, 0)
        self.assertEqual(document["outcome"], "COMPLETED")
        self.assertTrue(document["physical_pulse_requested"])
        self.assertEqual([name for name, _ in calls], ["probe", "motion"])
        self.assertIn("--pulso-fisico", calls[1][1])
        self.assertIn("--entiendo-limites-d5", calls[1][1])
        self.assertIn("--enlace-local-confirmado", calls[1][1])

    def test_unexpected_runner_output_is_an_error_without_fallback_motion(self):
        code, document, calls = self.run_main(BASE, probe_document={"not": "a complete document"})

        self.assertEqual(code, 2)
        self.assertEqual(document["outcome"], "ERROR")
        self.assertEqual(document["reason"], "PROBE_OUTPUT_INVALID")
        self.assertEqual([name for name, _ in calls], ["probe"])


if __name__ == "__main__":
    unittest.main()
