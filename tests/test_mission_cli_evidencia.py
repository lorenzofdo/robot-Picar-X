"""mission_cli: fallos de evidencia en la última línea JSON y aviso de LAN del panel."""

from __future__ import annotations

import io
import json
import tempfile
import unittest
from contextlib import redirect_stderr
from unittest.mock import patch

from robotica import mission_cli
import test_mission_cli as base


def setUpModule():
    base.setUpModule()


def tearDownModule():
    base.tearDownModule()


def _vote(reason, kind="capture_failed"):
    return {"index": 0, "kind": kind, "reason": reason, "ok": False}


class EvidenceFailuresTests(unittest.TestCase):
    def test_lista_vacia_sin_fallos(self):
        class R:
            def round_records(self):
                return [{"round": 1, "votes": [_vote("INCIDENCIA", "residue")], "incident_logged": True}]

        self.assertEqual(mission_cli._evidence_failures(R(), report_failed=False), [])

    def test_detecta_fotos_incidencia_e_informe(self):
        class R:
            def round_records(self):
                return [
                    {"round": 1, "votes": [_vote("CAPTURE_ERROR:OSError: x"), _vote("CAPTURE_ERROR:busy")],
                     "incident_logged": None},
                    {"round": 2, "votes": [_vote("CAPTURE_ERROR:x"), _vote("INCIDENCIA", "residue")],
                     "incident_logged": False},
                ]

        fallos = mission_cli._evidence_failures(R(), report_failed=True)
        self.assertEqual(fallos, ["R1: todas las fotos CAPTURE_ERROR (2)", "R2: incidencia no anotada",
                                  "informe de misión no generado"])

    def test_runner_roto_no_lanza(self):
        class R:
            def round_records(self):
                raise RuntimeError("roto")

        self.assertEqual(mission_cli._evidence_failures(R(), report_failed=False),
                         ["registro de rondas ilegible (RuntimeError)"])
        self.assertEqual(mission_cli._evidence_failures(object(), report_failed=False), [])


class MainTests(unittest.TestCase):
    def run_cli(self, extra, *, report_path=None, outcome="ROUTE_COMPLETED"):
        class FakeRunner:
            rounds_started = 1
            rounds_reported = 0

            def __init__(self, **kwargs):
                pass

            def confirm_next_round(self):
                return False

            def run(self):
                return outcome

            def round_records(self):
                return [{"round": 1, "votes": [_vote("CAPTURE_ERROR:busy")], "incident_logged": False}]

        class KeyboardStopSource:
            pass

        class FakePanel:
            address = ("0.0.0.0", 1)

            def start(self):
                pass

            def stop(self):
                pass

        err = io.StringIO()
        with tempfile.TemporaryDirectory() as tmp, redirect_stderr(err), \
                patch.object(mission_cli, "_build_hooks", return_value=(object(), lambda: None)), \
                patch.object(mission_cli, "MissionRunner", FakeRunner), \
                patch.object(mission_cli, "start_stop_sources", return_value=[KeyboardStopSource()]), \
                patch.object(mission_cli, "_write_mission_report", return_value=report_path), \
                patch("robotica.web_panel.build_panel", return_value=FakePanel()):
            code, out = base.run_main([*base.CONFIRMED, "--telemetria-dir", tmp, *extra])
        return code, out, err.getvalue()

    def test_ultima_linea_lleva_evidencia_fallos_sin_cambiar_codigo(self):
        code, out, _ = self.run_cli([])
        last = json.loads(out.strip().splitlines()[-1])
        self.assertEqual(code, 0)
        self.assertEqual(last["outcome"], "ROUTE_COMPLETED")
        self.assertEqual(last["evidencia_fallos"], ["R1: todas las fotos CAPTURE_ERROR (1)",
                                                    "R1: incidencia no anotada",
                                                    "informe de misión no generado"])

    def test_codigo_de_fallo_se_conserva(self):
        code, out, _ = self.run_cli([], outcome="STOP_FAILED")
        self.assertEqual(code, 1)
        self.assertEqual(json.loads(out.strip().splitlines()[-1])["outcome"], "STOP_FAILED")

    def test_panel_en_lan_avisa(self):
        _, _, err = self.run_cli([])
        self.assertIn("accesible desde la red", err)

    def test_panel_local_no_avisa(self):
        _, _, err = self.run_cli(["--panel-host", "127.0.0.1"])
        self.assertNotIn("accesible desde la red", err)

    def test_panel_host_por_defecto_sigue_siendo_lan(self):
        self.assertEqual(mission_cli._parser().parse_args([]).panel_host, "0.0.0.0")


if __name__ == "__main__":
    unittest.main()
