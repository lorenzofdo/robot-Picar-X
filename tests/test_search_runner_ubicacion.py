"""Cableado de la ubicación por proyección: aim al inspector, residue_xy en la memoria y método en la telemetría."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from robotica.doubt_judge import Verdict
from robotica.explore import A_STOP, S_INSPECT, ExploreCommand
from robotica.search_inspect import InspectOutcome
from robotica.search_runner import _projected
from robotica.search_telemetry import SearchTelemetry
from test_search_runner import make_runner


class FakeInspector:
    busy = False
    api_expected = False
    _suppress = None

    def __init__(self) -> None:
        self.starts: list[dict] = []

    def poll(self) -> None:
        return None

    def start(self, frame, pose, **kwargs) -> None:  # noqa: ANN001, ANN003
        self.starts.append(kwargs)


def marked(residue_xy):  # noqa: ANN001, ANN202
    verdict = Verdict(mark=True, category="plastico", keep_moving=True, source="CONJUNTA", api_state="OK",
                      api_text="x", reason="R")
    return InspectOutcome(True, verdict, "INC-1", None, True, False, "", residue_xy)


class LocationWiringTests(unittest.TestCase):
    def test_inspector_recibe_el_apuntado_actual_de_la_camara(self) -> None:
        inspector = FakeInspector()
        runner = make_runner(inspector=inspector)[0]
        runner._last_aim = (12.0, -20.0)  # noqa: SLF001
        cmd = ExploreCommand(A_STOP, 0.0, 0.0, None, S_INSPECT, "x", speech="INSPECCIONANDO")
        runner._after_command(cmd, SimpleNamespace(distance_cm=50.0, cliff=None), (0.0, 0.0, 0.0))  # noqa: SLF001
        self.assertEqual(inspector.starts[0]["aim"], (12.0, -20.0))

    def test_sin_apuntado_conocido_aim_es_none(self) -> None:
        inspector = FakeInspector()
        runner = make_runner(inspector=inspector)[0]
        cmd = ExploreCommand(A_STOP, 0.0, 0.0, None, S_INSPECT, "x", speech="INSPECCIONANDO")
        runner._after_command(cmd, SimpleNamespace(distance_cm=50.0, cliff=None), (0.0, 0.0, 0.0))  # noqa: SLF001
        self.assertIsNone(inspector.starts[0]["aim"])

    def test_residue_xy_sustituye_a_la_pose_proyectada(self) -> None:
        runner = make_runner()[0]
        runner._handle_outcome(marked((200.0, 50.0)), (10.0, 20.0, 0.0))  # noqa: SLF001
        self.assertEqual(runner._incident_xy[-1], (200.0, 50.0))  # noqa: SLF001
        self.assertEqual(runner._known[-1], (200.0, 50.0))  # noqa: SLF001

    def test_sin_residue_xy_se_conserva_el_comportamiento_anterior(self) -> None:
        runner = make_runner()[0]
        runner._handle_outcome(marked(None), (10.0, 20.0, 0.0))  # noqa: SLF001
        self.assertEqual(runner._incident_xy[-1], _projected((10.0, 20.0, 0.0)))  # noqa: SLF001
        self.assertEqual(runner._known[-1], (10.0, 20.0))  # noqa: SLF001

    def test_telemetria_anota_el_metodo_y_el_analizador_lo_cuenta(self) -> None:
        import importlib.util

        base = Path(tempfile.mkdtemp())
        runner = make_runner()[0]
        runner._h.telemetry = SearchTelemetry(base / "b.jsonl")  # noqa: SLF001
        runner._handle_outcome(marked((200.0, 50.0)), (0.0, 0.0, 0.0))  # noqa: SLF001
        runner._handle_outcome(marked(None), (0.0, 0.0, 0.0))  # noqa: SLF001
        runner._h.telemetry.close("X")  # noqa: SLF001
        rows = [json.loads(x) for x in (base / "b.jsonl").read_text(encoding="utf-8").splitlines()]
        self.assertEqual([r["metodo"] for r in rows if r.get("event") == "incidencia"], ["proyeccion", "pose_robot"])
        spec = importlib.util.spec_from_file_location("b3", Path("tools/analizar_banco.py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        report = mod.analyse(mod.load_events(base / "b.jsonl"))
        self.assertEqual(report["incidencias_por_metodo"], {"proyeccion": 1, "pose_robot": 1})
        self.assertNotIn("action", report["criticos_faltantes"])


if __name__ == "__main__":
    unittest.main()
