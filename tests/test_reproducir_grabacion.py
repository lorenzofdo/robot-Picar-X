import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
import random
import unittest
from dataclasses import asdict

from robotica.explore import Explorer, ExploreInputs
from robotica.grabador_sesion import SessionRecorder, _plain, read_records
from robotica.obstacle_fusion import ObstacleView


def tool():
    spec = importlib.util.spec_from_file_location("replay_recording", Path("tools/reproducir_grabacion.py"))
    module = importlib.util.module_from_spec(spec); __import__("sys").modules[spec.name] = module; spec.loader.exec_module(module); return module


def _view(distance):
    return ObstacleView(distance, "fresh", None, None, "CLEAR", 1.0, "prueba")


def _inputs(now, distance, **extra):
    return ExploreInputs(now=now, view=_view(distance), residue=None, ack_pending=False, **extra)


class ReplayWithRealExplorerTests(unittest.TestCase):
    def _record_session(self, directory):
        explorer, recorder = Explorer(rng=random.Random(1)), SessionRecorder(Path(directory))
        for index, distance in enumerate((80.0, 60.0, 15.0, 15.0, 90.0)):
            data = _inputs(float(index), distance, position_cm=(index * 5.0, 0.0), arc_free_cm=(40.0, 50.0))
            recorder.record(data, explorer.step(data))

    def test_replays_recorded_cycles_with_zero_differences(self):
        with TemporaryDirectory() as directory:
            self._record_session(directory)
            report = tool().replay(read_records(Path(directory)), Explorer(rng=random.Random(1)))
        self.assertEqual(report["cycles"], 5)
        self.assertEqual(report["differences"], 0)

    def test_reports_difference_when_command_was_altered(self):
        with TemporaryDirectory() as directory:
            self._record_session(directory)
            records = read_records(Path(directory))
        records[0]["command"]["action"] = "OTRA"
        report = tool().replay(records, Explorer(rng=random.Random(1)))
        self.assertEqual(report["differences"], 1)

    def test_rebuild_inputs_restores_nested_tuples(self):
        data = _inputs(1.0, 50.0, position_cm=(1.0, 2.0), arc_free_cm=(3.0, 4.0))
        rebuilt = tool().rebuild_inputs(_plain(data))
        self.assertEqual(asdict(rebuilt), asdict(data))
        self.assertIsInstance(rebuilt.position_cm, tuple)

    def test_cli_with_session_reports_differences_and_exit_code(self):
        import contextlib, io
        with TemporaryDirectory() as directory:
            self._record_session(directory)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                code = tool().main(["--sesion", directory, "--semilla", "1"])
        self.assertEqual(code, 0)
        self.assertIn('"differences": 0', out.getvalue())
