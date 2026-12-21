import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest


def module():
    path = Path("tools/reproducir_sesion.py")
    spec = importlib.util.spec_from_file_location("replay_tool", path)
    loaded = importlib.util.module_from_spec(spec); spec.loader.exec_module(loaded)
    return loaded


class ReplayTests(unittest.TestCase):
    def test_writes_last_synthetic_state_without_waiting(self):
        tool = module()
        events = [{"recorded_at": "2026-01-01T00:00:00+00:00", "speed": 0}, {"recorded_at": "2026-01-01T00:00:02+00:00", "speed": 1}]
        with TemporaryDirectory() as directory:
            output = Path(directory) / "estado_sintetico.json"
            self.assertEqual(tool.replay(events, output, 4, sleep=lambda _: None), 2)
            self.assertEqual(json.loads(output.read_text())["speed"], 1)

    def test_refuses_live_state_and_existing_file_without_flag(self):
        tool = module(); events = [{"recorded_at": "2026-01-01T00:00:00+00:00", "speed": 0}]
        with TemporaryDirectory() as directory:
            live = Path(directory) / "robot_estado.json"
            with self.assertRaises(ValueError): tool.replay(events, live, 1, sleep=lambda _: None, overwrite=True)
            self.assertFalse(live.exists())
            existing = Path(directory) / "x.json"; existing.write_text("previo")
            with self.assertRaises(ValueError): tool.replay(events, existing, 1, sleep=lambda _: None)
            self.assertEqual(existing.read_text(), "previo")
            self.assertEqual(tool.replay(events, existing, 1, sleep=lambda _: None, overwrite=True), 1)
