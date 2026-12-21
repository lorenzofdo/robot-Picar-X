"""G6b: la telemetría de la misión en modo línea trae los grises para tools/analizar_linea.py."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import analizar_linea  # noqa: E402
from robotica.autonomy import DriveCommand, MotionState  # noqa: E402
from robotica.line_probe import LineProbeSession  # noqa: E402
from robotica.mission_trace import line_sample, line_snapshot_fields  # noqa: E402
from test_line_follow import make_calibration  # noqa: E402
from test_mission_report import _build_runner, _FakeWorld  # noqa: E402


class _FakePolicy:
    def step(self, distance, elapsed, gray=None):
        return DriveCommand(0.2, 0.0, MotionState.CRUISE, "LINE_FOLLOWING")


class LineSampleTests(unittest.TestCase):
    def test_sample_keeps_gray_state_and_reason(self):
        command = DriveCommand(0.0, 0.0, MotionState.HOLD, "OBSTACLE")
        sample = line_sample((1.0, 2, None), command)
        self.assertEqual(sample, {"gray": [1.0, 2.0, None], "state": "HOLD", "reason": "OBSTACLE"})

    def test_bad_gray_becomes_none_values(self):
        sample = line_sample("abc", DriveCommand(0.0, 0.0, MotionState.HOLD, "X"))
        self.assertEqual(sample["gray"], [None, None, None])
        self.assertEqual(line_sample((float("nan"), True, 3), DriveCommand(0.0, 0.0, MotionState.HOLD, "X"))["gray"],
                         [None, None, 3.0])

    def test_no_sample_adds_nothing(self):
        self.assertEqual(line_snapshot_fields(None), {})


class SnapshotLineTests(unittest.TestCase):
    def test_snapshot_has_linea_and_analyzer_reads_it(self):
        world = _FakeWorld()
        runner = _build_runner(world, photos=[], classify_fn=None)
        runner._hooks.read_grayscale = lambda: (600.0, 100.0, 600.0)
        runner._policy_factory = _FakePolicy
        self.assertNotIn("linea", runner.snapshot())
        world.script.append((0.2, lambda: world.bus.submit_start("t1")))
        world.exit_at = 1.0
        runner.run()
        snap = runner.snapshot()
        self.assertEqual(snap["linea"]["gray"], [600.0, 100.0, 600.0])
        self.assertEqual(snap["linea"]["reason"], "LINE_FOLLOWING")
        self.assertEqual(snap["gray"], [600.0, 100.0, 600.0])
        raw = json.loads(json.dumps({**snap, "elapsed_s": 1.5}))
        record = analizar_linea._normalize(raw, LineProbeSession(make_calibration()))
        self.assertIsNotNone(record)
        self.assertEqual(record["gray"], [600.0, 100.0, 600.0])


if __name__ == "__main__":
    unittest.main()
