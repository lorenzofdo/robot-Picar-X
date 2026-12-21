"""Inspector del mando: enfriamiento entre llamadas a la API y tope de fotos guardadas."""

import os
import tempfile
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

from robotica.teleop_inspect import Inspector

JPEG = b"\xff\xd8fake\xff\xd9"
START = datetime(2026, 12, 2, 10, 0, 0, tzinfo=timezone.utc)


class Clock:
    def __init__(self) -> None:
        self.seconds = 0.0

    def mono(self) -> float:
        return self.seconds

    def wall(self) -> datetime:
        return START + timedelta(seconds=self.seconds)


class InspectorHardeningTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.out = Path(self._tmp.name) / "mando"
        self.clock = Clock()
        self.sent: list = []

    def make(self, **kwargs) -> Inspector:
        def build(path, **kw):
            return SimpleNamespace(ok=True, reason="", request=SimpleNamespace(path=path, **kw))

        def send(request, cfg):
            self.sent.append(request)
            report = SimpleNamespace(observacion="o", riesgo="BAJO", recomendacion="r")
            return SimpleNamespace(state="AVAILABLE", reason="OK", report=report)

        cfg = SimpleNamespace(provider="p", model="m", api_key="k")
        return Inspector(lambda: (1, JPEG), read_distance=lambda: 40.0, out_dir=self.out,
                         classify=lambda p: None, load_config=lambda: cfg, build_request=build, send=send,
                         clock=self.clock.wall, monotonic=self.clock.mono, run_inline=True, **kwargs)

    def test_api_inspections_have_a_cooldown(self) -> None:
        inspector = self.make()
        self.assertEqual(inspector.start(True), (True, "EN_CURSO"))
        self.clock.seconds = 5.0
        self.assertEqual(inspector.start(True), (False, "ENFRIAMIENTO"))
        self.assertEqual(len(self.sent), 1)
        self.clock.seconds = 10.5
        self.assertEqual(inspector.start(True), (True, "EN_CURSO"))
        self.assertEqual(len(self.sent), 2)

    def test_local_only_inspections_are_not_throttled(self) -> None:
        inspector = self.make()
        inspector.start(True)
        self.clock.seconds = 1.0
        self.assertEqual(inspector.start(False), (True, "EN_CURSO"))

    def test_rejected_by_cooldown_does_not_save_a_photo_or_change_state(self) -> None:
        inspector = self.make()
        inspector.start(True)
        before = inspector.state()
        self.clock.seconds = 1.0
        inspector.start(True)
        self.assertEqual(inspector.state(), before)
        self.assertEqual(len(list(self.out.glob("*.jpg"))), 1)

    def test_oldest_photos_are_deleted_over_the_cap(self) -> None:
        inspector = self.make(max_photos=3)
        for n in range(6):
            self.clock.seconds = float(n)
            inspector.start(False)
        names = sorted(p.name for p in self.out.glob("*.jpg"))
        self.assertEqual(len(names), 3)
        stamps = [(START + timedelta(seconds=n)).astimezone().strftime("%Y%m%d-%H%M%S") + ".jpg" for n in (3, 4, 5)]
        self.assertEqual(names, stamps)
        self.assertTrue(inspector.photo_path().exists())

    def test_cap_only_touches_jpg_files(self) -> None:
        self.out.mkdir(parents=True)
        (self.out / "notas.txt").write_text("x")
        os.utime(self.out / "notas.txt", (1, 1))
        inspector = self.make(max_photos=1)
        for n in range(3):
            self.clock.seconds = float(n)
            inspector.start(False)
        self.assertEqual(len(list(self.out.glob("*.jpg"))), 1)
        self.assertTrue((self.out / "notas.txt").exists())


if __name__ == "__main__":
    unittest.main()
