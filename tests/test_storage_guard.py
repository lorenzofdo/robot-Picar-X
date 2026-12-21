from datetime import datetime, timedelta, timezone
from pathlib import Path
from tempfile import TemporaryDirectory
import os
import unittest

from robotica.storage_guard import apply_cleanup, plan_cleanup


class StorageGuardTests(unittest.TestCase):
    def test_plan_is_simulated_and_limited_to_allowed_folders(self):
        with TemporaryDirectory() as directory:
            root = Path(directory); old = root / "capturas" / "old.jpg"; old.parent.mkdir(); old.write_bytes(b"x")
            external = root / "outside.txt"; external.write_text("x")
            stamp = (datetime.now(timezone.utc) - timedelta(days=20)).timestamp()
            os.utime(old, (stamp, stamp)); os.utime(external, (stamp, stamp))
            plan = plan_cleanup(root, keep_days=14, now=datetime.now(timezone.utc))
            self.assertEqual(plan.files, (old,)); self.assertTrue(old.exists())
            self.assertEqual(apply_cleanup(plan, root), 1); self.assertFalse(old.exists()); self.assertTrue(external.exists())

    def test_live_data_files_are_never_planned_even_if_old(self):
        with TemporaryDirectory() as directory:
            root = Path(directory); stamp = (datetime.now(timezone.utc) - timedelta(days=90)).timestamp()
            names = ["incidencias.jsonl", "incidencias_app.jsonl", "app_usuarios.json", "app_usuarios.json.bak", "robot_estado.json", "robot_mapa.json"]
            for folder in ("datos", "datos/sub", "capturas/x"):
                (root / folder).mkdir(parents=True, exist_ok=True)
                for name in names:
                    path = root / folder / name; path.write_text("x"); os.utime(path, (stamp, stamp))
            old = root / "datos" / "viejo.log"; old.write_text("x"); os.utime(old, (stamp, stamp))
            plan = plan_cleanup(root, keep_days=14, now=datetime.now(timezone.utc))
            self.assertEqual(plan.files, (old,))

    def test_protected_photo_relative_path_resolves_against_root_not_cwd(self):
        with TemporaryDirectory() as directory, TemporaryDirectory() as other:
            root = Path(directory); (root / "datos").mkdir(); (root / "capturas").mkdir()
            photo = root / "capturas" / "pend.jpg"; photo.write_bytes(b"x")
            stamp = (datetime.now(timezone.utc) - timedelta(days=90)).timestamp(); os.utime(photo, (stamp, stamp))
            (root / "datos" / "incidencias.jsonl").write_text('{"photo": "capturas/pend.jpg", "status": "pendiente"}\n')
            previous = os.getcwd()
            try:
                os.chdir(other)
                plan = plan_cleanup(root, keep_days=14, now=datetime.now(timezone.utc))
            finally:
                os.chdir(previous)
            self.assertNotIn(photo, plan.files)
