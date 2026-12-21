"""Tokens de la app de incidencias."""

import contextlib
import io
import json
import os
import stat
import tempfile
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path

from robotica.app_users import AppUsers, hash_token, main


class AppUsersTests(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.path = Path(self._dir.name) / "datos" / "app_usuarios.json"
        self.users = AppUsers(self.path)

    def tearDown(self):
        self._dir.cleanup()

    def test_create_resolve_and_only_hash_is_stored(self):
        token = self.users.create("R1")
        self.assertEqual(self.users.resolve(token), "R1")
        self.assertNotIn(token, self.path.read_text(encoding="utf-8"))
        self.assertEqual(len(json.loads(self.path.read_text(encoding="utf-8"))["R1"]), 64)

    def test_wrong_empty_and_non_string_tokens_resolve_to_none(self):
        self.users.create("R1")
        for bad in ("nope", "", None, 5, "x" * 1000):
            self.assertIsNone(self.users.resolve(bad))

    def test_tokens_are_distinct_per_user_and_rotation_invalidates_old(self):
        first, other = self.users.create("R1"), self.users.create("R2")
        self.assertEqual(self.users.resolve(other), "R2")
        rotated = self.users.create("R1")
        self.assertIsNone(self.users.resolve(first))
        self.assertEqual(self.users.resolve(rotated), "R1")

    def test_delete_and_list(self):
        token = self.users.create("OPERADOR")
        self.users.create("R1")
        self.assertEqual(self.users.list_users(), ("OPERADOR", "R1"))
        self.assertTrue(self.users.delete("OPERADOR"))
        self.assertFalse(self.users.delete("OPERADOR"))
        self.assertIsNone(self.users.resolve(token))

    def test_invalid_user_names_rejected(self):
        for bad in ("", "a b", "../x", "x" * 33, None):
            with self.assertRaises(ValueError):
                self.users.create(bad)

    def test_corrupt_file_resolves_none_and_create_fails(self):
        self.path.parent.mkdir(parents=True)
        self.path.write_text("{roto", encoding="utf-8")
        self.assertIsNone(self.users.resolve("x"))
        with self.assertRaises(ValueError):
            self.users.create("R1")

    @unittest.skipIf(os.name == "nt", "permisos POSIX")
    def test_file_is_private(self):
        self.users.create("R1")
        self.assertEqual(stat.S_IMODE(self.path.stat().st_mode), 0o600)

    # --- caducidad opcional ---

    def test_token_with_days_expires_and_is_stored_next_to_hash(self):
        now = datetime(2026, 12, 1, 10, 0, tzinfo=timezone.utc)
        token = self.users.create("R1", days=2, now=now)
        stored = json.loads(self.path.read_text(encoding="utf-8"))["R1"]
        self.assertEqual(len(stored["hash"]), 64)
        self.assertEqual(datetime.fromisoformat(stored["expires"]), now + timedelta(days=2))
        self.assertEqual(self.users.resolve(token, now=now + timedelta(days=1)), "R1")
        self.assertIsNone(self.users.resolve(token, now=now + timedelta(days=2, seconds=1)))

    def test_token_without_days_never_expires_and_old_file_format_works(self):
        token = self.users.create("R1")
        self.assertIsInstance(json.loads(self.path.read_text(encoding="utf-8"))["R1"], str)
        self.assertEqual(self.users.resolve(token, now=datetime(2999, 1, 1, tzinfo=timezone.utc)), "R1")
        legacy = AppUsers(Path(self._dir.name) / "viejo.json")
        legacy.path.write_text(json.dumps({"R2": hash_token("abc")}), encoding="utf-8")
        self.assertEqual(legacy.resolve("abc"), "R2")

    def test_invalid_days_rejected(self):
        for bad in (0, -1, 4000, 1.5, "7", True):
            with self.assertRaises(ValueError):
                self.users.create("R1", days=bad)

    def test_malformed_expiry_in_file_is_a_format_error(self):
        self.path.parent.mkdir(parents=True)
        self.path.write_text(json.dumps({"R1": {"hash": "a" * 64, "expires": "ayer"}}), encoding="utf-8")
        self.assertIsNone(self.users.resolve("x"))

    def test_rotation_replaces_expiry(self):
        self.users.create("R1", days=1)
        token = self.users.create("R1")
        self.assertEqual(self.users.resolve(token, now=datetime(2999, 1, 1, tzinfo=timezone.utc)), "R1")

    def test_cache_sees_changes_from_other_process_and_own_writes(self):
        token = self.users.create("R1")
        self.assertEqual(self.users.resolve(token), "R1")
        other = AppUsers(self.path)
        other.delete("R1")
        self.assertIsNone(self.users.resolve(token))
        again = self.users.create("R1")
        self.assertEqual(self.users.resolve(again), "R1")

    def test_user_pattern_rejects_trailing_newline(self):
        with self.assertRaises(ValueError):
            self.users.create("R1" + chr(10))

    def test_cli_days_and_help_documents_rotation(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(main(["--archivo", str(self.path), "nuevo", "--usuario", "R1", "--dias", "3"]), 0)
        self.assertIn("expires", self.path.read_text(encoding="utf-8"))
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(main(["--archivo", str(self.path), "nuevo", "--usuario", "R1", "--dias", "0"]), 2)
        help_out = io.StringIO()
        with contextlib.redirect_stdout(help_out), self.assertRaises(SystemExit):
            main(["--archivo", str(self.path), "nuevo", "--help"])
        self.assertIn("rota", help_out.getvalue().lower())
        self.assertIn("--dias", help_out.getvalue())

    def test_cli_prints_token_once(self):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            self.assertEqual(main(["--archivo", str(self.path), "nuevo", "--usuario", "R1"]), 0)
        token = out.getvalue().strip().rsplit(": ", 1)[1]
        self.assertEqual(self.users.resolve(token), "R1")
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            main(["--archivo", str(self.path), "lista"])
        self.assertNotIn(token, out.getvalue())
        self.assertIn("R1", out.getvalue())
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(main(["--archivo", str(self.path), "borrar", "--usuario", "R9"]), 1)
            self.assertEqual(main(["--archivo", str(self.path), "nuevo", "--usuario", "a b"]), 2)


if __name__ == "__main__":
    unittest.main()
