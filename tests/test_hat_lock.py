"""Pruebas del bloqueo exclusivo de la Robot HAT (hat_lock.py); funcionan en Windows."""

import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from robotica.hat_lock import HatBusyError, acquire_hat_lock, default_lock_path, read_holder


class FakeBackend:
    """Backend inyectable: un 'titular' simulado por ruta."""

    def __init__(self, busy=False):
        self.busy = busy
        self.locked = []
        self.unlocked = []

    def try_lock(self, fd):
        if self.busy:
            return False
        self.locked.append(fd)
        return True

    def unlock(self, fd):
        self.unlocked.append(fd)


class HatLockTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "hat.lock"

    def test_acquire_writes_pid_and_mode(self):
        with acquire_hat_lock("mando", path=self.path):
            self.assertEqual(read_holder(self.path), (os.getpid(), "mando"))

    def test_second_acquire_fails_with_holder_info(self):
        with acquire_hat_lock("mision", path=self.path):
            with self.assertRaises(HatBusyError) as ctx:
                acquire_hat_lock("mando", path=self.path)
        self.assertEqual(ctx.exception.mode, "mision")
        self.assertEqual(ctx.exception.pid, os.getpid())
        self.assertIn("La HAT ya la usa mision (PID %d)" % os.getpid(), str(ctx.exception))

    def test_failed_acquire_does_not_overwrite_holder(self):
        with acquire_hat_lock("mision", path=self.path):
            with self.assertRaises(HatBusyError):
                acquire_hat_lock("busqueda", path=self.path)
            self.assertEqual(read_holder(self.path), (os.getpid(), "mision"))

    def test_release_allows_reacquire(self):
        with acquire_hat_lock("mision", path=self.path):
            pass
        with acquire_hat_lock("busqueda", path=self.path):
            self.assertEqual(read_holder(self.path)[1], "busqueda")

    def test_release_is_idempotent_and_clears_holder(self):
        lock = acquire_hat_lock("mando", path=self.path)
        lock.release()
        lock.release()
        self.assertIsNone(read_holder(self.path))

    def test_released_when_body_raises(self):
        with self.assertRaises(RuntimeError):
            with acquire_hat_lock("mando", path=self.path):
                raise RuntimeError("x")
        with acquire_hat_lock("mision", path=self.path):
            pass

    def test_injected_backend_busy_reports_unknown_holder(self):
        with self.assertRaises(HatBusyError) as ctx:
            acquire_hat_lock("mando", path=self.path, backend=FakeBackend(busy=True))
        self.assertIsNone(ctx.exception.pid)
        self.assertIn("otro proceso", str(ctx.exception))

    def test_injected_backend_is_locked_and_unlocked(self):
        backend = FakeBackend()
        with acquire_hat_lock("mando", path=self.path, backend=backend):
            self.assertEqual(len(backend.locked), 1)
        self.assertEqual(backend.unlocked, backend.locked)

    def test_invalid_mode_rejected(self):
        for bad in ("", "a b", "x" * 40, None, "mo\nde"):
            with self.assertRaises(ValueError):
                acquire_hat_lock(bad, path=self.path)

    def test_missing_directory_is_error_not_silent(self):
        with self.assertRaises(OSError):
            acquire_hat_lock("mando", path=self.path.parent / "no_existe" / "hat.lock")

    def test_read_holder_garbage_or_missing(self):
        self.assertIsNone(read_holder(self.path))
        self.path.write_text("basura\n", encoding="ascii")
        self.assertIsNone(read_holder(self.path))

    def test_default_path_is_under_control_dir(self):
        with mock.patch.dict(os.environ, {"UAX_RUN_DIR": "/tmp/xx"}):
            self.assertEqual(default_lock_path(), Path("/tmp/xx") / "ctl" / "hat.lock")


if __name__ == "__main__":
    unittest.main()
