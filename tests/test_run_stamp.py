"""Sello de ejecución (H3-07): SHA de git, árbol modificado y hash de la configuración efectiva."""

from __future__ import annotations

import argparse
import hashlib
import json
import unittest
from pathlib import Path

from robotica import run_stamp

SHA = "a" * 40


def fake_git(*, sha=SHA, status="", rev_rc=0, status_rc=0, raises=None):
    calls = []

    def run(args):
        calls.append(list(args))
        if raises is not None:
            raise raises
        if args[:1] == ["rev-parse"]:
            return rev_rc, sha + "\n"
        return status_rc, status

    run.calls = calls
    return run


class GitStateTests(unittest.TestCase):
    def test_clean_tree(self):
        git = fake_git()
        state = run_stamp.read_git_state(git)
        self.assertEqual((state["sha"], state["arbol"], state["archivos_modificados"]), (SHA, "LIMPIO", []))
        self.assertEqual(git.calls, [["rev-parse", "HEAD"], ["status", "--porcelain"]])

    def test_modified_tree_lists_files(self):
        status = " M src/robotica/autonomy.py\n?? notas.txt\nR  viejo.py -> nuevo.py\n"
        state = run_stamp.read_git_state(fake_git(status=status))
        self.assertEqual(state["arbol"], "MODIFICADO")
        self.assertEqual(state["archivos_modificados"], ["src/robotica/autonomy.py", "notas.txt", "nuevo.py"])
        self.assertEqual(state["archivos_total"], 3)

    def test_file_list_is_bounded(self):
        status = "".join(f" M f{i}.py\n" for i in range(50))
        state = run_stamp.read_git_state(fake_git(status=status))
        self.assertEqual(len(state["archivos_modificados"]), run_stamp.MAX_LISTED_FILES)
        self.assertEqual(state["archivos_total"], 50)

    def test_unknown_when_git_missing_or_failing(self):
        for git in (fake_git(raises=FileNotFoundError("git")), fake_git(rev_rc=128),
                    fake_git(raises=TimeoutError())):
            with self.subTest():
                state = run_stamp.read_git_state(git)
                self.assertEqual((state["sha"], state["arbol"]), ("desconocido", "DESCONOCIDO"))

    def test_invalid_sha_output_is_unknown(self):
        state = run_stamp.read_git_state(fake_git(sha="no-es-un-sha; rm -rf"))
        self.assertEqual(state["sha"], "desconocido")

    def test_status_failure_keeps_sha_but_unknown_tree(self):
        state = run_stamp.read_git_state(fake_git(status_rc=1))
        self.assertEqual((state["sha"], state["arbol"]), (SHA, "DESCONOCIDO"))


class ConfigHashTests(unittest.TestCase):
    def _args(self, **extra):
        values = {"velocidad": 0.6, "rondas": 1, "fotos_dir": Path("capturas/mision"), "modo": "esperar"}
        values.update(extra)
        return argparse.Namespace(**values)

    def test_hash_is_stable_and_sensitive(self):
        first = run_stamp.config_sha256(run_stamp.effective_config(self._args()))
        again = run_stamp.config_sha256(run_stamp.effective_config(self._args()))
        other = run_stamp.config_sha256(run_stamp.effective_config(self._args(velocidad=0.7)))
        self.assertEqual(first, again)
        self.assertNotEqual(first, other)
        self.assertEqual(len(first), 64)

    def test_hash_matches_canonical_json(self):
        config = run_stamp.effective_config(self._args())
        raw = json.dumps(config, sort_keys=True, ensure_ascii=False, separators=(",", ":")).encode()
        self.assertEqual(run_stamp.config_sha256(config), hashlib.sha256(raw).hexdigest())

    def test_secrets_are_excluded(self):
        config = run_stamp.effective_config(self._args(token="s3cr3to", api_key="k", panel_clave="c",
                                                       password="p", SECRET_x="z"))
        self.assertEqual(sorted(config), ["fotos_dir", "modo", "rondas", "velocidad"])
        self.assertNotIn("s3cr3to", json.dumps(config))

    def test_paths_become_text_and_extra_is_merged(self):
        config = run_stamp.effective_config(self._args(), extra={"stop_cm": 55.0})
        self.assertEqual(config["fotos_dir"], str(Path("capturas/mision")))
        self.assertEqual(config["stop_cm"], 55.0)


class BuildStampTests(unittest.TestCase):
    def _args(self):
        return argparse.Namespace(velocidad=0.6, rondas=2)

    def test_stamp_fields(self):
        stamp = run_stamp.build_stamp(self._args(), speed=0.6, git=fake_git(status=" M a.py\n"),
                                      api_forced_failure="timeout")
        self.assertEqual(stamp["sha"], SHA)
        self.assertEqual(stamp["arbol"], "MODIFICADO")
        self.assertEqual(stamp["archivos_modificados"], ["a.py"])
        self.assertEqual(stamp["velocidad"], 0.6)
        self.assertEqual(stamp["api_fallo_forzado"], "timeout")
        self.assertEqual(len(stamp["config_sha256"]), 64)
        self.assertTrue(run_stamp.is_modified(stamp))

    def test_clean_stamp_is_not_modified(self):
        stamp = run_stamp.build_stamp(self._args(), speed=0.3, git=fake_git())
        self.assertFalse(run_stamp.is_modified(stamp))
        self.assertIsNone(stamp["api_fallo_forzado"])

    def test_stamp_lines_warn_when_modified(self):
        stamp = run_stamp.build_stamp(self._args(), speed=0.6, git=fake_git(status=" M a.py\n"))
        text = "\n".join(run_stamp.stamp_lines(stamp))
        self.assertIn(SHA, text)
        self.assertIn("MODIFICADO", text)
        self.assertIn("a.py", text)
        self.assertIn(stamp["config_sha256"], text)
        self.assertIn("0.6", text)

    def test_stamp_lines_unknown_git(self):
        stamp = run_stamp.build_stamp(self._args(), speed=0.3, git=fake_git(raises=FileNotFoundError()))
        text = "\n".join(run_stamp.stamp_lines(stamp))
        self.assertIn("desconocido", text)

    def test_public_stamp_is_json_safe_and_has_no_secret(self):
        args = argparse.Namespace(velocidad=0.3, token="s3cr3to")
        stamp = run_stamp.build_stamp(args, speed=0.3, git=fake_git())
        self.assertNotIn("s3cr3to", json.dumps(stamp))

    def test_default_runner_never_raises_without_git(self):
        # Directorio sin repositorio: devuelve desconocido sin lanzar.
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            state = run_stamp.read_git_state(run_stamp.make_git_runner(Path(folder), timeout_s=5.0))
        self.assertIn(state["arbol"], ("DESCONOCIDO", "LIMPIO", "MODIFICADO"))


if __name__ == "__main__":
    unittest.main()


class EffectiveSettingsTests(unittest.TestCase):
    def test_settings_go_into_the_stamp_and_the_log_without_secrets(self):
        settings = {"kp_deg": 40.0, "kd_deg_s": 2.0, "cruise_speed": 0.3, "stop_cm": 25.0,
                    "api_key": "SECRETO", "camara": {"tilt_deg": -30.0, "token": "SECRETO"}}
        stamp = run_stamp.build_stamp(argparse.Namespace(), speed=0.3, git=fake_git(), settings=settings)
        self.assertEqual(stamp["ajustes"]["kp_deg"], 40.0)
        self.assertEqual(stamp["ajustes"]["camara"], {"tilt_deg": -30.0})
        self.assertNotIn("SECRETO", json.dumps(stamp))
        text = "\n".join(run_stamp.stamp_lines(stamp))
        self.assertIn("kp_deg=40.0", text)
        self.assertIn("stop_cm=25.0", text)
        self.assertNotIn("SECRETO", text)

    def test_stamp_without_settings_keeps_old_shape(self):
        stamp = run_stamp.build_stamp(argparse.Namespace(), speed=0.3, git=fake_git())
        self.assertNotIn("ajustes", stamp)
        self.assertEqual(len(run_stamp.stamp_lines(stamp)), 2)
