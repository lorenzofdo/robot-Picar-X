"""Pruebas de bench_stop_tests.sh con PINCTRL falso (solo POSIX). B3 no debe existir."""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "bench_stop_tests.sh"
POSIX = os.name == "posix" and shutil.which("sh") is not None

FAKE = """#!/bin/sh
echo "pinctrl $*" >> "$FAKE_CALLS"
[ "$*" != "${FAKE_PINCTRL_FAIL:-}" ] || exit 1
exit 0
"""
FAKE_SHELL = """
kill() {
    printf 'kill %s\\n' "$*" >> "$FAKE_CALLS"
    return "${FAKE_KILL_RC:-0}"
}
. "$BENCH_SCRIPT"
"""


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class BenchStopTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="bench ")
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.calls = self.dir / "calls.txt"
        fake = self.dir / "pinctrl"
        fake.write_text(FAKE)
        fake.chmod(0o755)
        self.env = dict(os.environ, PINCTRL=str(fake), FAKE_CALLS=str(self.calls),
                        BENCH_LOG_DIR=str(self.dir), BENCH_SCRIPT=str(SCRIPT))

    def run_script(self, args, stdin=""):
        return subprocess.run(["sh", "-c", FAKE_SHELL, "bench", *args], input=stdin, text=True,
                              capture_output=True, env=self.env, timeout=30)

    def pin_calls(self):
        return self.calls.read_text().splitlines() if self.calls.exists() else []

    def run_bank(self, b1, *b2):
        lines = ["Ana", "notas", "SI", "SI", "SI", *b1, *b2]
        return self.run_script(["--repeticiones", "1"], "\n".join(lines) + "\n")

    def test_b3_rechazado_sin_tocar_pines(self):
        for args in (["B3"], ["b3"], ["--ensayo", "B3"], ["--b3"]):
            r = self.run_script(args)
            self.assertNotEqual(r.returncode, 0, args)
            self.assertIn("B3 suprimido tras el incidente del 30-nov; no se ejecuta", r.stderr)
        self.assertEqual(self.pin_calls(), [])

    def test_script_no_contiene_reset_mantenido(self):
        text = SCRIPT.read_text(encoding="utf-8")
        self.assertNotIn("b3()", text)
        self.assertNotIn("\nb3\n", text)

    def test_repeticiones_invalidas(self):
        for bad in ("0", "x", "-1", ""):
            self.assertEqual(self.run_script(["--repeticiones", bad]).returncode, 2, bad)

    def test_b2_pulso_dl_seguido_de_dh_y_log_por_repeticion(self):
        lines = ["Ana", "notas"] + ["SI"] * 3 + [""]          # nombre, notas, 3 confirmaciones, sin B1
        for _ in range(2):
            lines += ["SI", "", "x", "S", "N", "obs"]           # basura en S/N: se repite
        r = self.run_script(["--repeticiones", "2"], "\n".join(lines) + "\n")
        self.assertNotEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn("INCOMPLETO", r.stdout)
        sets = [c for c in self.pin_calls() if c.startswith("pinctrl set")]
        self.assertEqual(sets, ["pinctrl set 5 op dl", "pinctrl set 5 op dh"] * 2)
        log = next(self.dir.glob("bench_stop_*.txt")).read_text()
        self.assertIn("B2 rep 1 hora=", log)
        self.assertIn("B2 rep 2 hora=", log)
        self.assertEqual(log.count("paro=S movio_60s=N"), 2)

    def test_b1_y_b2_completos_pasan(self):
        r = self.run_bank(["1234", "SI", "", "no, 0,2 s", "obs"], "SI", "", "S", "N", "obs")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn("PASA", r.stdout)

    def test_b1_fallo_de_senal_aborta_sin_pulso(self):
        self.env["FAKE_KILL_RC"] = "1"
        r = self.run_bank(["1234", "SI", ""])
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("FALLA B1", r.stdout)
        self.assertNotIn("pinctrl set 5 op dl", self.pin_calls())

    def test_b1_pid_cero_no_envia_senal(self):
        r = self.run_bank(["0"], "SI", "", "S", "N", "obs")
        self.assertNotEqual(r.returncode, 0)
        self.assertFalse(any(c.startswith("kill ") for c in self.pin_calls()))

    def test_b2_falla_si_no_para_o_si_vuelve_a_moverse(self):
        for paro, movio in (("N", "N"), ("S", "S")):
            with self.subTest(paro=paro, movio=movio):
                r = self.run_bank(["1234", "SI", "", "no", "obs"], "SI", "", paro, movio, "obs")
                self.assertNotEqual(r.returncode, 0)
                self.assertIn("FALLA B2", r.stdout)

    def test_b2_fallo_pinctrl_intenta_dejar_alto_y_no_certifica_el_pulso(self):
        for command in ("set 5 op dl", "set 5 op dh"):
            with self.subTest(command=command):
                self.calls.write_text("")
                self.env["FAKE_PINCTRL_FAIL"] = command
                r = self.run_bank(["1234", "SI", "", "no", "obs"], "SI", "", "S", "N", "obs")
                self.assertNotEqual(r.returncode, 0)
                self.assertIn("FALLA B2", r.stdout)
                self.assertEqual([x for x in self.pin_calls() if "set " in x],
                                 ["pinctrl set 5 op dl", "pinctrl set 5 op dh"])

    def test_fallo_al_leer_gpio_aborta_antes_del_ensayo(self):
        self.env["FAKE_PINCTRL_FAIL"] = "get 5"
        r = self.run_bank(["1234", "SI", "", "no", "obs"], "SI", "", "S", "N", "obs")
        self.assertNotEqual(r.returncode, 0)
        self.assertFalse(any(c.startswith(("kill ", "pinctrl set")) for c in self.pin_calls()))

    def test_entrada_cerrada_tras_dl_no_deja_mantenido_sin_abortar(self):
        # Sin entrada, el script aborta antes de cualquier pulso.
        r = self.run_script([], "")
        self.assertNotEqual(r.returncode, 0)
        self.assertNotIn("pinctrl set 5 op dl", self.pin_calls())


if __name__ == "__main__":
    unittest.main()
