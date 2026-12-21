import json
from pathlib import Path
import tempfile
import unittest

from robotica.steering_backend import RobotHatV4SteeringBackend
from robotica.steering_check import main

CONFIRM = ["--ruedas-elevadas", "--interruptor-hat-accesible"]


class FakeServo:
    def __init__(self, log, channel, fail_at=None):
        self.log, self.channel, self.fail_at = log, channel, fail_at

    def angle(self, value):
        self.log.append(value)
        if self.fail_at is not None and len(self.log) >= self.fail_at:
            raise RuntimeError("fallo SDK")


class FakeSdk:
    def __init__(self, log, fail_at=None):
        self.log, self.fail_at = log, fail_at

    def Servo(self, channel):  # noqa: N802 - API del SDK
        return FakeServo(self.log, channel, self.fail_at)


def make_factory(log, fail_at=None):
    def factory(channel, offset, invert):
        return RobotHatV4SteeringBackend(
            channel=channel, offset_deg=offset, invert=invert,
            sdk_loader=lambda: FakeSdk(log, fail_at))
    return factory


def inputs(answers):
    it = iter(answers)
    return lambda prompt: next(it)


def coherent(side_pos="d", side_neg="i", moved="d"):
    """Respuestas: Enter + respuestas por cada uno de los 9 pasos."""
    out = []
    for angle in (0, 10, 0, -10, 0, 25, 0, -25, 0):
        out.append("")
        if angle == 0:
            out.append("s")
        else:
            out.append(moved)
            if moved == "d":
                out.append(side_pos if angle > 0 else side_neg)
    return out


class SteeringCheckTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.out = Path(self.tmp.name) / "sub" / "v.json"
        self.lines = []
        self.log = []

    def run_main(self, answers, extra=(), log=None, fail_at=None):
        args = [*CONFIRM, "--salida", str(self.out), "--persona", "Ana", *extra]
        return main(args, backend_factory=make_factory(self.log if log is None else log, fail_at),
                    input_fn=inputs(answers), print_fn=self.lines.append)

    def text(self):
        return "\n".join(self.lines)

    def test_sin_confirmaciones_devuelve_2(self):
        code = main(["--canal", "P2"], backend_factory=make_factory(self.log),
                    input_fn=inputs([]), print_fn=self.lines.append)
        self.assertEqual(code, 2)
        self.assertEqual(self.log, [])
        self.assertIn("confirmaciones", self.text())

    def test_canal_invalido_sale_con_2(self):
        with self.assertRaises(SystemExit) as ctx:
            main([*CONFIRM, "--canal", "P12"], backend_factory=make_factory(self.log))
        self.assertEqual(ctx.exception.code, 2)

    def test_secuencia_coherente_sugiere_comando(self):
        code = self.run_main(coherent(), ["--offset", "2"])
        self.assertEqual(code, 0)
        self.assertIn("--servo-direccion P1 --offset-direccion 2 --servo-verificado", self.text())
        self.assertNotIn("--invertir-direccion", self.text())
        entry = json.loads(self.out.read_text(encoding="utf-8"))[0]
        self.assertTrue(entry["conclusion"]["ok"])
        self.assertEqual(entry["persona"], "Ana")
        self.assertEqual(len(entry["pasos"]), 9)
        self.assertEqual(self.log[-1], 2.0)  # termina centrado (0 + offset)

    def test_signo_invertido_sugiere_invertir(self):
        self.run_main(coherent(side_pos="i", side_neg="d"))
        self.assertIn("NO usar --servo-verificado todavia".replace("todavia", "todavía"), self.text())
        entry = json.loads(self.out.read_text(encoding="utf-8"))[0]
        self.assertTrue(entry["conclusion"]["invertir_sugerido"])
        self.assertIn("--invertir", self.text())

    def test_signo_invertido_ya_aplicado_es_ok(self):
        self.run_main(coherent(), ["--invertir"])
        self.assertIn("--invertir-direccion", self.text())

    def test_signo_inconsistente(self):
        self.run_main(coherent(side_pos="d", side_neg="d"))
        entry = json.loads(self.out.read_text(encoding="utf-8"))[0]
        self.assertEqual(entry["conclusion"]["signo"], "INCONSISTENTE")
        self.assertFalse(entry["conclusion"]["ok"])

    def test_camara_se_movio_es_canal_incorrecto(self):
        self.run_main(coherent(moved="c"))
        entry = json.loads(self.out.read_text(encoding="utf-8"))[0]
        self.assertFalse(entry["conclusion"]["canal_correcto"])
        self.assertIn("NO usar --servo-verificado", self.text())
        self.assertNotIn("--servo-direccion P2", self.text())

    def test_entrada_invalida_repite_pregunta(self):
        answers = ["", "x", "s"] + coherent()[2:]
        code = self.run_main(answers)
        self.assertEqual(code, 0)
        self.assertIn("no válida", self.text())

    def test_q_aborta_y_centra(self):
        code = self.run_main(["", "s", "", "q"])
        self.assertEqual(code, 1)
        self.assertEqual(self.log[-1], 0.0)
        entry = json.loads(self.out.read_text(encoding="utf-8"))[0]
        self.assertEqual(entry["estado"], "abortada")
        self.assertFalse(entry["conclusion"]["ok"])

    def test_excepcion_sdk_intenta_centrar_y_avisa(self):
        code = self.run_main(coherent(), fail_at=2)
        self.assertEqual(code, 1)
        self.assertGreaterEqual(len(self.log), 3)  # intentó centrar tras el fallo
        self.assertIn("USAR EL INTERRUPTOR DE LA HAT", self.text())

    def test_ctrl_c_centra(self):
        answers = iter(["", "s", ""])

        def fn(prompt):
            try:
                return next(answers)
            except StopIteration:
                raise KeyboardInterrupt from None
        code = main([*CONFIRM, "--salida", str(self.out)], backend_factory=make_factory(self.log),
                    input_fn=fn, print_fn=self.lines.append)
        self.assertEqual(code, 130)
        self.assertEqual(self.log[-1], 0.0)

    def test_angulos_no_superan_25_con_offset(self):
        self.run_main(coherent(), ["--offset", "15"])
        self.assertTrue(self.log)
        self.assertTrue(all(abs(a) <= 25.0 for a in self.log), self.log)

    def test_json_se_anexa(self):
        self.run_main(coherent())
        self.run_main(coherent())
        data = json.loads(self.out.read_text(encoding="utf-8"))
        self.assertEqual(len(data), 2)
        self.assertIn("fecha_utc", data[0])

    def test_ajustar_centro_guarda_offset(self):
        answers = coherent()
        answers[1] = "n"  # primer centro desviado
        answers += ["+", "+", "g", "s"]
        self.run_main(answers, ["--ajustar-centro"])
        entry = json.loads(self.out.read_text(encoding="utf-8"))[0]
        self.assertEqual(entry["offset"], 2.0)
        self.assertTrue(entry["conclusion"]["centro_recto"])
        self.assertIn("--offset-direccion 2", entry["conclusion"]["comando_sugerido"])

    def test_json_corrupto_no_se_sobrescribe(self):
        self.out.parent.mkdir(parents=True)
        self.out.write_text("{no es lista", encoding="utf-8")
        self.run_main(coherent())
        self.assertEqual(self.out.read_text(encoding="utf-8"), "{no es lista")
        self.assertIn("No se pudo guardar", self.text())


if __name__ == "__main__":
    unittest.main()
