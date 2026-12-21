import json
from pathlib import Path
import tempfile
import unittest

from robotica.camera_servo import RobotHatCameraServo
from robotica.camera_servo_check import (
    DEFAULT_OUTPUT,
    MAX_WIDE_DEG,
    SEQUENCE_DEG,
    build_conclusion,
    main,
)


class FakeServo:
    def __init__(self, channel, log):
        self.channel, self.log = channel, log

    def angle(self, value):
        self.log.append((self.channel, value))


class FakeSdk:
    def __init__(self, log):
        self.log = log

    def Servo(self, channel):  # noqa: N802 - API del SDK
        return FakeServo(channel, self.log)


def make_factory(log, sleeps=None, limit=15):
    def factory(channel):
        other = "P2" if channel == "P0" else "P0"
        return RobotHatCameraServo(
            channel, other, pan_limits=(-limit, limit), max_deg_per_s=40, step_deg=2,
            sdk_loader=lambda: FakeSdk(log), sleep=(sleeps.append if sleeps is not None else (lambda s: None)))
    return factory


def inputs(answers):
    it = iter(answers)
    return lambda prompt: next(it)


def script(moves, confirm="s"):
    """Respuestas: confirmación inicial + una por posición (0,+5,0,-5,0,+10,0,-10,0)."""
    return [confirm, *moves]


# Un eje que "mueve a la derecha" con ángulo positivo, visible desde +10.
PAN_POSITIVO_DERECHA = ["n", "n", "n", "n", "n", "derecha", "n", "izquierda", "n"]


class CameraServoCheckTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.out = Path(self.tmp.name) / "sub" / "v.json"
        self.lines, self.log, self.sleeps = [], [], []

    def run_main(self, answers, canal="P0", extra=()):
        argv = ["--canal", canal, "--salida", str(self.out), "--persona", "Ana", *extra]
        return main(argv, servo_factory=make_factory(self.log), input_fn=inputs(answers),
                    print_fn=self.lines.append, sleep_fn=self.sleeps.append)

    def text(self):
        return "\n".join(self.lines)

    def entry(self):
        return json.loads(self.out.read_text(encoding="utf-8"))[0]

    def test_secuencia_constante(self):
        self.assertEqual(SEQUENCE_DEG, (0, 5, 0, -5, 0, 10, 0, -10, 0))
        self.assertLessEqual(max(abs(a) for a in SEQUENCE_DEG), 15)

    def test_secuencia_se_ejecuta_en_pasos_de_2_grados_con_pausa(self):
        code = self.run_main(script(PAN_POSITIVO_DERECHA))
        self.assertEqual(code, 0)
        phys = [a for _, a in self.log]
        diffs = [abs(b - a) for a, b in zip([0.0, *phys], phys)]
        self.assertTrue(all(d <= 2.0 + 1e-9 for d in diffs), diffs)
        self.assertEqual(max(phys), 10.0)
        self.assertEqual(min(phys), -10.0)
        self.assertEqual(self.sleeps.count(1.0), len(SEQUENCE_DEG))
        self.assertEqual(self.log[-1][1], 0.0)
        self.assertTrue(all(c == "P0" for c, _ in self.log))

    def test_conclusion_pan_positivo_derecha(self):
        self.run_main(script(PAN_POSITIVO_DERECHA))
        e = self.entry()
        self.assertEqual((e["canal"], e["eje"], e["signo"]), ("P0", "pan", "positivo=derecha"))
        self.assertEqual(e["rango_util"], {"positivo_deg": 10.0, "negativo_deg": -10.0, "minimo_visible_deg": 10.0})
        self.assertFalse(e["conclusion"]["invertir_sugerido"])
        self.assertTrue(e["conclusion"]["ok"])
        self.assertEqual(len(e["pasos"]), 9)
        self.assertEqual(e["persona"], "Ana")

    def test_conclusion_pan_invertido(self):
        moves = ["n", "izquierda", "n", "derecha", "n", "izquierda", "n", "derecha", "n"]
        self.run_main(script(moves))
        e = self.entry()
        self.assertEqual(e["eje"], "pan")
        self.assertEqual(e["signo"], "positivo=izquierda")
        self.assertTrue(e["conclusion"]["invertir_sugerido"])
        self.assertEqual(e["rango_util"]["minimo_visible_deg"], 5.0)

    def test_conclusion_tilt_positivo_arriba_en_p2(self):
        moves = ["n", "arriba", "n", "abajo", "n", "arriba", "n", "abajo", "n"]
        self.run_main(script(moves), canal="P2")
        e = self.entry()
        self.assertEqual((e["canal"], e["eje"], e["signo"]), ("P2", "tilt", "positivo=arriba"))
        self.assertFalse(e["conclusion"]["invertir_sugerido"])

    def test_conclusion_tilt_invertido(self):
        moves = ["n", "abajo", "n", "arriba", "n", "abajo", "n", "arriba", "n"]
        self.run_main(script(moves), canal="P2")
        e = self.entry()
        self.assertEqual(e["signo"], "positivo=abajo")
        self.assertTrue(e["conclusion"]["invertir_sugerido"])

    def test_solo_un_sentido_se_mueve_es_valido_con_aviso(self):
        # Caso conocido de P2: a positivo "nada", a negativo se mueve.
        moves = ["n", "n", "n", "abajo", "n", "n", "n", "abajo", "n"]
        self.run_main(script(moves), canal="P2")
        e = self.entry()
        self.assertEqual((e["eje"], e["signo"]), ("tilt", "positivo=arriba"))
        self.assertEqual(e["rango_util"]["positivo_deg"], 0.0)
        self.assertEqual(e["rango_util"]["negativo_deg"], -10.0)
        self.assertTrue(any("un solo sentido" in a for a in e["conclusion"]["avisos"]))

    def test_nada_se_mueve_no_es_ok(self):
        self.run_main(script(["n"] * 9))
        e = self.entry()
        self.assertIsNone(e["eje"])
        self.assertFalse(e["conclusion"]["ok"])
        self.assertIn("nada", self.text().lower())

    def test_ejes_mezclados_es_inconsistente(self):
        moves = ["n", "derecha", "n", "izquierda", "n", "arriba", "n", "abajo", "n"]
        self.run_main(script(moves))
        e = self.entry()
        self.assertEqual(e["signo"], "INCONSISTENTE")
        self.assertFalse(e["conclusion"]["ok"])

    def test_sentido_contradictorio_es_inconsistente(self):
        moves = ["n", "derecha", "n", "derecha", "n", "n", "n", "n", "n"]
        self.run_main(script(moves))
        self.assertEqual(self.entry()["signo"], "INCONSISTENTE")

    def test_ruedas_aborta_y_vuelve_a_cero(self):
        code = self.run_main(script(["n", "ruedas"]))
        self.assertEqual(code, 1)
        self.assertEqual(self.log[-1][1], 0.0)
        e = self.entry()
        self.assertEqual(e["estado"], "abortada_ruedas")
        self.assertFalse(e["conclusion"]["ok"])
        self.assertIn("ruedas", self.text())
        self.assertEqual(len(e["pasos"]), 2)

    def test_rechaza_p1(self):
        with self.assertRaises(SystemExit) as ctx:
            main(["--canal", "P1"], servo_factory=make_factory(self.log), input_fn=inputs([]),
                 print_fn=self.lines.append, sleep_fn=lambda s: None)
        self.assertEqual(ctx.exception.code, 2)
        self.assertEqual(self.log, [])

    def test_rechaza_otros_canales(self):
        for canal in ("P3", "P12", "X"):
            with self.subTest(canal=canal), self.assertRaises(SystemExit):
                main(["--canal", canal], servo_factory=make_factory(self.log))

    def test_sin_confirmacion_no_mueve_nada(self):
        code = self.run_main(["n"])
        self.assertEqual(code, 2)
        self.assertEqual(self.log, [])
        self.assertFalse(self.out.exists())
        self.assertIn("ruedas", self.text().lower())
        self.assertIn("motores", self.text().lower())

    def test_respuesta_invalida_repite_pregunta(self):
        moves = ["zzz", *PAN_POSITIVO_DERECHA]
        code = self.run_main(script(moves))
        self.assertEqual(code, 0)
        self.assertIn("no válida", self.text())

    def test_q_aborta_y_vuelve_a_cero(self):
        code = self.run_main(script(["n", "q"]))
        self.assertEqual(code, 1)
        self.assertEqual(self.log[-1][1], 0.0)
        self.assertEqual(self.entry()["estado"], "abortada")

    def test_entrada_agotada_aborta(self):
        code = self.run_main(script(["n"]))
        self.assertEqual(code, 1)

    def test_ctrl_c_vuelve_a_cero(self):
        answers = iter(["s", "n"])

        def fn(prompt):
            try:
                return next(answers)
            except StopIteration:
                raise KeyboardInterrupt from None
        code = main(["--canal", "P0", "--salida", str(self.out)], servo_factory=make_factory(self.log),
                    input_fn=fn, print_fn=self.lines.append, sleep_fn=lambda s: None)
        self.assertEqual(code, 130)
        self.assertEqual(self.log[-1][1], 0.0)

    def test_fallo_del_servo_se_informa_y_se_guarda(self):
        def factory(channel):
            raise_on = RobotHatCameraServo(
                channel, "P2", sdk_loader=lambda: (_ for _ in ()).throw(ImportError("sin SDK")),
                sleep=lambda s: None)
            return raise_on
        code = main(["--canal", "P0", "--salida", str(self.out)], servo_factory=factory,
                    input_fn=inputs(["s", "n"]), print_fn=self.lines.append, sleep_fn=lambda s: None)
        self.assertEqual(code, 1)
        self.assertEqual(self.entry()["estado"], "error")
        self.assertIn("USAR EL INTERRUPTOR DE LA HAT", self.text())

    def test_json_se_anexa(self):
        self.run_main(script(PAN_POSITIVO_DERECHA))
        self.run_main(script(PAN_POSITIVO_DERECHA))
        self.assertEqual(len(json.loads(self.out.read_text(encoding="utf-8"))), 2)

    def test_json_corrupto_no_se_sobrescribe(self):
        self.out.parent.mkdir(parents=True)
        self.out.write_text("{no lista", encoding="utf-8")
        self.run_main(script(PAN_POSITIVO_DERECHA))
        self.assertEqual(self.out.read_text(encoding="utf-8"), "{no lista")
        self.assertIn("No se pudo guardar", self.text())

    def test_salida_por_defecto_en_registros(self):
        self.assertEqual(DEFAULT_OUTPUT, "registros/verificacion_servo_camara.json")

    def test_comando_sugerido_para_la_mision(self):
        self.run_main(script(PAN_POSITIVO_DERECHA))
        self.assertIn("--pan-pin P0", self.text())

    def test_build_conclusion_sin_pasos(self):
        c = build_conclusion([], "P0")
        self.assertFalse(c["ok"])
        self.assertIsNone(c["eje"])


BASICO = ["n", "n", "n", "n", "n", "derecha", "n", "izquierda", "n"]


class RangoAmplioTest(CameraServoCheckTest.__bases__[0]):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.out = Path(self.tmp.name) / "v.json"
        self.lines, self.log = [], []

    def run_main(self, answers, extra=("--rango-amplio",)):
        argv = ["--canal", "P0", "--salida", str(self.out), *extra]
        return main(argv, servo_factory=make_factory(self.log, limit=35), input_fn=inputs(answers),
                    print_fn=self.lines.append, sleep_fn=lambda s: None)

    def entry(self):
        return json.loads(self.out.read_text(encoding="utf-8"))[0]

    def angles(self):
        return [a for _, a in self.log]

    def test_secuencia_ampliada_completa(self):
        code = self.run_main(script([*BASICO, "d", "i", "d", "i"]))
        self.assertEqual(code, 0)
        e = self.entry()
        self.assertEqual([p["angulo_deg"] for p in e["pasos"][9:]], [20.0, -20.0, 30.0, -30.0])
        self.assertEqual(e["rango_util"]["positivo_deg"], 30.0)
        self.assertEqual(e["rango_util"]["negativo_deg"], -30.0)
        self.assertLessEqual(max(abs(a) for a in self.angles()), MAX_WIDE_DEG)
        self.assertEqual(self.angles()[-1], 0.0)

    def test_pasos_lentos_de_2_grados_tambien_en_la_fase_amplia(self):
        self.run_main(script([*BASICO, "d", "i", "d", "i"]))
        phys = self.angles()
        diffs = [abs(b - a) for a, b in zip([0.0, *phys], phys)]
        self.assertLessEqual(max(diffs), 2.0)

    def test_tope_por_nada_y_por_t_en_sentidos_distintos(self):
        # +20 -> nada (se corta +); -20 -> d... t en -20 corta -; +30 y -30 no se prueban
        self.run_main(script([*BASICO, "n", "t"]))
        e = self.entry()
        self.assertEqual([p["angulo_deg"] for p in e["pasos"][9:]], [20.0, -20.0])
        self.assertEqual(e["rango_util"]["positivo_deg"], 10.0)
        self.assertEqual(e["rango_util"]["negativo_deg"], -10.0)
        self.assertTrue(e["conclusion"]["ok"])
        self.assertEqual(e["estado"], "completa")

    def test_rango_asimetrico(self):
        # +20 ok, -20 tope; +30 ok -> positivo 30, negativo -10
        self.run_main(script([*BASICO, "d", "t", "d"]))
        r = self.entry()["rango_util"]
        self.assertEqual((r["positivo_deg"], r["negativo_deg"]), (30.0, -10.0))

    def test_t_responde_y_no_cuenta_como_movimiento(self):
        self.run_main(script([*BASICO, "d", "t", "n"]))
        r = self.entry()["rango_util"]
        self.assertEqual((r["positivo_deg"], r["negativo_deg"]), (20.0, -10.0))

    def test_ruedas_en_fase_amplia_aborta_y_vuelve_a_cero(self):
        code = self.run_main(script([*BASICO, "d", "ruedas"]))
        self.assertEqual(code, 1)
        e = self.entry()
        self.assertEqual(e["estado"], "abortada_ruedas")
        self.assertFalse(e["conclusion"]["ok"])
        self.assertEqual(self.angles()[-1], 0.0)

    def test_aborto_en_fase_basica_no_entra_en_la_amplia(self):
        code = self.run_main(script(["n", "ruedas"]))
        self.assertEqual(code, 1)
        self.assertEqual([p["angulo_deg"] for p in self.entry()["pasos"]], [0.0, 5.0])

    def test_sentido_sin_movimiento_en_basico_no_se_amplia(self):
        self.run_main(script(["n", "n", "n", "n", "n", "derecha", "n", "n", "n", "d", "d"]))
        self.assertEqual([p["angulo_deg"] for p in self.entry()["pasos"][9:]], [20.0, 30.0])

    def test_sin_flag_es_identico_al_actual(self):
        code = self.run_main(script(BASICO), extra=())
        self.assertEqual(code, 0)
        e = self.entry()
        self.assertEqual(len(e["pasos"]), 9)
        self.assertTrue(all("fase" not in p for p in e["pasos"]))
        self.assertLessEqual(max(abs(a) for a in self.angles()), 10.0)


if __name__ == "__main__":
    unittest.main()
