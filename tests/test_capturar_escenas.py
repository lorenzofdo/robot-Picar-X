import csv
import importlib.util
import sys
import tempfile
import unittest
from datetime import datetime
from pathlib import Path

from robotica.dataset_capture import CaptureError
from robotica.local_inference import LocalInferenceResult

ROOT = Path(__file__).resolve().parents[1]
NL = chr(10)
MOMENT = datetime(2026, 12, 10, 10, 15, 0)


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class FakeCamera:
    def __init__(self, fail_times=0):
        self.calls, self.fail_times = [], fail_times

    def __call__(self, destination, width, height):
        self.calls.append(Path(destination).name)
        if self.fail_times:
            self.fail_times -= 1
            raise CaptureError("camara falsa caida")
        with Path(destination).open("xb") as handle:
            handle.write(b"\xff\xd8fake\xff\xd9")


class Inputs:
    def __init__(self, answers):
        self.answers = list(answers)

    def __call__(self, _prompt):
        if not self.answers:
            raise EOFError
        return self.answers.pop(0)


class CapturarEscenasTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.tool = load("capturar_escenas")
        self.log = []

    def run_tool(self, conjunto, answers, camera=None, extra=()):
        camera = camera or FakeCamera()
        code = self.tool.main(["--conjunto", conjunto, "--salida", str(self.root / conjunto), "--autor", "alias1",
                               *extra], capturer=camera, input_fn=Inputs(answers), out=self.log.append,
                              now=lambda: MOMENT)
        return code, camera

    def rows(self, conjunto):
        return self.tool.read_rows(self.root / conjunto / "referencia_humana.csv")

    def text(self):
        return "\n".join(self.log)

    def test_ok_photo_named_by_protocol_and_row_written(self):
        code, cam = self.run_tool("validacion", ["ok", "suelo-aula-a", "normal", "30"])
        self.assertEqual(code, 0)
        name = "ok_suelo-aula-a_20261210T101500_01.jpg"
        self.assertEqual(cam.calls, [name])
        self.assertTrue((self.root / "validacion" / name).is_file())
        self.assertEqual(self.rows("validacion"), [{
            "id": "1", "archivo": name, "etiqueta_humana": "OK", "objeto": "ninguno", "iluminacion": "normal",
            "distancia_cm": "30", "autor_alias": "alias1", "opinion_api": "", "clase": "sin_residuo"}])

    def test_inc_requires_object_and_reprompts_invalid_values(self):
        self.run_tool("entrenamiento", ["inc", "BOTELLA-1", "", "botella de plastico", "sin_residuo", "plastico",
                                        "oscuro", "penumbra", "25", "20"])
        row = self.rows("entrenamiento")[0]
        self.assertEqual(row["clase"], "plastico")
        self.assertIn("clase no valida", self.text())
        self.assertEqual((row["etiqueta_humana"], row["objeto"], row["iluminacion"], row["distancia_cm"]),
                         ("INCIDENCIA", "botella de plastico", "penumbra", "20"))
        self.assertTrue(row["archivo"].startswith("inc_botella-1_"))

    def test_ok_row_has_clase_sin_residuo(self):
        self.run_tool("validacion", ["ok", "zona-1", "normal", "30"])
        self.assertEqual(self.rows("validacion")[0]["clase"], "sin_residuo")

    def test_export_dataset_copies_in_train_format(self):
        self.run_tool("entrenamiento", ["ok", "zona-1", "normal", "30",
                                        "inc", "bot-1", "botella", "plastico", "normal", "20"])
        dest = self.root / "dataset"
        self.log.clear()
        code, _ = self.run_tool("entrenamiento", [], extra=("--exportar-dataset", str(dest), "--forzar"))
        self.assertEqual(code, 0)
        self.assertTrue((dest / "sin_residuo" / "sin_residuo_zona-1_20261210T101500_01.jpg").is_file())
        self.assertTrue((dest / "plastico" / "plastico_bot-1_20261210T101500_01.jpg").is_file())
        self.assertEqual(len(list((self.root / "entrenamiento").glob("*.jpg"))), 2)  # copia, no mueve
        self.assertIn("plastico: 1", self.text())
        self.assertIn("sin_residuo: 1", self.text())
        self.log.clear()
        self.run_tool("entrenamiento", [], extra=("--exportar-dataset", str(dest), "--forzar"))  # sin sobrescribir
        self.assertIn("omitidas: 2", self.text())

    def test_export_dataset_rejects_validacion(self):
        self.run_tool("validacion", ["ok", "zona-1", "normal", "30"])
        code, _ = self.run_tool("validacion", [], extra=("--exportar-dataset", str(self.root / "ds")))
        self.assertEqual(code, 2)
        self.assertFalse((self.root / "ds").exists())

    def test_invalid_label_and_group_are_rejected_then_accepted(self):
        self.run_tool("validacion", ["x", "ok", "Mal Grupo!", "zona-1", "contraluz", "40"])
        self.assertIn("usa una de: ok/inc", self.text())
        self.assertEqual(len(self.rows("validacion")), 1)

    def test_ids_increment_and_names_do_not_collide_in_same_second(self):
        self.run_tool("validacion", ["ok", "zona-1", "normal", "20", "ok", "zona-1", "normal", "20"])
        rows = self.rows("validacion")
        self.assertEqual([r["id"] for r in rows], ["1", "2"])
        self.assertEqual([r["archivo"][-7:] for r in rows], ["_01.jpg", "_02.jpg"])
        self.run_tool("validacion", ["ok", "zona-2", "normal", "20"])
        self.assertEqual(self.rows("validacion")[-1]["id"], "3")

    def test_group_cannot_be_shared_between_sets(self):
        self.run_tool("entrenamiento", ["ok", "zona-1", "normal", "30"])
        self.run_tool("validacion", ["ok", "zona-1", "normal", "30", "ok", "zona-2", "normal", "30"])
        self.assertIn("ya se usó en entrenamiento", self.text())
        self.assertEqual([r["archivo"].split("_")[1] for r in self.rows("validacion")], ["zona-2"])

    def test_camera_failure_writes_no_row_and_session_continues(self):
        _, cam = self.run_tool("validacion", ["ok", "zona-1", "normal", "30", "ok", "zona-1", "normal", "30"],
                               camera=FakeCamera(fail_times=1))
        self.assertIn("FALLO de captura", self.text())
        self.assertEqual(len(self.rows("validacion")), 1)
        self.assertEqual(len(cam.calls), 2)

    def test_quit_and_eof_end_cleanly_and_never_run_model(self):
        code, cam = self.run_tool("validacion", ["q"])
        self.assertEqual((code, cam.calls), (0, []))

    def test_author_required_and_must_be_alias(self):
        code = self.tool.main(["--conjunto", "validacion", "--salida", str(self.root)], out=self.log.append)
        self.assertEqual(code, 2)
        with self.assertRaises(SystemExit):
            self.tool.main(["--conjunto", "validacion", "--salida", str(self.root), "--autor", "Juan Perez"])

    def test_summary_reports_what_is_missing(self):
        answers = []
        for i in range(8):
            answers += ["ok", f"zona-{i % 2}", "normal", "30"]
        self.run_tool("validacion", answers)
        self.log.clear()
        code, _ = self.run_tool("validacion", [], extra=("--resumen",))
        text = self.text()
        self.assertEqual(code, 0)
        self.assertIn("faltan 12 OK de validacion", text)
        self.assertIn("solo 2 zonas OK, se piden >=3", text)
        self.assertIn("faltan 20 INC de validacion", text)
        self.assertIn("== entrenamiento: 0 fotos", text)
        self.assertIn("penumbra", text)

    def test_summary_complete_protocol_and_shared_group_error(self):
        tool, folder = self.tool, self.root / "validacion"
        folder.mkdir()
        n = 0
        for i in range(20):
            n += 1
            tool.append_row(folder / "referencia_humana.csv",
                            (n, f"ok_zona-{i % 3}_20261210T101500_{i:02d}.jpg", "OK", "ninguno",
                             ("normal", "penumbra", "contraluz", "normal")[i % 4] if i % 2 else "penumbra",
                             (20, 30, 40)[i % 3], "a", ""))
        for i in range(20):
            n += 1
            tool.append_row(folder / "referencia_humana.csv",
                            (n, f"inc_obj-{i % 5}_20261210T101500_{i:02d}.jpg", "INCIDENCIA", f"obj {i % 5}",
                             "contraluz" if i % 2 else "penumbra", (20, 30, 40)[i % 3], "a", ""))
        self.assertEqual(tool.missing_for_protocol(self.rows("validacion"), "validacion"), [])
        self.run_tool("entrenamiento", ["ok", "zona-0", "normal", "30"])  # zona-0 ya es de validacion: se rechaza
        self.assertEqual(self.rows("entrenamiento"), [])


def fill_protocol(tool, folder, conjunto, *, files=True, group_prefix=""):
    """Rellena una carpeta con un protocolo completo sintetico (CSV y, si files, fotos)."""
    folder.mkdir(parents=True, exist_ok=True)
    min_ok, zonas, min_inc, objetos = tool.PROTOCOLO[conjunto]
    rows = [("ok", f"{group_prefix}zona-{i % zonas}", "ninguno", "sin_residuo", i) for i in range(min_ok)]
    rows += [("inc", f"{group_prefix}obj-{i % objetos}", f"obj {i % objetos}", "plastico", i) for i in range(min_inc)]
    for n, (pref, group, obj, clase, i) in enumerate(rows, start=1):
        name = f"{pref}_{group}_20261210T101500_{n:03d}.jpg"
        light = ("penumbra", "contraluz", "normal")[n % 3]
        tool.append_row(folder / "referencia_humana.csv",
                        (n, name, "OK" if pref == "ok" else "INCIDENCIA", obj, light, (20, 30, 40)[n % 3], "a", "", clase))
        if files:
            (folder / name).write_bytes(b"JPG" + name.encode())


class ProtocoloYVerificacionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.tool = load("capturar_escenas")
        self.log = []

    def run_main(self, conjunto, *extra):
        return self.tool.main(["--conjunto", conjunto, "--salida", str(self.root / conjunto), *extra],
                              out=self.log.append, input_fn=Inputs([]), capturer=FakeCamera())

    def test_export_se_niega_con_protocolo_incompleto(self):
        fill_protocol(self.tool, self.root / "entrenamiento", "entrenamiento")
        # quita un grupo de objetos: el protocolo queda incompleto
        csv_path = self.root / "entrenamiento" / "referencia_humana.csv"
        lines = csv_path.read_text(encoding="utf-8").splitlines()
        csv_path.write_text(NL.join(l for l in lines if "inc_obj-4_" not in l) + NL, encoding="utf-8")
        dest = self.root / "ds"
        code = self.run_main("entrenamiento", "--exportar-dataset", str(dest))
        self.assertEqual(code, 2)
        self.assertFalse(dest.exists())
        self.assertIn("protocolo", NL.join(self.log))

    def test_export_con_forzar_avisa_y_copia(self):
        fill_protocol(self.tool, self.root / "entrenamiento", "entrenamiento")
        csv_path = self.root / "entrenamiento" / "referencia_humana.csv"
        lines = csv_path.read_text(encoding="utf-8").splitlines()
        csv_path.write_text(NL.join(l for l in lines if "inc_obj-4_" not in l) + NL, encoding="utf-8")
        code = self.run_main("entrenamiento", "--exportar-dataset", str(self.root / "ds"), "--forzar")
        self.assertEqual(code, 0)
        self.assertIn("AVISO", NL.join(self.log))
        self.assertTrue((self.root / "ds" / "plastico").is_dir())

    def test_export_con_protocolo_completo_no_necesita_forzar(self):
        fill_protocol(self.tool, self.root / "entrenamiento", "entrenamiento")
        self.assertEqual(self.run_main("entrenamiento", "--exportar-dataset", str(self.root / "ds")), 0)
        self.assertEqual(len(list((self.root / "ds" / "sin_residuo").glob("*.jpg"))), 40)

    def test_verificar_ok(self):
        fill_protocol(self.tool, self.root / "entrenamiento", "entrenamiento")
        fill_protocol(self.tool, self.root / "validacion", "validacion", group_prefix="v")
        self.assertEqual(self.run_main("validacion", "--verificar"), 0)

    def test_verificar_detecta_foto_ausente(self):
        fill_protocol(self.tool, self.root / "validacion", "validacion")
        victim = next((self.root / "validacion").glob("ok_*.jpg"))
        victim.unlink()
        self.assertEqual(self.run_main("validacion", "--verificar"), 1)
        self.assertIn(victim.name, NL.join(self.log))

    def test_verificar_detecta_grupos_compartidos(self):
        fill_protocol(self.tool, self.root / "entrenamiento", "entrenamiento")
        fill_protocol(self.tool, self.root / "validacion", "validacion")  # mismos nombres de grupo
        self.assertEqual(self.run_main("validacion", "--verificar"), 1)
        self.assertIn("compartid", NL.join(self.log))


class IntegracionValidadorTests(unittest.TestCase):
    def test_validator_accepts_generated_csv(self):
        capturar, validar = load("capturar_escenas"), load("validar_modelo_escenas")
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "validacion"
            answers = ["ok", "suelo-a", "normal", "30", "inc", "botella-1", "botella de plastico", "plastico", "penumbra", "20"]
            logs = []
            capturar.main(["--conjunto", "validacion", "--salida", str(folder), "--autor", "alias1"],
                          capturer=FakeCamera(), input_fn=Inputs(answers), out=logs.append, now=lambda: MOMENT)
            refs = validar.read_reference(folder / "referencia_humana.csv")
            self.assertEqual([r.etiqueta_humana for r in refs], ["OK", "INCIDENCIA"])
            self.assertIn("clase", (folder / "referencia_humana.csv").read_text(encoding="utf-8").splitlines()[0])

            def fake_model(path):
                if Path(path).name.startswith("ok_"):
                    return LocalInferenceResult("OK", 0.95, 10.0, "CLASSIFIED", {"sin_residuo": 0.95},
                                                "sha", "sin_residuo", True)
                return LocalInferenceResult("INCIDENCIA", 0.9, 10.0, "WASTE_DETECTED", {"plastico": 0.9},
                                            "sha", "plastico", True)

            out = []
            code = validar.main(["--referencia", str(folder / "referencia_humana.csv"), "--imagenes", str(folder),
                                 "--salida", str(Path(tmp) / "informe")], classify=fake_model, out=out.append)
            self.assertEqual(code, 0)
            summary = validar.summarize(validar.evaluate(refs, folder, fake_model))
            self.assertEqual((summary["evaluadas"], summary["exactitud"], summary["falsos_ok"]), (2, 1.0, 0))


if __name__ == "__main__":
    unittest.main()
