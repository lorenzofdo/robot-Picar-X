"""Registro manual de mediciones: CSV, validaciones, resumen y Markdown."""

from __future__ import annotations

import csv
import io
import sys
import tempfile
import unittest
from datetime import datetime, timezone
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import mediciones as med  # noqa: E402


class MedicionesTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.csv = Path(tmp.name) / "m.csv"
        patcher = mock.patch.object(med, "obtener_commit", return_value="")
        patcher.start()
        self.addCleanup(patcher.stop)

    def run_cli(self, *args):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            code = med.main(list(args))
        return code, out.getvalue(), err.getvalue()

    def anotar(self, ensayo, valor, persona="Ana", *extra):
        return self.run_cli("anotar", "--ensayo", ensayo, "--persona", persona,
                            "--valor", valor, "--archivo", str(self.csv), *extra)

    def filas(self):
        with self.csv.open(newline="", encoding="utf-8-sig") as fh:
            return list(csv.DictReader(fh))

    def test_anotar_y_resumen(self):
        for v in ("100", "200", "300"):
            self.assertEqual(self.anotar("latencia_tecla", v)[0], 0)
        self.assertEqual([f["repeticion"] for f in self.filas()], ["1", "2", "3"])
        self.assertEqual(tuple(self.filas()[0]), med.CABECERA)
        code, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertEqual(code, 0)
        self.assertIn("n=3", out)
        self.assertIn("media=200", out)
        self.assertIn("min=100", out)
        self.assertIn("max=300", out)
        self.assertIn("AVISO", out)

    def test_append_no_sobrescribe(self):
        self.anotar("reanudacion", "1.5")
        self.anotar("reanudacion", "2", "Luis")
        filas = self.filas()
        self.assertEqual(len(filas), 2)
        self.assertEqual(filas[0]["valor"], "1.5")
        self.assertEqual(filas[1]["persona"], "Luis")
        self.assertEqual(self.csv.read_text(encoding="utf-8").count("fecha_hora_utc"), 1)

    def test_salto_de_linea_correcto_y_archivo_sin_final(self):
        self.anotar("reanudacion", "1")
        self.csv.write_bytes(self.csv.read_bytes().rstrip(b"\n"))
        self.anotar("reanudacion", "2")
        data = self.csv.read_bytes()
        self.assertNotIn(b"\r", data)
        self.assertEqual(len(self.filas()), 2)

    def test_validaciones(self):
        malos = [
            ("latencia_tecla", "nan", "Ana"),
            ("latencia_tecla", "inf", "Ana"),
            ("latencia_tecla", "abc", "Ana"),
            ("latencia_tecla", "-5", "Ana"),
            ("latencia_tecla", "999999999", "Ana"),
            ("latencia_tecla", "10", "   "),
            ("latencia_tecla", "10", "x" * 61),
            ("b2_reset_mcu", "quizas", "Ana"),
            ("polaridad_usr", "medio", "Ana"),
        ]
        for ensayo, valor, persona in malos:
            with self.subTest(ensayo=ensayo, valor=valor, persona=persona[:5]):
                code, _, err = self.anotar(ensayo, valor, persona)
                self.assertNotEqual(code, 0)
                self.assertIn("Error", err)
        self.assertNotEqual(self.anotar("latencia_tecla", "10", "Ana", "--unidad", "s")[0], 0)
        self.assertNotEqual(self.anotar("latencia_tecla", "10", "Ana", "--bateria-v", "99")[0], 0)
        self.assertNotEqual(self.anotar("latencia_tecla", "10", "Ana", "--commit", "no-sha")[0], 0)
        self.assertFalse(self.csv.exists())

    def test_tipo_desconocido_rechazado(self):
        code, _, err = self.anotar("inventado", "1")
        self.assertNotEqual(code, 0)
        self.assertIn("desconocido", err)

    def test_proteccion_formulas_csv(self):
        self.anotar("latencia_tecla", "10", "=cmd|calc", "--notas", "@SUM(A1)", "--video", "+x.mp4")
        fila = self.filas()[0]
        self.assertEqual(fila["persona"], "'=cmd|calc")
        self.assertEqual(fila["notas"], "'@SUM(A1)")
        self.assertEqual(fila["video"], "'+x.mp4")

    def test_objetivo_no_cumplido(self):
        self.anotar("perdida_enlace", "900")
        self.anotar("perdida_enlace", "1200")
        self.anotar("distancia_frenado", "5")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        lineas = {l.split(" ")[0]: l for l in out.splitlines()}
        self.assertIn("OBJETIVO NO CUMPLIDO", lineas["perdida_enlace"])
        self.assertIn("OBJETIVO NO CUMPLIDO", lineas["distancia_frenado"])

    def test_b1_no_parar_no_es_incumplimiento(self):
        self.anotar("b1_python_muerto", "NO")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        b1 = [l for l in out.splitlines() if l.startswith("b1")][0]
        self.assertNotIn("NO CUMPLIDO", b1)

    def test_objetivo_cumplido_y_recuento_sino(self):
        for _ in range(5):
            self.anotar("b2_reset_mcu", "si")
        self.anotar("b3_reset_mantenido", "NO")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertIn("SI=5", out)
        b2 = [l for l in out.splitlines() if l.startswith("b2")][0]
        self.assertNotIn("NO CUMPLIDO", b2)
        self.assertNotIn("AVISO", b2)
        self.assertIn("OBJETIVO NO CUMPLIDO", [l for l in out.splitlines() if l.startswith("b3")][0])

    def test_linea_perdida_dos_unidades(self):
        self.anotar("linea_perdida", "700", "Ana", "--unidad", "cm")
        self.anotar("linea_perdida", "300", "Ana", "--unidad", "ms")
        filas = self.filas()
        self.assertEqual([f["repeticion"] for f in filas], ["1", "1"])
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertIn("linea_perdida [ms]", out)
        self.assertIn("linea_perdida [cm]", out)
        self.assertNotIn("NO CUMPLIDO", out)

    def test_linea_perdida_ms_incumple(self):
        self.anotar("linea_perdida", "700", "Ana", "--unidad", "ms")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertIn("OBJETIVO NO CUMPLIDO", out)

    def test_cumple_justo_en_el_limite(self):
        self.anotar("perdida_enlace", "1000")
        self.anotar("distancia_frenado", "10")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertNotIn("NO CUMPLIDO", out)
        _, md, _ = self.run_cli("markdown", "--archivo", str(self.csv))
        self.assertEqual(md.count("| cumplido (n<"), 2)

    def test_bom_en_archivo_nuevo_y_no_duplicado(self):
        self.anotar("reanudacion", "1")
        self.anotar("reanudacion", "2")
        data = self.csv.read_bytes()
        self.assertTrue(data.startswith(b"\xef\xbb\xbf"))
        self.assertEqual(data.count(b"\xef\xbb\xbf"), 1)
        self.assertEqual(len(self.filas()), 2)

    def test_lee_csv_con_bom(self):
        self.anotar("reanudacion", "1")
        code, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertEqual(code, 0)
        self.assertIn("n=1", out)

    def test_separador_punto_y_coma(self):
        self.csv.write_text(";".join(med.CABECERA) + "\n", encoding="utf-8-sig")
        code, _, err = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertNotEqual(code, 0)
        self.assertIn("separador ';'", err)

    def test_valores_no_numericos_marcan_revisar(self):
        self.anotar("perdida_enlace", "1000")
        self.anotar("perdida_enlace", "1500")
        texto = self.csv.read_text(encoding="utf-8-sig").replace(",1500,", ",abc,")
        self.csv.write_text(texto, encoding="utf-8-sig")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertIn("1 valores no válidos", out)
        self.assertIn("REVISAR", out)
        self.assertNotIn("cumplido", out.replace("NO CUMPLIDO", ""))
        _, md, _ = self.run_cli("markdown", "--archivo", str(self.csv))
        self.assertIn("| REVISAR", md)
        self.assertNotIn("| cumplido", md)

    def test_repeticion_robusta_tras_borrar_fila(self):
        for v in ("1", "2", "3"):
            self.anotar("reanudacion", v)
        lineas = self.csv.read_text(encoding="utf-8-sig").splitlines()
        self.csv.write_text("\n".join([lineas[0], lineas[1], lineas[3]]) + "\n", encoding="utf-8-sig")
        self.anotar("reanudacion", "4")
        self.assertEqual([f["repeticion"] for f in self.filas()], ["1", "3", "4"])

    def test_markdown(self):
        self.anotar("perdida_enlace", "800")
        self.anotar("perdida_enlace", "900", "Luis")
        code, out, _ = self.run_cli("markdown", "--archivo", str(self.csv))
        self.assertEqual(code, 0)
        self.assertIn("| Ensayo |", out)
        self.assertIn("| perdida_enlace | ms | 2 |", out)
        fila = [l for l in out.splitlines() if l.startswith("| perdida_enlace")][0]
        self.assertTrue(fila.endswith("| <=1000 ms | cumplido (n<5) |"), fila)
        self.assertRegex(out, r"Medido el \d{4}-\d{2}-\d{2} por Ana, Luis\.")

    def test_markdown_rango_de_fechas(self):
        for dia in (3, 1, 5):
            med.registrar(self.csv, "reanudacion", "Ana", "1", ahora=datetime(2026, 5, dia, tzinfo=timezone.utc))
        _, out, _ = self.run_cli("markdown", "--archivo", str(self.csv))
        self.assertIn("Medido del 2026-05-01 al 2026-05-05 por Ana.", out)

    def test_nuevo_interactivo(self):
        entradas = iter(["10", "malo", "20", ""])
        with mock.patch("builtins.input", lambda _p="": next(entradas)):
            code, out, err = self.run_cli(
                "nuevo", "--ensayo", "latencia_tecla", "--persona", "Ana",
                "--commit", "abc1234", "--bateria-v", "7,9", "--archivo", str(self.csv),
            )
        self.assertEqual(code, 0)
        self.assertIn("Error", err)
        filas = self.filas()
        self.assertEqual([f["valor"] for f in filas], ["10", "20"])
        self.assertEqual(filas[0]["commit"], "abc1234")
        self.assertEqual(filas[0]["bateria_v"], "7.9")

    def test_cabecera_ajena_rechazada(self):
        self.csv.write_text("a,b\n1,2\n", encoding="utf-8")
        code, _, err = self.anotar("latencia_tecla", "10")
        self.assertNotEqual(code, 0)
        self.assertIn("cabecera", err)

    def test_resumen_archivo_inexistente(self):
        code, _, err = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertNotEqual(code, 0)
        self.assertIn("Error", err)

    def test_commit_git_falla_deja_vacio(self):
        mock.patch.stopall()
        with mock.patch.object(med.subprocess, "run", side_effect=FileNotFoundError):
            self.assertEqual(med.obtener_commit(), "")

    def test_altura_camara_anota_y_valida_rango(self):
        code, _, err = self.anotar("altura_camara", "12", "X")
        self.assertEqual(code, 0, err)
        self.assertEqual(self.filas()[0]["unidad"], "cm")
        self.assertEqual(med.ENSAYOS["altura_camara"].repeticiones, 3)
        for malo in ("-1", "101", "abc"):
            self.assertEqual(self.anotar("altura_camara", malo)[0], 2, malo)
        self.assertEqual(self.anotar("altura_camara", "0")[0], 0)
        self.assertEqual(self.anotar("altura_camara", "100")[0], 0)

    def test_distancia_parada_objetivo_10_cm_y_10_repeticiones(self):
        self.assertEqual(med.ENSAYOS["distancia_parada"].repeticiones, 10)
        self.assertEqual(self.anotar("distancia_parada", "12")[0], 0)
        self.assertEqual(self.anotar("distancia_parada", "8")[0], 0)
        _, salida, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertIn("objetivo >=10 cm", salida)
        self.assertIn("OBJETIVO NO CUMPLIDO", salida)

    def test_distancia_frenado_sigue_siendo_margen_sobre_umbral(self):
        ens = med.ENSAYOS["distancia_frenado"]
        self.assertIn("umbral", ens.ayuda)
        self.assertIn("distancia_parada", ens.ayuda)
        self.assertEqual(self.anotar("distancia_frenado", "-3")[0], 0)


    def test_perdida_enlace_exige_parar_en_1000_ms_con_latido_de_0_5_s(self):
        self.anotar("perdida_enlace", "1000")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertNotIn("NO CUMPLIDO", out)
        self.anotar("perdida_enlace", "1001")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertIn("OBJETIVO NO CUMPLIDO", out)

    def test_banco_linea_l1_a_l8_pasa_no_pasa(self):
        for n in range(1, 9):
            self.assertIn(f"l{n}", med.ENSAYOS)
        self.assertEqual(self.anotar("l3", "pasa")[0], 0)
        self.assertEqual(self.anotar("l3", "NO PASA")[0], 0)
        self.assertEqual([f["valor"] for f in self.filas()], ["PASA", "NO PASA"])
        self.assertEqual(self.filas()[0]["unidad"], "PASA/NO PASA")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertIn("OBJETIVO NO CUMPLIDO", out)

    def test_banco_linea_rechaza_otros_valores(self):
        code, _, err = self.anotar("l1", "quizas")
        self.assertNotEqual(code, 0)
        self.assertIn("PASA", err)

    def test_banco_linea_solo_pasa_cumple(self):
        self.anotar("l8", "PASA")
        _, out, _ = self.run_cli("resumen", "--archivo", str(self.csv))
        self.assertNotIn("NO CUMPLIDO", out)


if __name__ == "__main__":
    unittest.main()
