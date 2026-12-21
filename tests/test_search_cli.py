"""Pruebas del lanzador del modo búsqueda: validación, enrutado desde mission_cli y límites."""

from __future__ import annotations

import unittest
from unittest import mock

from robotica import mission_cli, search_cli


class SearchCliTests(unittest.TestCase):
    def parse(self, *argv: str):  # noqa: ANN201
        return search_cli.build_parser().parse_args(list(argv))

    def test_real_exige_ultrasonido_modelo_y_confirmaciones(self) -> None:
        self.assertEqual(search_cli.validate(self.parse()), "ULTRASONIDO_REQUIRED")
        self.assertEqual(search_cli.validate(self.parse("--ultrasonido", "D2:D3")), "MODELO_DIR_REQUIRED")
        args = self.parse("--ultrasonido", "D2:D3", "--modelo-dir", "m")
        self.assertEqual(search_cli.validate(args), "SUPERVISED_PHYSICAL_CONFIRMATION_REQUIRED")

    def test_real_exige_servo_verificado_para_girar(self) -> None:
        args = self.parse("--ultrasonido", "D2:D3", "--modelo-dir", "m", "--cableado-verificado",
                          "--zona-despejada-confirmada", "--interruptor-hat-accesible", "--avance-fisico-supervisado")
        self.assertEqual(search_cli.validate(args), "SEARCH_REQUIRES_VERIFIED_STEERING_SERVO")
        args.servo_verificado = True
        args.calibracion_grises = "g.json"
        self.assertIsNone(search_cli.validate(args))

    def test_simulado_no_exige_nada_fisico_ni_boton_hat(self) -> None:
        self.assertIsNone(search_cli.validate(self.parse("--simulado")))
        self.assertEqual(search_cli.validate(self.parse("--simulado", "--parada-boton-hat")),
                         "SIMULATION_CANNOT_USE_HAT_BUTTON")

    def test_velocidad_tope_y_valores_por_defecto(self) -> None:
        self.assertEqual(self.parse().velocidad, 0.5)
        self.assertEqual(self.parse().busqueda_aviso_max_s, 60.0)
        with self.assertRaises(SystemExit):
            with mock.patch("sys.stderr"):
                self.parse("--velocidad", "0.7")

    def test_sin_vuelta_desactiva_la_vuelta_a_la_salida(self) -> None:
        self.assertTrue(search_cli._search_config(self.parse()).homing.enabled)  # noqa: SLF001
        config = search_cli._search_config(self.parse("--sin-vuelta"))  # noqa: SLF001
        self.assertFalse(config.homing.enabled)  # el fin es FIN:TIEMPO_AGOTADO como antes
        self.assertIsNone(search_cli.validate(self.parse("--simulado", "--sin-vuelta")))

    def test_bateria_sin_dato_desde_el_arranque_solo_cuenta_si_el_preflight_no_se_omitio(self) -> None:
        self.assertTrue(search_cli._search_config(self.parse()).battery_required)  # noqa: SLF001
        omitted = self.parse("--sin-preflight-autorizado-por", "Ana")
        self.assertFalse(search_cli._search_config(omitted).battery_required)  # noqa: SLF001

    def test_mission_cli_enruta_modo_busqueda(self) -> None:
        with mock.patch("robotica.search_cli.main", return_value=0) as search_main:
            self.assertEqual(mission_cli.main(["--modo", "busqueda", "--simulado"]), 0)
            search_main.assert_called_once_with(["--simulado"])
            search_main.reset_mock()
            self.assertEqual(mission_cli.main(["--modo=busqueda", "--velocidad", "0.4"]), 0)
            search_main.assert_called_once_with(["--velocidad", "0.4"])

    def test_otros_modos_no_se_enrutan(self) -> None:
        self.assertIsNone(mission_cli._search_argv(["--modo", "esperar"]))  # noqa: SLF001


if __name__ == "__main__":
    unittest.main()


class SearchCliTelemetryTests(unittest.TestCase):
    def test_flag_telemetria_y_ruta_por_defecto(self) -> None:
        from pathlib import Path

        args = search_cli.build_parser().parse_args(["--simulado"])
        self.assertIsNone(args.telemetria)
        self.assertFalse(args.sin_telemetria)
        path = search_cli._bank_telemetry_path(args, Path("datos"))  # noqa: SLF001
        self.assertEqual(path.parent, Path("datos") / "banco")
        self.assertTrue(path.name.startswith("banco_") and path.suffix == ".jsonl")
        args = search_cli.build_parser().parse_args(["--telemetria", "x.jsonl"])
        self.assertEqual(search_cli._bank_telemetry_path(args, Path("datos")), Path("x.jsonl"))  # noqa: SLF001


class SearchCliRutasOpcionalesTests(unittest.TestCase):
    def parse(self, *argv: str):  # noqa: ANN201
        return search_cli.build_parser().parse_args(["--simulado", *argv])

    def test_sin_rutas_no_cambia_nada(self) -> None:
        args = self.parse()
        self.assertIsNone(args.calibracion_camara)
        self.assertIsNone(args.modelo_espacio_libre)
        self.assertIsNone(search_cli.validate(args))

    def test_rutas_inexistentes_vacias_o_invalidas_se_rechazan_con_mensaje(self) -> None:
        import json
        import tempfile
        from pathlib import Path

        base = Path(tempfile.mkdtemp())
        self.assertEqual(search_cli.validate(self.parse("--calibracion-camara", str(base / "no.json"))),
                         "CALIBRACION_CAMARA_NO_EXISTE")
        self.assertEqual(search_cli.validate(self.parse("--modelo-espacio-libre", str(base))),
                         "MODELO_ESPACIO_LIBRE_NO_EXISTE")
        empty = base / "m.npz"
        empty.write_bytes(b"")
        self.assertEqual(search_cli.validate(self.parse("--modelo-espacio-libre", str(empty))),
                         "MODELO_ESPACIO_LIBRE_TAMANO_INVALIDO")
        bad = base / "c.json"
        bad.write_text("{}", encoding="utf-8")
        self.assertEqual(search_cli.validate(self.parse("--calibracion-camara", str(bad))),
                         "CALIBRACION_CAMARA_INVALIDA")
        bad.write_text(json.dumps({"width": 640, "height": 480, "height_cm": 12.0, "hfov_deg": 62.0,
                                   "vfov_deg": 48.0, "error_medio_cm": 3.0}), encoding="utf-8")
        self.assertIsNone(search_cli.validate(self.parse("--calibracion-camara", str(bad))))
