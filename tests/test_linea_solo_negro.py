"""--linea-solo-negro: con suelos de varios colores solo cuenta como línea lo cercano al negro de la cinta."""

from __future__ import annotations

import unittest

from robotica.grayscale_calibration import (CalibrationError, ChannelCalibration, GrayscaleCalibration,
                                            SurfaceStats, focus_on_black)
from robotica.mission_cli import _parser


def _ch(name: str, floor: float, line: float) -> ChannelCalibration:
    return ChannelCalibration(name, SurfaceStats(floor, 1.0, floor - 2, floor + 2, 20),
                              SurfaceStats(line, 1.0, line - 2, line + 2, 20))


# Valores medidos el 15-12 en clase (suelo blanco / cinta negra).
CAL = GrayscaleCalibration(_ch("A0", 912, 83), _ch("A1", 1225, 113), _ch("A2", 1074, 173))


class SoloNegroTests(unittest.TestCase):
    def test_suelo_gris_cuenta_como_linea_sin_la_opcion(self):
        self.assertEqual(CAL.center.classify(500.0, False), "LINEA")

    def test_suelo_gris_cuenta_como_suelo_con_la_opcion(self):
        focused = focus_on_black(CAL, 0.25)
        self.assertEqual(focused.center.classify(500.0, False), "SUELO")
        self.assertLess(focused.center.position(500.0), 0.5)
        self.assertEqual(focused.center.position(700.0), 0.0)

    def test_la_cinta_negra_sigue_siendo_linea(self):
        focused = focus_on_black(CAL, 0.25)
        for value in (113.0, 245.0):  # cinta calibrada y cinta real de la pista
            self.assertEqual(focused.center.classify(value, False), "LINEA")
            self.assertGreater(focused.center.position(value), 0.5)

    def test_fraccion_05_no_cambia_nada(self):
        same = focus_on_black(CAL, 0.5)
        self.assertAlmostEqual(same.center.threshold, CAL.center.threshold)

    def test_no_modifica_el_original(self):
        focus_on_black(CAL, 0.25)
        self.assertEqual(CAL.center.floor.mean, 1225)

    def test_fraccion_fuera_de_rango(self):
        for bad in (0.05, 0.6, True):
            with self.assertRaises(CalibrationError):
                focus_on_black(CAL, bad)

    def test_opcion_cli(self):
        args = _parser().parse_args(["--modo", "linea", "--linea-solo-negro", "0.25"])
        self.assertEqual(args.linea_solo_negro, 0.25)
        with self.assertRaises(SystemExit):
            _parser().parse_args(["--modo", "linea", "--linea-solo-negro", "0.9"])


if __name__ == "__main__":
    unittest.main()
