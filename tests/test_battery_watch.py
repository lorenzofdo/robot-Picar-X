"""Pruebas del vigilante de batería de solo lectura."""

import unittest

from robotica.battery_watch import BatteryLevel, BatteryWatch


class BatteryWatchTests(unittest.TestCase):
    def test_media_movil_y_estado_ok(self) -> None:
        watch = BatteryWatch(window_size=3, low_v=7.0, critical_v=6.6)
        watch.update(7.8)
        state = watch.update(7.6)
        self.assertEqual(state.level, BatteryLevel.OK)
        self.assertEqual(state.average_v, 7.7)

    def test_estado_bajo_y_critico_usan_la_media(self) -> None:
        watch = BatteryWatch(window_size=2, low_v=7.0, critical_v=6.6)
        self.assertEqual(watch.update(6.9).level, BatteryLevel.BAJA)
        self.assertEqual(watch.update(6.2).level, BatteryLevel.CRITICA)

    def test_muestra_invalida_no_falsea_un_estado_permisivo(self) -> None:
        watch = BatteryWatch()
        state = watch.update(None)
        self.assertEqual(state.level, BatteryLevel.SIN_DATO)
        self.assertIsNone(state.average_v)

    def test_rechaza_umbral_incoherente(self) -> None:
        with self.assertRaises(ValueError):
            BatteryWatch(low_v=6.5, critical_v=6.6)


if __name__ == "__main__":
    unittest.main()
