"""Pruebas del monitor de progreso (detección de atasco)."""

import math
import unittest

from robotica.progress_monitor import ProgressMonitor, moving_from_frames


def run(monitor, moving, distance, speed=30.0, start=0.0, steps=30, dt=0.1):
    status = None
    for i in range(steps):
        status = monitor.update(start + i * dt, speed, moving, distance(i) if callable(distance) else distance)
    return status


class ProgressMonitorTests(unittest.TestCase):
    def test_atascado_con_votos_estaticos_y_distancia_fija(self) -> None:
        self.assertIs(run(ProgressMonitor(), False, 40.0).stuck, True)

    def test_atascado_sin_distancia(self) -> None:
        self.assertIs(run(ProgressMonitor(), False, None).stuck, True)

    def test_no_decide_antes_de_completar_la_ventana(self) -> None:
        self.assertIsNone(run(ProgressMonitor(), False, 40.0, steps=10).stuck)

    def test_movimiento_visual_no_es_atasco(self) -> None:
        self.assertIs(run(ProgressMonitor(), True, 40.0).stuck, False)

    def test_distancia_variando_no_es_atasco(self) -> None:
        self.assertIs(run(ProgressMonitor(), False, lambda i: 80.0 - i * 2).stuck, False)

    def test_sin_informacion_no_decide(self) -> None:
        self.assertIsNone(run(ProgressMonitor(), None, None).stuck)

    def test_sin_orden_de_avance_no_evalua_y_reinicia(self) -> None:
        m = ProgressMonitor()
        run(m, False, 40.0, steps=20)
        self.assertIsNone(m.update(2.0, 0.0, False, 40.0).stuck)
        self.assertIsNone(m.update(2.1, 30.0, False, 40.0).stuck)  # ventana empieza de nuevo

    def test_reset_reinicia_la_ventana(self) -> None:
        m = ProgressMonitor()
        run(m, False, 40.0, steps=20)
        m.reset()
        self.assertIsNone(m.update(2.1, 30.0, False, 40.0).stuck)

    def test_entradas_raras_no_lanzan(self) -> None:
        m = ProgressMonitor()
        for args in ((math.nan, 30.0, False, 1.0), (0.0, math.nan, False, 1.0), (0.0, None, None, None),
                     (1.0, 30.0, False, math.nan), (2.0, 30.0, False, math.inf), (3.0, "x", 1, "y")):
            self.assertIsNone(m.update(*args).stuck)

    def test_reloj_inyectado(self) -> None:
        t = iter(range(100))
        m = ProgressMonitor(monotonic=lambda: float(next(t)))
        self.assertIsNone(m.update(None, 30.0, False, 40.0).stuck)

    def test_moving_from_frames_sin_datos(self) -> None:
        self.assertIsNone(moving_from_frames(None, None))
        self.assertIsNone(moving_from_frames(object(), object()))


class RuidoDeDistanciaTests(unittest.TestCase):
    def test_ruido_del_eco_sin_avance_es_atasco(self) -> None:
        noisy = lambda i: 40.0 + (6.0 if i % 2 else -6.0)  # noqa: E731 - dispersión 12 cm sin tendencia
        self.assertIs(run(ProgressMonitor(), False, noisy).stuck, True)

    def test_distancia_que_aumenta_no_cuenta_como_avance(self) -> None:
        self.assertIs(run(ProgressMonitor(), False, lambda i: 40.0 + i * 2).stuck, True)


if __name__ == "__main__":
    unittest.main()
