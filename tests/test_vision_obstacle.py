"""Pruebas del espacio libre por cámara con fotogramas sintéticos."""

from __future__ import annotations

import time
import unittest

from robotica.camera_grabber import Frame
from robotica.vision_obstacle import VisionFreeSpace

W, H = 320, 240
FLOOR = (150, 140, 130)
OBJECT = (30, 160, 40)


def make_frame(x_range: tuple[int, int] | None = None, color: tuple[int, int, int] = OBJECT,
               floor: tuple[int, int, int] = FLOOR, width: int = W, height: int = H,
               y_from: int = 0) -> Frame:
    row = bytearray(bytes(floor) * width)
    if x_range is not None:
        x0, x1 = x_range
        row[x0 * 3:x1 * 3] = bytes(color) * (x1 - x0)
    blank = bytes(bytes(floor) * width)
    rows = [bytes(row) if y >= y_from else blank for y in range(height)]
    return Frame(width, height, b"".join(rows))


def calibrated() -> VisionFreeSpace:
    vision = VisionFreeSpace()
    vision.calibrate(make_frame())
    return vision


class VisionFreeSpaceTests(unittest.TestCase):
    def test_suelo_uniforme_esta_libre(self) -> None:
        result = calibrated().assess(make_frame())
        self.assertIs(result.blocked, False)
        self.assertLess(result.score, 0.1)

    def test_objeto_en_el_centro_bloquea(self) -> None:
        result = calibrated().assess(make_frame((100, 220)))
        self.assertIs(result.blocked, True)
        self.assertGreater(result.score, 0.5)

    def test_objeto_a_la_izquierda_sugiere_derecha(self) -> None:
        result = calibrated().assess(make_frame((0, 100)))
        self.assertEqual(result.side_hint, "DERECHA")
        self.assertIs(result.blocked, False)

    def test_objeto_a_la_derecha_sugiere_izquierda(self) -> None:
        result = calibrated().assess(make_frame((220, 320)))
        self.assertEqual(result.side_hint, "IZQUIERDA")

    def test_centro_bloqueado_sugiere_lado_mas_libre(self) -> None:
        result = calibrated().assess(make_frame((0, 200)))
        self.assertIs(result.blocked, True)
        self.assertEqual(result.side_hint, "DERECHA")

    def test_objeto_fuera_de_la_franja_no_cuenta(self) -> None:
        # solo ocupa la parte alta del fotograma
        frame = make_frame((100, 220))
        top = make_frame()
        rows = frame.rgb[: 100 * W * 3] + top.rgb[100 * W * 3:]
        self.assertIs(calibrated().assess(Frame(W, H, rows)).blocked, False)

    def test_sin_referencia_no_concluyente(self) -> None:
        result = VisionFreeSpace().assess(make_frame())
        self.assertIsNone(result.blocked)
        self.assertIn("referencia", result.reason)

    def test_oscuro_no_concluyente(self) -> None:
        result = calibrated().assess(make_frame(floor=(5, 5, 5)))
        self.assertIsNone(result.blocked)

    def test_saturado_no_concluyente(self) -> None:
        result = calibrated().assess(make_frame(floor=(255, 255, 250)))
        self.assertIsNone(result.blocked)

    def test_tamano_distinto_no_concluyente(self) -> None:
        result = calibrated().assess(make_frame(width=160, height=120))
        self.assertIsNone(result.blocked)

    def test_calibrar_con_fotograma_oscuro_se_rechaza(self) -> None:
        vision = VisionFreeSpace()
        with self.assertRaises(ValueError):
            vision.calibrate(make_frame(floor=(3, 3, 3)))

    def test_es_rapido(self) -> None:
        vision = calibrated()
        frame = make_frame((100, 220))
        start = time.perf_counter()
        for _ in range(10):
            vision.assess(frame)
        per_call_ms = (time.perf_counter() - start) * 100
        self.assertLess(per_call_ms, 40.0)  # holgado para CI en PC; objetivo < 10 ms en Pi 5


if __name__ == "__main__":
    unittest.main()
