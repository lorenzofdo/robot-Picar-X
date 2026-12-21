"""Pruebas sintéticas de evidencia visual de movimiento."""

from __future__ import annotations

import os
import time
import unittest

from robotica.motion_check import Frame, assess_motion


def patterned_frame(width: int, height: int, shift_y: int = 0) -> Frame:
    data = bytearray(width * height * 3)
    for y in range(height):
        source_y = (y - shift_y) % height
        for x in range(width):
            value = (x * 17 + source_y * 31) % 256
            offset = (y * width + x) * 3
            data[offset:offset + 3] = bytes((value, value, value))
    return Frame(bytes(data), width, height)


class MotionCheckTests(unittest.TestCase):
    def test_static_frame_is_not_moving(self) -> None:
        frame = patterned_frame(80, 60)
        evidence = assess_motion(frame, frame)
        self.assertFalse(evidence.moving)
        self.assertEqual(evidence.shift_px, 0)

    def test_shifted_frame_reports_movement(self) -> None:
        evidence = assess_motion(patterned_frame(80, 60), patterned_frame(80, 60, 5))
        self.assertTrue(evidence.moving)
        self.assertAlmostEqual(abs(evidence.shift_px or 0), 5, delta=1)

    def test_incompatible_or_missing_frames_are_doubtful(self) -> None:
        evidence = assess_motion(patterned_frame(8, 8), patterned_frame(9, 8))
        self.assertIsNone(evidence.moving)
        self.assertEqual(evidence.confidence, 0.0)

    def test_320_by_240_stays_within_cpu_budget(self) -> None:
        before, after = patterned_frame(320, 240), patterned_frame(320, 240, 4)
        # Tiempo de CPU del proceso (process_time): no cuenta el tiempo en que otro proceso
        # tiene la CPU, que era lo que hacía fallar la prueba con la suite completa en marcha.
        # Mejor de hasta 15 intentos, parando en cuanto uno cumple: una regresión real hace
        # lentos TODOS los intentos y sigue fallando. Medido el 10-dic: ~9-10 ms en el PC.
        # El límite es 20 ms; en los ejecutores compartidos de CI (variable CI), más lentos
        # que el PC y la Pi 5, se admite el doble.
        budget_s = 0.04 if os.environ.get("CI") else 0.02
        best = float("inf")
        for _ in range(15):
            started = time.process_time()
            assess_motion(before, after)
            best = min(best, time.process_time() - started)
            if best < budget_s:
                break
        self.assertLess(best, budget_s)


if __name__ == "__main__":
    unittest.main()
