"""Pruebas sintéticas de candidatos visuales sin IA."""

import time
import unittest

from robotica.blob_candidates import find_candidates
from robotica.camera_grabber import Frame


def frame(width: int, height: int, background: tuple[int, int, int], boxes=()) -> Frame:
    data = bytearray(background * (width * height))
    for x0, y0, x1, y1, color in boxes:
        for y in range(y0, y1):
            for x in range(x0, x1):
                offset = (y * width + x) * 3
                data[offset:offset + 3] = bytes(color)
    return Frame(width, height, bytes(data))


class BlobCandidatesTests(unittest.TestCase):
    def test_detecta_papel_claro_y_lata_de_color(self) -> None:
        image = frame(80, 60, (100, 100, 100), [(10, 10, 30, 30, (240, 240, 240)),
                                                  (45, 15, 65, 35, (220, 40, 30))])
        candidates = find_candidates(image, step=2, min_area_px=20)
        self.assertGreaterEqual(len(candidates), 2)
        self.assertTrue(any(candidate.x <= 10 <= candidate.x + candidate.width for candidate in candidates))

    def test_filtra_sombra_y_baldosas(self) -> None:
        shadow = frame(80, 60, (120, 120, 120), [(20, 10, 50, 30, (60, 60, 60))])
        tiles = frame(80, 60, (120, 120, 120), [(x, y, x + 8, y + 8, (130, 130, 130))
                                                  for x in range(0, 80, 16) for y in range(0, 60, 16)])
        self.assertEqual(find_candidates(shadow, step=2, min_area_px=20), ())
        self.assertEqual(find_candidates(tiles, step=2, min_area_px=20), ())

    def test_detecta_objeto_oscuro_pero_no_sombra_suave(self) -> None:
        dark = frame(80, 60, (120, 120, 120), [(20, 10, 40, 30, (15, 15, 15))])
        found = find_candidates(dark, step=2, min_area_px=20)
        self.assertEqual(len(found), 1)
        self.assertTrue(found[0].x <= 20 <= found[0].x + found[0].width)

    def test_320x240_es_rapido(self) -> None:
        image = frame(320, 240, (110, 110, 110), [(140, 100, 180, 140, (240, 30, 20))])
        started = time.perf_counter()
        find_candidates(image)
        self.assertLess(time.perf_counter() - started, 0.08)


if __name__ == "__main__":
    unittest.main()
