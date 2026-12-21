"""El modelo de espacio libre solo puede BLOQUEAR en la visión; jamás autoriza."""

from __future__ import annotations

import tempfile
import time
import unittest
from pathlib import Path

from robotica.camera_grabber import Frame
from robotica.free_space_model import FreeSpaceModel, load_optional, predict_free_space
from robotica.search_vision import SearchPerception

MODEL = FreeSpaceModel(free_mean=(1.0, 0.0), blocked_mean=(0.0, 1.0), bins=2)  # claro=libre, oscuro... ver abajo


def frame(level: int, size: int = 32) -> Frame:
    return Frame(size, size, bytes((level, level, level)) * (size * size))


# bins=2: luma <128 -> bin 0, >=128 -> bin 1. "libre" = todo oscuro-medio; "bloqueado" = todo claro.
def perception(model, level, **kw):  # noqa: ANN001, ANN201
    grab = lambda: frame(level)  # noqa: E731
    p = SearchPerception(grab, None, monotonic=time.monotonic, every=1, free_model=model, **kw)
    p.calibrate()
    return p


class ModelBlocksOnlyTests(unittest.TestCase):
    def test_modelo_seguro_de_bloqueo_bloquea_aunque_la_vision_no_vea_nada(self) -> None:
        p = perception(MODEL, 100)  # referencia de suelo = 100; cuadro actual idéntico: vision libre
        p._grab = lambda: frame(200)  # noqa: SLF001 - ahora el modelo ve «bloqueado» (bin claro)
        p._calibrated = True  # noqa: SLF001
        # la vision de color (referencia 100 vs 200) ya bloquea; forzamos que no con referencia 200
        p._space.calibrate(frame(200))  # noqa: SLF001
        out = p.update(0)
        self.assertTrue(out.vision.blocked)
        self.assertIn("modelo", out.vision.reason)

    def test_modelo_dice_libre_no_autoriza_cuando_la_vision_bloquea(self) -> None:
        p = perception(MODEL, 100)
        p._space.calibrate(frame(40))  # noqa: SLF001 - referencia oscura: el fotograma 100 ya es «no suelo»
        out = p.update(0)  # el modelo ve 100 -> bin 0 -> libre
        self.assertTrue(out.vision.blocked)

    def test_modelo_dice_libre_no_cambia_una_vision_libre(self) -> None:
        out = perception(MODEL, 100).update(0)
        self.assertFalse(out.vision.blocked)
        self.assertNotIn("modelo", out.vision.reason)

    def test_duda_del_modelo_bajo_umbral_no_bloquea(self) -> None:
        near = FreeSpaceModel(free_mean=(0.52, 0.48), blocked_mean=(0.48, 0.52), bins=2)
        p = perception(near, 100)
        p._grab = lambda: frame(200)  # noqa: SLF001
        p._space.calibrate(frame(200))  # noqa: SLF001
        blocked, conf = predict_free_space(frame(200), near)
        self.assertTrue(blocked)
        self.assertLess(conf, 0.6)
        self.assertFalse(p.update(0).vision.blocked)

    def test_sin_modelo_es_el_comportamiento_de_siempre(self) -> None:
        self.assertFalse(perception(None, 100).update(0).vision.blocked)

    def test_modelo_que_falla_se_ignora_y_avisa_una_vez(self) -> None:
        logs: list[str] = []
        p = perception(MODEL, 100, log=logs.append)
        p._model = object()  # noqa: SLF001 - atributos ausentes: AttributeError dentro de predict
        for cycle in range(3):
            self.assertFalse(p.update(cycle).vision.blocked)
        self.assertEqual(sum("espacio libre" in text for text in logs), 1)

    def test_modelo_sin_vision_calibrada_solo_aporta_bloqueo(self) -> None:
        p = SearchPerception(lambda: frame(200), None, monotonic=time.monotonic, every=1, free_model=MODEL)
        out = p.update(0)  # sin calibrate(): vision None, pero el modelo está seguro de bloqueo
        self.assertTrue(out.vision.blocked)
        p2 = SearchPerception(lambda: frame(100), None, monotonic=time.monotonic, every=1, free_model=MODEL)
        self.assertIsNone(p2.update(0).vision)  # modelo dice libre: no inventa visión

    def test_stride_no_cambia_la_decision(self) -> None:
        self.assertEqual(predict_free_space(frame(200), MODEL, 1)[0], predict_free_space(frame(200), MODEL, 7)[0])

    def test_coste_por_fotograma_acotado(self) -> None:
        big = frame(200, 320)
        p = SearchPerception(lambda: big, None, monotonic=time.monotonic, every=1, free_model=MODEL)
        start = time.perf_counter()
        for cycle in range(20):
            p._apply_model(big, None)  # noqa: SLF001
        per_frame_ms = (time.perf_counter() - start) * 1000 / 20
        self.assertLess(per_frame_ms, 25.0)


class LoadOptionalTests(unittest.TestCase):
    def test_ruta_ausente_o_inexistente_da_none_y_avisa_una_vez(self) -> None:
        logs: list[str] = []
        self.assertIsNone(load_optional(None, logs.append))
        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "no_existe.npz"
            self.assertIsNone(load_optional(missing, logs.append))
            self.assertIsNone(load_optional(missing, logs.append))
        self.assertEqual(len(logs), 1)


if __name__ == "__main__":
    unittest.main()
