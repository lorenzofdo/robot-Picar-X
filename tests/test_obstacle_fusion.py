"""Pruebas del filtro de ultrasonido y la fusión de obstáculos."""

from __future__ import annotations

import unittest

from robotica.obstacle_fusion import RangeFilter, fuse
from robotica.vision_obstacle import VisionAssessment

INVALIDS = (None, float("nan"), float("inf"), float("-inf"), True, 1.0, 301.0, -5.0, "12")


class FakeClock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def make_filter(**kwargs: object) -> tuple[RangeFilter, FakeClock]:
    clock = FakeClock()
    return RangeFilter(monotonic=clock, **kwargs), clock  # type: ignore[arg-type]


class RangeFilterTests(unittest.TestCase):
    def test_primera_lectura_valida_es_ok(self) -> None:
        flt, _ = make_filter()
        est = flt.update(50.0)
        self.assertEqual((est.cm, est.quality, est.invalid_streak), (50.0, "OK", 0))

    def test_mediana_en_ventana(self) -> None:
        flt, _ = make_filter(window=3)
        for value in (50.0, 52.0, 54.0):
            est = flt.update(value)
        self.assertEqual(est.cm, 52.0)

    def test_sin_lecturas_es_sin_dato(self) -> None:
        flt, _ = make_filter()
        est = flt.update(None)
        self.assertEqual((est.cm, est.quality, est.invalid_streak), (None, "SIN_DATO", 1))

    def test_invalidas_no_se_aceptan(self) -> None:
        for bad in INVALIDS:
            with self.subTest(bad=bad):
                flt, _ = make_filter()
                est = flt.update(bad)  # type: ignore[arg-type]
                self.assertEqual(est.quality, "SIN_DATO")
                self.assertIsNone(est.cm)

    def test_retencion_y_expiracion(self) -> None:
        flt, clock = make_filter(hold_s=0.6)
        flt.update(80.0)
        clock.now += 0.3
        held = flt.update(None)
        self.assertEqual((held.cm, held.quality, held.invalid_streak), (80.0, "RETENIDA", 1))
        clock.now += 0.4  # 0.7 s desde la última válida
        gone = flt.update(float("nan"))
        self.assertEqual((gone.cm, gone.quality, gone.invalid_streak), (None, "SIN_DATO", 2))

    def test_racha_de_invalidas_y_reinicio(self) -> None:
        flt, clock = make_filter()
        flt.update(80.0)
        for expected in (1, 2, 3, 4):
            clock.now += 0.5
            self.assertEqual(flt.update(None).invalid_streak, expected)
        self.assertEqual(flt.update(70.0).invalid_streak, 0)

    def test_pico_aislado_se_ignora(self) -> None:
        flt, _ = make_filter(max_jump_cm=60.0)
        for _ in range(3):
            flt.update(100.0)
        est = flt.update(10.0)  # salto de 90 cm sin confirmar
        self.assertEqual(est.cm, 100.0)
        est = flt.update(100.0)
        self.assertEqual((est.cm, est.quality), (100.0, "OK"))

    def test_salto_confirmado_se_acepta(self) -> None:
        flt, _ = make_filter(max_jump_cm=60.0)
        for _ in range(3):
            flt.update(100.0)
        flt.update(10.0)
        est = flt.update(12.0)
        self.assertEqual(est.quality, "OK")
        self.assertLessEqual(est.cm, 12.0)

    def test_rafaga_invalida_tras_valida_no_inventa_libre(self) -> None:
        flt, clock = make_filter()
        flt.update(30.0)
        for _ in range(5):
            clock.now += 0.5
            est = flt.update(None)
        self.assertIsNone(est.cm)
        self.assertEqual(est.quality, "SIN_DATO")


def vision(blocked: bool | None, side: str | None = None) -> VisionAssessment:
    return VisionAssessment(blocked=blocked, score=1.0 if blocked else 0.0, side_hint=side, reason="t")


def estimate(cm: float | None, quality: str = "OK"):  # noqa: ANN201
    from robotica.obstacle_fusion import RangeEstimate
    return RangeEstimate(cm=cm, quality=quality, invalid_streak=0)


class FuseTests(unittest.TestCase):
    def test_precipicio_bloquea(self) -> None:
        view = fuse(estimate(200.0), vision(False), "CLIFF")
        self.assertEqual((view.verdict, view.speed_factor), ("BLOQUEADO", 0.0))

    def test_ultrasonido_cerca_bloquea(self) -> None:
        self.assertEqual(fuse(estimate(15.0), None, None).verdict, "BLOQUEADO")

    def test_ultrasonido_medio_es_lento_proporcional(self) -> None:
        near = fuse(estimate(25.0), None, None)
        far = fuse(estimate(40.0), None, None)
        self.assertEqual(near.verdict, "LENTO")
        self.assertLess(near.speed_factor, far.speed_factor)
        self.assertTrue(0.0 < near.speed_factor < far.speed_factor < 1.0)

    def test_ultrasonido_lejos_y_vision_libre_es_libre(self) -> None:
        view = fuse(estimate(150.0), vision(False), None)
        self.assertEqual((view.verdict, view.speed_factor), ("LIBRE", 1.0))

    def test_retenida_reduce_factor(self) -> None:
        view = fuse(estimate(150.0, "RETENIDA"), None, None)
        self.assertAlmostEqual(view.speed_factor, 0.7)
        self.assertEqual(view.range_quality, "RETENIDA")

    def test_retenida_cerca_bloquea(self) -> None:
        self.assertEqual(fuse(estimate(10.0, "RETENIDA"), None, None).verdict, "BLOQUEADO")

    def test_sin_dato_manda_la_vision(self) -> None:
        sin = estimate(None, "SIN_DATO")
        blocked = fuse(sin, vision(True), None)
        self.assertEqual((blocked.verdict, blocked.speed_factor), ("LENTO", 0.2))  # no frena en seco
        free = fuse(sin, vision(False), None)
        self.assertEqual((free.verdict, free.speed_factor), ("LENTO", 0.5))
        unk = fuse(sin, vision(None), None)
        self.assertEqual((unk.verdict, unk.speed_factor), ("LENTO", 0.3))

    def test_nunca_libre_sin_sensores(self) -> None:
        view = fuse(estimate(None, "SIN_DATO"), None, None)
        self.assertEqual((view.verdict, view.speed_factor), ("LENTO", 0.3))

    def test_vision_bloqueada_con_ultrasonido_lejos_es_lento(self) -> None:
        view = fuse(estimate(200.0), vision(True), None)
        self.assertEqual(view.verdict, "LENTO")
        self.assertAlmostEqual(view.speed_factor, 0.4)

    def test_vista_conserva_datos(self) -> None:
        v = vision(False)
        view = fuse(estimate(100.0), v, None)
        self.assertEqual((view.distance_cm, view.vision, view.cliff), (100.0, v, None))
        self.assertTrue(view.reason)


if __name__ == "__main__":
    unittest.main()
