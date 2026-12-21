"""Pruebas de la lógica pura de patrulla (sin hardware)."""

from __future__ import annotations

import json
import unittest
from dataclasses import FrozenInstanceError
from types import SimpleNamespace

from robotica.patrol import (
    BayResult,
    PatrolConfig,
    PatrolSummary,
    PatrolTracker,
    format_patrol_summary,
)


class FakeClock:
    def __init__(self, now: float = 100.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now


def inspection(decision="OK", category="sin_residuo", confidence=0.95, photos=3,
               incident_logged=None, reason=None):
    return SimpleNamespace(decision=decision, category=category, confidence=confidence,
                           photos=photos, incident_logged=incident_logged, reason=reason)


def tracker(bays=3, return_to_exit=False, **config):
    clock = FakeClock()
    tr = PatrolTracker(PatrolConfig(bays=bays, return_to_exit=return_to_exit, **config), clock)
    return tr, clock


class PatrolConfigTests(unittest.TestCase):
    def test_defaults(self):
        config = PatrolConfig(bays=3)
        self.assertEqual((config.bays, config.return_to_exit, config.min_gap_s, config.max_total_s,
                          config.wait_ack_on_incident, config.station_prefix),
                         (3, False, 2.0, 300.0, False, "BAHIA"))

    def test_is_frozen(self):
        with self.assertRaises(FrozenInstanceError):
            PatrolConfig(bays=3).bays = 4

    def test_invalid_values_are_rejected(self):
        bad = [dict(bays=0), dict(bays=10), dict(bays=True), dict(bays=2.0), dict(bays=None),
               dict(bays=3, min_gap_s=0.4), dict(bays=3, min_gap_s=30.1),
               dict(bays=3, min_gap_s=float("nan")),
               dict(bays=3, max_total_s=29.0), dict(bays=3, max_total_s=1801.0),
               dict(bays=3, return_to_exit="si"), dict(bays=3, wait_ack_on_incident=1),
               dict(bays=3, station_prefix=""), dict(bays=3, station_prefix=None)]
        for kwargs in bad:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                PatrolConfig(**kwargs)

    def test_boundaries_are_accepted(self):
        PatrolConfig(bays=1, min_gap_s=0.5, max_total_s=30)
        PatrolConfig(bays=9, min_gap_s=30, max_total_s=1800)


class TrackerTests(unittest.TestCase):
    def test_station_ids(self):
        tr, _ = tracker()
        self.assertEqual(tr.station_id(1), "BAHIA-1")
        self.assertEqual(tr.station_id(3), "BAHIA-3")
        tr2, _ = tracker(station_prefix="ZONA")
        self.assertEqual(tr2.station_id(2), "ZONA-2")
        for bad in (0, 4, True, "1"):
            with self.assertRaises(ValueError):
                tr.station_id(bad)

    def test_clean_bay_result(self):
        tr, _ = tracker()
        tr.begin()
        result = tr.bay_done(1, inspection(incident_logged=None), 9.8, 4.1)
        self.assertEqual((result.n, result.station_id, result.decision, result.photos),
                         (1, "BAHIA-1", "OK", 3))
        self.assertAlmostEqual(result.total_s, 13.9)

    def test_incident_bay_result(self):
        tr, _ = tracker()
        tr.begin()
        result = tr.bay_done(1, inspection("INCIDENCIA", "plastico", 0.93, 3, True, "RESIDUO"), 8.2, 4.3)
        self.assertEqual((result.decision, result.category, result.confidence, result.incident_logged,
                          result.reason), ("INCIDENCIA", "plastico", 0.93, True, "RESIDUO"))

    def test_tolerates_enum_like_decision_unknown_and_missing_attributes(self):
        tr, _ = tracker()
        tr.begin()
        enum_like = SimpleNamespace(value="OK")
        self.assertEqual(tr.bay_done(1, SimpleNamespace(decision=enum_like), 1, 1).decision, "OK")
        unknown = SimpleNamespace(decision=SimpleNamespace(value="UNKNOWN"))
        self.assertEqual(tr.bay_done(2, unknown, 1, 1).decision, "DESCONOCIDA")
        none_result = tr.bay_done(3, None, 1, 1)
        self.assertEqual((none_result.decision, none_result.photos, none_result.category),
                         ("DESCONOCIDA", 0, None))

    def test_photos_accepts_sequences(self):
        tr, _ = tracker()
        tr.begin()
        self.assertEqual(tr.bay_done(1, inspection(photos=("a", "b")), 1, 1).photos, 2)

    def test_invalid_bay_done_arguments(self):
        tr, _ = tracker()
        tr.begin()
        tr.bay_done(1, inspection(), 1, 1)
        for args in ((1, inspection(), 1, 1), (4, inspection(), 1, 1), (2, inspection(), -1, 1),
                     (2, inspection(), 1, float("nan")), (2, inspection(), "x", 1)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                tr.bay_done(*args)

    def test_aggregates(self):
        tr, clock = tracker()
        tr.begin()
        tr.bay_done(1, inspection(), 9.8, 4.1)
        tr.bay_done(2, inspection("INCIDENCIA", "plastico", 0.9), 8.2, 4.3)
        tr.bay_done(3, inspection("INCIDENCIA", "metal", 0.8), 8.0, 4.0)
        clock.now += 71.4
        summary = tr.finish("COMPLETA")
        self.assertEqual((summary.clean, summary.incidents, summary.reviewed), (1, 2, 3))
        self.assertEqual(summary.wastes, ("plastico", "metal"))
        self.assertAlmostEqual(summary.total_s, 71.4)

    def test_wastes_exclude_clean_category_and_unknown(self):
        tr, _ = tracker()
        tr.begin()
        tr.bay_done(1, inspection("INCIDENCIA", "sin_residuo"), 1, 1)
        tr.bay_done(2, inspection("INCIDENCIA", None), 1, 1)
        tr.bay_done(3, inspection("UNKNOWN", "plastico"), 1, 1)
        self.assertEqual(tr.summary().wastes, ())

    def test_in_progress_summary_then_complete(self):
        tr, clock = tracker(bays=1)
        tr.begin()
        clock.now += 5
        running = tr.summary()
        self.assertEqual((running.estado, running.motivo, running.planned), ("EN_CURSO", None, 1))
        self.assertAlmostEqual(running.total_s, 5.0)
        tr.bay_done(1, inspection(), 2, 2)
        done = tr.finish("COMPLETA")
        self.assertEqual((done.estado, done.motivo), ("COMPLETA", None))
        clock.now += 50
        self.assertEqual(tr.summary().total_s, done.total_s)  # congelado

    def test_interrupted_keeps_reason_and_partial_results(self):
        tr, _ = tracker()
        tr.begin()
        tr.bay_done(1, inspection(), 1, 1)
        summary = tr.finish("LINE_NOT_SEEN_TIMEOUT")
        self.assertEqual((summary.estado, summary.motivo, summary.reviewed),
                         ("INTERRUMPIDA", "LINE_NOT_SEEN_TIMEOUT", 1))

    def test_complete_claim_with_missing_bays_is_interrupted(self):
        tr, _ = tracker()
        tr.begin()
        tr.bay_done(1, inspection(), 1, 1)
        self.assertEqual(tr.finish("COMPLETA").estado, "INTERRUMPIDA")

    def test_exit_required_for_complete_when_return_to_exit(self):
        tr, _ = tracker(bays=1, return_to_exit=True)
        tr.begin()
        tr.bay_done(1, inspection(), 1, 1)
        self.assertFalse(tr.summary().exit_reached)
        tr.exit_reached(9.0)
        summary = tr.finish("COMPLETA")
        self.assertEqual((summary.estado, summary.exit_reached, summary.return_to_exit),
                         ("COMPLETA", True, True))
        tr2, _ = tracker(bays=1, return_to_exit=True)
        tr2.begin()
        tr2.bay_done(1, inspection(), 1, 1)
        self.assertEqual(tr2.finish("COMPLETA").estado, "INTERRUMPIDA")

    def test_empty_outcome_is_interrupted_with_a_reason(self):
        tr, _ = tracker()
        tr.begin()
        self.assertEqual(tr.finish("").estado, "INTERRUMPIDA")
        self.assertTrue(tr.summary().motivo)

    def test_begin_resets_previous_patrol(self):
        tr, _ = tracker(bays=1)
        tr.begin()
        tr.bay_done(1, inspection(), 1, 1)
        tr.finish("COMPLETA")
        tr.begin()
        self.assertEqual((tr.summary().estado, tr.summary().reviewed), ("EN_CURSO", 0))

    def test_leg_started_returns_monotonic_time(self):
        tr, clock = tracker()
        tr.begin()
        clock.now += 3
        self.assertEqual(tr.leg_started(), clock.now)


class ToDictTests(unittest.TestCase):
    def test_summary_dict_contract_and_json(self):
        tr, clock = tracker(bays=2, return_to_exit=True)
        tr.begin()
        tr.bay_done(1, inspection(), 9.8, 4.1)
        tr.bay_done(2, inspection("INCIDENCIA", "plastico", 0.93, 3, True), 8.2, 4.3)
        tr.exit_reached(9.0)
        clock.now += 40
        data = tr.finish("COMPLETA").to_dict()
        self.assertEqual(set(data), {"estado", "motivo", "bahias_previstas", "bahias_revisadas", "limpias",
                                     "incidencias", "residuos", "volver_salida", "salida_alcanzada",
                                     "salida_trayecto_s", "total_s", "bahias"})
        self.assertEqual(data["salida_trayecto_s"], 9.0)
        self.assertEqual((data["limpias"], data["incidencias"], data["residuos"]), (1, 1, ["plastico"]))
        self.assertEqual(set(data["bahias"][1]), {"n", "id", "decision", "categoria", "confianza", "fotos",
                                                  "incidencia_registrada", "trayecto_s", "inspeccion_s",
                                                  "total_s", "motivo"})
        self.assertEqual(data["bahias"][1]["id"], "BAHIA-2")
        self.assertEqual(json.loads(json.dumps(data)), data)

    def test_empty_running_summary_is_json_serialisable(self):
        tr, _ = tracker()
        tr.begin()
        data = tr.summary().to_dict()
        self.assertEqual(data["bahias"], [])
        json.dumps(data)

    def test_bay_result_to_dict_and_frozen(self):
        result = BayResult(1, "BAHIA-1", "OK", "sin_residuo", 0.9, 3, None, None, 1.0, 2.0, 3.0)
        self.assertIsNone(result.to_dict()["incidencia_registrada"])
        with self.assertRaises(FrozenInstanceError):
            result.n = 2


class FormatTests(unittest.TestCase):
    def _full(self):
        tr, clock = tracker(bays=3, return_to_exit=True)
        tr.begin()
        tr.bay_done(1, inspection(), 9.8, 4.1)
        tr.bay_done(2, inspection("INCIDENCIA", "plastico", 0.93), 8.2, 4.3)
        tr.bay_done(3, inspection(), 9.0, 4.0)
        tr.exit_reached(9.0)
        clock.now += 71.4
        return tr.finish("COMPLETA")

    def test_complete_with_exit_matches_expected_text(self):
        lines = format_patrol_summary(self._full()).splitlines()
        self.assertEqual(lines[0], "PATRULLA COMPLETA: 3/3 bahías · 1 con residuos · salida alcanzada · 71,4 s")
        self.assertEqual(lines[1], "  BAHIA-1  LIMPIA      trayecto 9,8 s   inspección 4,1 s")
        self.assertEqual(lines[2], "  BAHIA-2  INCIDENCIA  plastico (0,93)  trayecto 8,2 s   inspección 4,3 s")
        self.assertEqual(lines[4], "  SALIDA   alcanzada   trayecto 9,0 s")

    def test_without_exit_has_no_exit_text_and_singular_bay(self):
        tr, clock = tracker(bays=1)
        tr.begin()
        tr.bay_done(1, inspection(), 9.8, 4.1)
        clock.now += 14
        text = format_patrol_summary(tr.finish("COMPLETA"))
        self.assertIn("PATRULLA COMPLETA: 1/1 bahía · 0 con residuos · 14,0 s", text)
        self.assertNotIn("salida", text.lower())

    def test_interrupted_shows_reason_and_exit_not_reached(self):
        tr, clock = tracker(bays=3, return_to_exit=True)
        tr.begin()
        tr.bay_done(1, inspection(), 9.8, 4.1)
        clock.now += 20
        text = format_patrol_summary(tr.finish("LINE_NOT_SEEN_TIMEOUT"))
        self.assertTrue(text.startswith("PATRULLA INTERRUMPIDA (LINE_NOT_SEEN_TIMEOUT): 1/3 bahías"))
        self.assertIn("salida no alcanzada", text.splitlines()[0])

    def test_unknown_bay_and_default_summary(self):
        tr, _ = tracker(bays=1)
        tr.begin()
        tr.bay_done(1, None, 1, 1)
        self.assertIn("DESCONOCIDA", format_patrol_summary(tr.finish("COMPLETA")))
        self.assertIn("PATRULLA", format_patrol_summary(PatrolSummary()))


if __name__ == "__main__":
    unittest.main()
