"""Inspección en la bahía con varias fotos: votación, registro e informe sin hardware ni red."""

import socket
import tempfile
import unittest
from datetime import datetime, timedelta, timezone
from functools import partial
from pathlib import Path

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.external_report import build_report_request
from robotica.incident_log import IncidentLog
from robotica.local_inference import LocalInferenceResult
from robotica.sensor_ids import ULTRASONIC_FRONT
from robotica.station_inspection import StationInspection, inspect_station

NOW = datetime(2026, 11, 23, 10, 0, tzinfo=timezone.utc)


def segment(marker: int, payload: bytes) -> bytes:
    return bytes([0xFF, marker]) + (len(payload) + 2).to_bytes(2, "big") + payload


def jpeg() -> bytes:
    sof = segment(0xC0, bytes([8]) + (480).to_bytes(2, "big") + (640).to_bytes(2, "big") + bytes([1, 1, 0x11, 0]))
    sos = segment(0xDA, bytes([1, 1, 0, 0, 63, 0]))
    return b"\xff\xd8" + sof + sos + b"\x55" * 2048 + b"\xff\xd9"


def clean(conf=0.95, latency=10.0):
    return LocalInferenceResult("OK", conf, latency, "CLASSIFIED", category="sin_residuo", can_report_ok=True)


def waste(category="plastico", conf=0.9, latency=10.0):
    return LocalInferenceResult("INCIDENCIA", conf, latency, "WASTE_DETECTED", category=category,
                                can_report_ok=True, model_sha256="abc123")


def low(conf=0.4):
    return LocalInferenceResult("INCIDENCIA", conf, 10.0, "LOW_CONFIDENCE", category="plastico", can_report_ok=True)


class Rig:
    """Captura y clasificador falsos: la foto i devuelve la salida i-ésima."""

    def __init__(self, folder: Path, outputs, captures_fail=()):
        self.folder, self.outputs, self.captures_fail = folder, list(outputs), set(captures_fail)
        self.captured = 0
        self._retrying = False  # la captura se reintenta una vez: un fallo «de la foto» son dos llamadas seguidas
        self.waits: list[float] = []

    def capture(self):
        index = self.captured
        self.captured += 1
        if index in self.captures_fail:
            if not self._retrying:
                self._retrying = True
                self.captured -= 1  # mismo índice de foto en el reintento
            else:
                self._retrying = False
            return None
        path = self.folder / f"f{index}.jpg"
        path.write_bytes(jpeg())
        return path

    def classify(self, path):
        index = int(Path(path).stem[1:])
        output = self.outputs[index]
        if isinstance(output, Exception):
            raise output
        return output

    def run(self, **kwargs):
        params = dict(capture=self.capture, classify=self.classify, wait=self.waits.append,
                      clock=lambda: NOW, station_id="PL-003", min_confidence=0.7)
        params.update(kwargs)
        return inspect_station(**params)


class StationInspectionTests(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.addCleanup(self._dir.cleanup)
        self.folder = Path(self._dir.name)

    def rig(self, outputs, **kw):
        return Rig(self.folder, outputs, **kw)

    def test_all_clean_is_ok(self):
        rig = self.rig([clean(0.9, 5), clean(1.0, 6), clean(0.8, 7)])
        result = rig.run()
        self.assertEqual(("OK", "sin_residuo", "ALL_CLEAN"), (result.decision, result.category, result.reason))
        self.assertAlmostEqual(0.9, result.confidence)
        self.assertAlmostEqual(18.0, result.latency_ms)
        self.assertEqual((5, 6, 7), tuple(int(x) for x in result.photo_latencies_ms))
        self.assertEqual(3, len(result.photos))
        self.assertTrue(result.can_report_ok)
        self.assertEqual([0.3, 0.3], rig.waits)

    def test_one_waste_is_incidencia_with_category(self):
        result = self.rig([clean(), waste("metal", 0.85), clean()]).run()
        self.assertEqual("INCIDENCIA", result.decision)
        self.assertEqual("metal", result.category)
        self.assertEqual("DISAGREEMENT", result.reason)
        self.assertTrue(result.photo.endswith("f1.jpg"))

    def test_all_waste_most_voted_category_and_mean_confidence(self):
        result = self.rig([waste("vidrio", 0.99), waste("plastico", 0.8), waste("plastico", 0.9)]).run()
        self.assertEqual(("INCIDENCIA", "plastico", "WASTE_DETECTED"),
                         (result.decision, result.category, result.reason))
        self.assertAlmostEqual(0.85, result.confidence)
        self.assertTrue(result.photo.endswith("f2.jpg"))

    def test_tie_broken_by_mean_confidence(self):
        result = self.rig([waste("vidrio", 0.95), waste("plastico", 0.8)]).run(photos=2)
        self.assertEqual("vidrio", result.category)

    def test_low_confidence_is_incidencia(self):
        result = self.rig([clean(), low(), clean()]).run()
        self.assertEqual(("INCIDENCIA", "UNCERTAIN"), (result.decision, result.reason))
        self.assertIsNone(result.category)

    def test_clean_below_threshold_is_uncertain(self):
        result = self.rig([clean(0.6), clean(), clean()]).run()
        self.assertEqual(("INCIDENCIA", "UNCERTAIN"), (result.decision, result.reason))

    def test_one_failed_capture_of_three_is_incidencia(self):
        result = self.rig([clean(), clean(), clean()], captures_fail={1}).run()  # f0 y f2 se clasifican
        self.assertEqual(("INCIDENCIA", "CAPTURE_FAILED"), (result.decision, result.reason))
        self.assertEqual(2, len(result.photos))

    def test_two_failed_captures_of_three_is_insufficient(self):
        result = self.rig([clean(), clean(), clean()], captures_fail={1, 2}).run()
        self.assertEqual(("INCIDENCIA", "INSUFFICIENT_PHOTOS"), (result.decision, result.reason))
        self.assertEqual(1, len(result.photos))

    def test_all_captures_fail(self):
        result = self.rig([], captures_fail={0, 1, 2}).run()
        self.assertEqual(("INCIDENCIA", "INSUFFICIENT_PHOTOS", None, ()),
                         (result.decision, result.reason, result.photo, result.photos))

    def test_capture_exception_counts_as_failed_photo(self):
        def boom():
            raise OSError("camara")
        result = self.rig([]).run(capture=boom)
        self.assertEqual("INCIDENCIA", result.decision)
        self.assertTrue(result.votes[0].reason.startswith("CAPTURE_ERROR:OSError"))

    def test_capture_error_includes_shortened_cause(self):
        def boom():
            raise RuntimeError("Pipeline handler in use\n" + "x" * 200)
        result = self.rig([]).run(capture=boom)
        reason = result.votes[0].reason
        self.assertTrue(reason.startswith("CAPTURE_ERROR:RuntimeError: Pipeline handler in use x"))
        self.assertLessEqual(len(reason) - len("CAPTURE_ERROR:RuntimeError: "), 80)

    def test_capture_error_cause_reaches_final_reason_when_photos_suffice(self):
        calls = {"n": 0}
        rig = self.rig([clean(), clean()])

        def flaky():
            calls["n"] += 1
            if calls["n"] in (2, 3):  # falla la captura y también su reintento
                raise OSError("camara ocupada")
            return rig.capture()
        result = rig.run(capture=flaky)
        self.assertEqual("CAPTURE_ERROR:OSError: camara ocupada", result.reason)

    def test_classifier_exception_is_model_error(self):
        result = self.rig([clean(), RuntimeError("x"), clean()]).run()
        self.assertEqual(("INCIDENCIA", "MODEL_ERROR"), (result.decision, result.reason))
        self.assertEqual("MODEL_ERROR:RuntimeError", result.votes[1].reason)

    def test_classifier_failure_results_are_invalid_photos(self):
        fail = LocalInferenceResult("INCIDENCIA", 0.0, 1.0, "TIMEOUT")
        result = self.rig([fail, fail, clean()]).run()
        self.assertEqual("INSUFFICIENT_PHOTOS", result.reason)

    def test_garbage_classifier_output_is_incidencia(self):
        result = self.rig([object(), None, "OK"]).run()
        self.assertEqual("INCIDENCIA", result.decision)

    def test_model_without_clean_class_never_ok(self):
        no_clean = LocalInferenceResult("OK", 0.9, 1.0, "CLASSIFIED", category="sin_residuo", can_report_ok=False)
        result = self.rig([no_clean] * 3).run()
        self.assertEqual("INCIDENCIA", result.decision)

    def test_legacy_model_ok_and_incidencia(self):
        ok = LocalInferenceResult("OK", 0.9, 1.0, "CLASSIFIED", can_report_ok=True)
        bad = LocalInferenceResult("INCIDENCIA", 0.9, 1.0, "CLASSIFIED", can_report_ok=True)
        self.assertEqual("OK", self.rig([ok] * 3).run().decision)
        result = self.rig([ok, bad, ok]).run()
        self.assertEqual(("INCIDENCIA", None), (result.decision, result.category))

    def test_photos_limits_are_clamped(self):
        rig = self.rig([clean()] * 5)
        self.assertEqual(5, len(rig.run(photos=99).photos))
        rig = self.rig([clean()])
        result = rig.run(photos=0)
        self.assertEqual((1, "OK"), (len(result.photos), result.decision))  # 0 -> 1 foto
        rig = self.rig([clean()] * 3)
        self.assertEqual(3, len(rig.run(photos="x").photos))
        self.assertEqual(1, self.rig([clean()]).run(photos=1).photos_requested)
        self.assertEqual(5, self.rig([clean()] * 5).run(photos=5).photos_requested)

    def test_invalid_config_is_incidencia(self):
        for bad in (0, 1.5, float("nan"), "x", None):
            result = self.rig([clean()] * 3).run(min_confidence=bad)
            self.assertEqual(("INCIDENCIA", "INVALID_CONFIG"), (result.decision, result.reason))

    def test_wait_failure_and_bad_clock_do_not_raise(self):
        def bad_wait(_):
            raise RuntimeError("w")
        def bad_clock():
            raise RuntimeError("c")
        result = self.rig([clean()] * 3).run(wait=bad_wait, clock=bad_clock)
        self.assertEqual("OK", result.decision)

    def test_never_raises_with_none_hooks(self):
        result = inspect_station(capture=None, classify=None, station_id=None)
        self.assertEqual("INCIDENCIA", result.decision)

    def test_compatibility_attributes_and_to_dict(self):
        result = self.rig([clean()] * 3).run()
        for name in ("decision", "category", "confidence", "latency_ms", "reason"):
            self.assertTrue(hasattr(result, name))
        data = result.to_dict()
        self.assertEqual(3, len(data["votes"]))
        self.assertEqual("OK", data["decision"])
        self.assertIsInstance(result, StationInspection)
        with self.assertRaises(Exception):
            result.decision = "INCIDENCIA"

    # --- registro de incidencias ---

    def test_incident_logged_only_on_incidencia_with_data(self):
        calls = []

        def fake_log(**kwargs):
            calls.append(kwargs)
            return type("R", (), {"ok": True, "reason": "ok", "incident": None})()

        self.rig([clean()] * 3).run(log_incident=fake_log)
        self.assertEqual([], calls)
        result = self.rig([clean(), waste("vidrio", 0.88), clean()]).run(log_incident=fake_log)
        self.assertEqual(1, len(calls))
        call = calls[0]
        self.assertEqual(("INCIDENCIA", "vidrio", "PL-003", "DISAGREEMENT", NOW),
                         (call["decision"], call["category"], call["station_id"], call["reason"], call["now"]))
        self.assertAlmostEqual(0.88, call["confidence"])
        self.assertEqual(result.photo, call["photo"])
        self.assertEqual("abc123", call["model_sha256"])
        self.assertTrue(result.incident_logged)

    def test_real_incident_log_in_temp_dir(self):
        log = IncidentLog(self.folder / "datos" / "incidencias.jsonl")
        result = self.rig([waste("metal", 0.9)] * 3).run(log_incident=log.record)
        self.assertTrue(result.incident_logged)
        self.assertTrue(result.incident_id.startswith("INC-"))
        incidents = log.load().incidents
        self.assertEqual(1, len(incidents))
        self.assertEqual(("metal", "PL-003", "WASTE_DETECTED", result.photo),
                         (incidents[0].category, incidents[0].station_id, incidents[0].reason, incidents[0].photo))
        self.assertIsNotNone(incidents[0].photo_sha256)

    def test_real_log_not_written_on_ok(self):
        log = IncidentLog(self.folder / "inc.jsonl")
        self.rig([clean()] * 3).run(log_incident=log.record)
        self.assertEqual((), log.load().incidents)

    def test_log_failure_does_not_change_decision(self):
        def broken(**_):
            raise OSError("disco lleno")
        result = self.rig([waste()] * 3).run(log_incident=broken)
        self.assertEqual("INCIDENCIA", result.decision)
        self.assertFalse(result.incident_logged)
        self.assertIn("OSError", result.incident_error)
        rejected = lambda **_: type("R", (), {"ok": False, "reason": "no", "incident": None})()
        result = self.rig([waste()] * 3).run(log_incident=rejected)
        self.assertEqual(("INCIDENCIA", False, "no"), (result.decision, result.incident_logged, result.incident_error))

    def test_incident_without_photos_is_logged_without_photo(self):
        calls = []
        self.rig([], captures_fail={0, 1, 2}).run(log_incident=lambda **kw: calls.append(kw))
        self.assertIsNone(calls[0]["photo"])

    # --- informe externo ---

    def distance(self):
        return SensorObservation(ULTRASONIC_FRONT, 42.5, "cm", NOW - timedelta(milliseconds=300),
                                 ObservationQuality.VALID)

    def test_report_prepared_without_network(self):
        prepare = partial(build_report_request, mission_state="STATION_STOPPED",
                          max_distance_age=timedelta(seconds=2))
        original = socket.socket
        socket.socket = lambda *a, **k: (_ for _ in ()).throw(AssertionError("red"))
        try:
            result = self.rig([waste("plastico", 0.9)] * 3).run(prepare_report=prepare,
                                                                distance_obs=self.distance())
        finally:
            socket.socket = original
        self.assertTrue(result.report_prepared)
        self.assertEqual("ok", result.report_reason)
        self.assertEqual("plastico", result.report_request.local_category)
        self.assertEqual(42.5, result.report_request.distance_cm)
        self.assertEqual(result.report_request.image_sha256, result.to_dict()["report_image_sha256"])

    def test_report_for_ok_uses_clean_category(self):
        prepare = partial(build_report_request, mission_state="STATION_STOPPED",
                          max_distance_age=timedelta(seconds=2))
        result = self.rig([clean()] * 3).run(prepare_report=prepare, distance_obs=self.distance())
        self.assertEqual(("OK", True), (result.decision, result.report_prepared))

    def test_report_not_prepared_without_distance_or_on_error(self):
        prepare = partial(build_report_request, mission_state="STATION_STOPPED",
                          max_distance_age=timedelta(seconds=2))
        result = self.rig([waste()] * 3).run(prepare_report=prepare)
        self.assertEqual(("INCIDENCIA", False), (result.decision, result.report_prepared))
        self.assertTrue(result.report_reason)

        def broken(*_a, **_k):
            raise ValueError("x")
        result = self.rig([waste()] * 3).run(prepare_report=broken)
        self.assertEqual(("INCIDENCIA", False), (result.decision, result.report_prepared))

    def test_report_without_photo(self):
        called = []
        result = self.rig([], captures_fail={0, 1, 2}).run(prepare_report=lambda *a, **k: called.append(1))
        self.assertEqual(([], False, "NO_PHOTO"), (called, result.report_prepared, result.report_reason))
        self.assertEqual((), result.report_requests)

    # --- una solicitud por foto ---

    def prepare(self):
        return partial(build_report_request, mission_state="STATION_STOPPED",
                       max_distance_age=timedelta(seconds=2))

    def test_one_request_per_photo_with_its_own_decision(self):
        result = self.rig([clean(0.95), waste("vidrio", 0.8), low(0.4)]).run(
            prepare_report=self.prepare(), distance_obs=self.distance())
        self.assertEqual("INCIDENCIA", result.decision)
        requests = result.report_requests
        self.assertEqual([0, 1, 2], [r.photo_index for r in requests])
        self.assertEqual(["f0.jpg", "f1.jpg", "f2.jpg"], [r.photo_name for r in requests])
        self.assertEqual(["sin_residuo", "vidrio", "plastico"], [r.local_category for r in requests])
        self.assertIn("Decisión del modelo local: OK (confianza 0.95)", requests[0].prompt)
        self.assertIn("Decisión del modelo local: INCIDENCIA (confianza 0.80)", requests[1].prompt)
        self.assertIn("Decisión del modelo local: INCIDENCIA (confianza 0.40)", requests[2].prompt)
        self.assertEqual([0, 1, 2], result.to_dict()["report_photo_indexes"])
        # La solicitud agregada (representativa) se conserva igual que antes.
        self.assertTrue(result.report_prepared)
        self.assertEqual("vidrio", result.report_request.local_category)

    def test_photos_without_file_are_skipped(self):
        result = self.rig([waste(), waste(), waste()], captures_fail={1}).run(
            prepare_report=self.prepare(), distance_obs=self.distance())
        self.assertEqual([0, 2], [r.photo_index for r in result.report_requests])

    def test_failed_classification_photo_is_sent_as_incidencia_without_category(self):
        result = self.rig([clean(), RuntimeError("tflite"), clean()]).run(
            prepare_report=self.prepare(), distance_obs=self.distance())
        middle = result.report_requests[1]
        self.assertEqual((1, None), (middle.photo_index, middle.local_category))
        self.assertIn("Decisión del modelo local: INCIDENCIA (confianza 0.00)", middle.prompt)

    def test_one_photo_failing_to_prepare_does_not_drop_the_others(self):
        prepare = self.prepare()

        def flaky(photo, **kwargs):
            if kwargs.get("photo_index") == 1:
                raise OSError("disco")
            return prepare(photo, **kwargs)
        result = self.rig([clean()] * 3).run(prepare_report=flaky, distance_obs=self.distance())
        self.assertEqual([0, 2], [r.photo_index for r in result.report_requests])
        self.assertEqual("OK", result.decision)
        # El motivo no se pierde: queda por foto (y en to_dict) en vez de un continue silencioso.
        self.assertEqual(("foto 1: OSError: disco",), result.report_problems)
        self.assertEqual(["foto 1: OSError: disco"], result.to_dict()["report_problems"])

    def test_photo_rejected_by_prepare_keeps_its_reason(self):
        result = self.rig([waste()] * 3).run(prepare_report=self.prepare())  # sin distancia: rechaza
        self.assertEqual(3, len(result.report_problems))
        self.assertTrue(all(p.startswith(f"foto {i}: ") and len(p) > len(f"foto {i}: ")
                            for i, p in enumerate(result.report_problems)))

    def test_no_problems_when_all_photos_prepare(self):
        result = self.rig([clean()] * 3).run(prepare_report=self.prepare(), distance_obs=self.distance())
        self.assertEqual((), result.report_problems)

    def test_no_requests_without_distance(self):
        result = self.rig([waste()] * 3).run(prepare_report=self.prepare())
        self.assertEqual((), result.report_requests)



def dark():
    return LocalInferenceResult("INCIDENCIA", 0.0, 0.0, "IMAGEN_OSCURA", brightness=5.0)


class DarkStationTests(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.addCleanup(self._dir.cleanup)
        self.folder = Path(self._dir.name)

    def test_all_dark_photos_give_imagen_oscura(self):
        result = Rig(self.folder, [dark(), dark(), dark()]).run()
        self.assertEqual((result.decision, result.reason, result.category), ("INCIDENCIA", "IMAGEN_OSCURA", None))
        self.assertEqual([v.kind for v in result.votes], ["error"] * 3)

    def test_one_dark_photo_among_clean_is_still_incidencia_imagen_oscura(self):
        result = Rig(self.folder, [clean(), dark(), clean()]).run()
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "IMAGEN_OSCURA"))

    def test_waste_seen_in_another_photo_wins_over_darkness(self):
        result = Rig(self.folder, [waste("vidrio"), dark(), waste("vidrio")]).run()
        self.assertEqual((result.decision, result.reason, result.category),
                         ("INCIDENCIA", "WASTE_DETECTED", "vidrio"))

    def test_single_photo_dark(self):
        result = Rig(self.folder, [dark()]).run(photos=1)
        self.assertEqual(result.reason, "IMAGEN_OSCURA")


if __name__ == "__main__":
    unittest.main()
