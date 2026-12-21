"""Preparación del informe externo sin red, credenciales ni cámara.

Las fotos son JPEG sintéticos en archivos temporales; las distancias y horas
son valores de prueba, no medidas del robot.
"""

import base64
import hashlib
import json
import tempfile
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.external_report import (
    RISK_LEVELS,
    build_report_request,
    parse_report,
)
from robotica.sensor_ids import GRAYSCALE_CENTER, ULTRASONIC_FRONT

NOW = datetime(2026, 11, 12, 18, 0, 0, tzinfo=timezone.utc)
MAX_AGE = timedelta(seconds=2)


def segment(marker: int, payload: bytes) -> bytes:
    return bytes([0xFF, marker]) + (len(payload) + 2).to_bytes(2, "big") + payload


def jpeg(width: int = 640, height: int = 480) -> bytes:
    sof = segment(0xC0, bytes([8]) + height.to_bytes(2, "big") + width.to_bytes(2, "big") + bytes([1, 1, 0x11, 0]))
    sos = segment(0xDA, bytes([1, 1, 0x00, 0, 63, 0]))
    return b"\xff\xd8" + segment(0xE0, b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00") + sof + sos + b"\x55" * 2048 + b"\xff\xd9"


def distance(**overrides) -> SensorObservation:
    values = {
        "sensor_id": ULTRASONIC_FRONT,
        "value": 42.5,
        "unit": "cm",
        "observed_at": NOW - timedelta(milliseconds=300),
        "quality": ObservationQuality.VALID,
    }
    values.update(overrides)
    return SensorObservation(**values)


class BuildReportRequestTests(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.photo = Path(self._dir.name) / "PL-003.jpg"
        self.photo.write_bytes(jpeg())

    def tearDown(self):
        self._dir.cleanup()

    def build(self, **overrides):
        values = {
            "distance": distance(),
            "mission_state": "INSPECCION",
            "local_decision": "INCIDENCIA",
            "local_confidence": 0.82,
            "station_id": "PL-003",
            "now": NOW,
            "max_distance_age": MAX_AGE,
        }
        values.update(overrides)
        image = values.pop("image", self.photo)
        return build_report_request(image, **values)

    # --- solicitud válida ---

    def test_valid_inputs_build_request_with_image_and_measured_data(self):
        result = self.build()
        self.assertTrue(result.ok, result.reason)
        request = result.request
        data = self.photo.read_bytes()
        self.assertEqual(base64.b64decode(request.image_base64), data)
        self.assertEqual(request.image_sha256, hashlib.sha256(data).hexdigest())
        self.assertEqual(request.media_type, "image/jpeg")
        self.assertEqual(request.distance_cm, 42.5)
        for text in ("PL-003", "42.5 cm", "INSPECCION", "INCIDENCIA", "0.82", *RISK_LEVELS):
            with self.subTest(texto=text):
                self.assertIn(text, request.prompt)

    def test_prompt_asks_for_report_fields_and_forbids_movement_orders(self):
        prompt = self.build().request.prompt
        for field in ("observacion", "riesgo", "recomendacion"):
            self.assertIn(f'"{field}"', prompt)
        self.assertIn("No des órdenes de movimiento", prompt)

    def test_prompt_describes_waste_inspection_and_local_category(self):
        prompt = self.build(local_category="plastico").request.prompt
        self.assertIn("residuos", prompt)
        self.assertNotIn("planta", prompt)
        self.assertIn("plastico", prompt)
        self.assertIn("puede equivocarse", prompt)
        self.assertIn("no identifiques personas", prompt)

    def test_missing_category_is_reported_as_not_available(self):
        request = self.build().request
        self.assertIn("no disponible", request.prompt)
        self.assertIsNone(request.local_category)

    def test_category_goes_to_log_record(self):
        request = self.build(local_category="vidrio").request
        self.assertEqual(request.local_category, "vidrio")
        self.assertEqual(request.log_record()["local_category"], "vidrio")

    def test_unknown_category_blocks_request(self):
        for value in ("plastic", "Plastico", "", 3, ["metal"]):
            with self.subTest(categoria=value):
                result = self.build(local_category=value)
                self.assertFalse(result.ok)
                self.assertIn("clase local", result.reason)

    def test_ok_decision_only_accepts_clean_or_no_category(self):
        self.assertTrue(self.build(local_decision="OK", local_category="sin_residuo").ok)
        self.assertTrue(self.build(local_decision="OK").ok)
        result = self.build(local_decision="OK", local_category="metal")
        self.assertFalse(result.ok)
        self.assertIn("decisión OK", result.reason)

    def test_low_confidence_incident_may_carry_clean_category(self):
        self.assertTrue(self.build(local_decision="INCIDENCIA", local_category="sin_residuo").ok)

    # --- motivo local por foto (UNCERTAIN, IMAGEN_OSCURA...) ---

    def test_without_reason_the_prompt_is_unchanged(self):
        prompt = self.build(local_category="plastico").request.prompt
        self.assertNotIn("Motivo", prompt)
        self.assertNotIn("NO ES FIABLE", prompt)

    def test_uncertain_reason_flags_the_class_as_not_reliable(self):
        for reason in ("LOW_CONFIDENCE", "UNCERTAIN"):
            with self.subTest(motivo=reason):
                result = self.build(local_category="plastico", local_confidence=0.41, local_reason=reason)
                self.assertTrue(result.ok, result.reason)
                prompt = result.request.prompt
                self.assertIn(reason, prompt)
                self.assertIn("NO ES FIABLE", prompt)
                self.assertIn("incierto", prompt)
                self.assertEqual(result.request.local_reason, reason)
                self.assertEqual(result.request.log_record()["local_reason"], reason)

    def test_dark_photo_reason_is_not_reliable(self):
        prompt = self.build(local_confidence=0.0, local_reason="IMAGEN_OSCURA").request.prompt
        self.assertIn("IMAGEN_OSCURA", prompt)
        self.assertIn("oscura", prompt)
        self.assertIn("NO ES FIABLE", prompt)

    def test_confident_reasons_are_not_flagged(self):
        for reason, decision, category in (("WASTE_DETECTED", "INCIDENCIA", "metal"),
                                           ("CLASSIFIED", "OK", "sin_residuo"), ("ALL_CLEAN", "OK", None)):
            with self.subTest(motivo=reason):
                prompt = self.build(local_decision=decision, local_category=category,
                                    local_reason=reason).request.prompt
                self.assertIn(f"Motivo de la decisión local: {reason}", prompt)
                self.assertNotIn("NO ES FIABLE", prompt)

    def test_reason_with_detail_keeps_only_the_code(self):
        request = self.build(local_reason="MODEL_ERROR:RuntimeError: algo\nmalo " + "x" * 300).request
        self.assertEqual(request.local_reason, "MODEL_ERROR")
        self.assertIn("NO ES FIABLE", request.prompt)
        self.assertNotIn("algo", request.prompt)

    def test_invalid_reason_blocks_request(self):
        for value in (3, ["UNCERTAIN"], "", "   ", "MOTIVO\x00RARO", "A" * 60):
            with self.subTest(motivo=repr(value)):
                result = self.build(local_reason=value)
                self.assertFalse(result.ok)
                self.assertIn("motivo local", result.reason)

    def test_reason_is_case_insensitive(self):
        self.assertEqual(self.build(local_reason="low_confidence").request.local_reason, "LOW_CONFIDENCE")

    def test_log_record_has_hash_but_not_the_image(self):
        request = self.build().request
        record = request.log_record()
        self.assertEqual(record["image_sha256"], request.image_sha256)
        self.assertNotIn(request.image_base64, json.dumps(record))
        self.assertNotIn("image_base64", record)

    def test_request_contains_no_credentials(self):
        request = self.build().request
        text = json.dumps(request.log_record()).lower()
        for secret_hint in ("api_key", "authorization", "bearer", "token"):
            self.assertNotIn(secret_hint, text)

    def test_boundary_confidences_are_accepted(self):
        for value in (0, 1, 0.0, 1.0):
            with self.subTest(confianza=value):
                self.assertTrue(self.build(local_confidence=value).ok)

    # --- foto ---

    def test_invalid_photo_blocks_request(self):
        self.photo.write_bytes(b"no es una imagen" * 200)
        result = self.build()
        self.assertFalse(result.ok)
        self.assertIsNone(result.request)
        self.assertIn("foto no válida", result.reason)

    def test_missing_photo_blocks_request(self):
        result = self.build(image=Path(self._dir.name) / "no_existe.jpg")
        self.assertFalse(result.ok)
        self.assertIn("no existe", result.reason)

    def test_photo_above_api_size_limit_blocks_request(self):
        result = self.build(max_image_bytes=1024)
        self.assertFalse(result.ok)
        self.assertIn("máximo", result.reason)

    # --- distancia ---

    def test_distance_from_other_sensor_blocks_request(self):
        result = self.build(distance=distance(sensor_id=GRAYSCALE_CENTER))
        self.assertFalse(result.ok)
        self.assertIn(ULTRASONIC_FRONT, result.reason)

    def test_distance_in_other_unit_blocks_request(self):
        self.assertFalse(self.build(distance=distance(unit="mm")).ok)

    def test_invalid_or_unknown_distance_blocks_request(self):
        for quality in (ObservationQuality.INVALID, ObservationQuality.UNKNOWN):
            with self.subTest(calidad=quality):
                obs = distance(value=None, quality=quality, reason="sin eco")
                self.assertFalse(self.build(distance=obs).ok)

    def test_stale_or_future_distance_blocks_request(self):
        for observed_at in (NOW - MAX_AGE - timedelta(milliseconds=1), NOW + timedelta(seconds=1)):
            with self.subTest(observed_at=observed_at):
                result = self.build(distance=distance(observed_at=observed_at))
                self.assertFalse(result.ok)
                self.assertIn("caducada", result.reason)

    def test_non_positive_distance_blocks_request(self):
        for value in (0, -3.0):
            with self.subTest(valor=value):
                self.assertFalse(self.build(distance=distance(value=value)).ok)

    def test_missing_distance_object_blocks_request(self):
        for value in (None, 42.5, {"value": 42.5}):
            with self.subTest(distance=value):
                self.assertFalse(self.build(distance=value).ok)

    # --- estado local ---

    def test_unknown_local_decision_blocks_request(self):
        for value in ("ok", "INCIERTO", "", None, ["OK"]):
            with self.subTest(decision=value):
                self.assertFalse(self.build(local_decision=value).ok)

    def test_invalid_confidence_blocks_request(self):
        for value in (-0.1, 1.1, float("nan"), float("inf"), True, "0.8", None):
            with self.subTest(confianza=value):
                self.assertFalse(self.build(local_confidence=value).ok)

    def test_invalid_station_or_state_blocks_request(self):
        for name in ("station_id", "mission_state"):
            for value in ("", "   ", None, "x" * 33, "PL\n003"):
                with self.subTest(**{name: value}):
                    self.assertFalse(self.build(**{name: value}).ok)

    # --- configuración ---

    def test_invalid_configuration_raises_value_error(self):
        cases = (
            {"now": datetime(2026, 11, 12, 18, 0, 0)},
            {"now": "2026-11-12T18:00:00Z"},
            {"max_distance_age": timedelta(0)},
            {"max_distance_age": 2},
            {"max_image_bytes": 0},
        )
        for overrides in cases:
            with self.subTest(**{k: repr(v) for k, v in overrides.items()}):
                with self.assertRaises(ValueError):
                    self.build(**overrides)


class ParseReportTests(unittest.TestCase):
    VALID = {
        "observacion": "Hojas inferiores con manchas amarillas.",
        "riesgo": "medio",
        "recomendacion": "Revisar riego y presencia de plagas en el envés.",
    }

    def test_valid_json_is_accepted(self):
        result = parse_report(json.dumps(self.VALID))
        self.assertTrue(result.ok, result.reason)
        self.assertEqual(result.report.riesgo, "medio")
        self.assertEqual(result.report.observacion, self.VALID["observacion"])

    def test_json_inside_code_fence_is_accepted(self):
        for fence in ("```json\n{}\n```", "```\n{}\n```"):
            with self.subTest(fence=fence[:7]):
                text = fence.replace("{}", json.dumps(self.VALID))
                self.assertTrue(parse_report(text).ok)

    def test_risk_is_normalised_to_lowercase(self):
        result = parse_report(json.dumps({**self.VALID, "riesgo": " ALTO "}))
        self.assertTrue(result.ok)
        self.assertEqual(result.report.riesgo, "alto")

    def test_non_json_or_empty_response_is_rejected(self):
        for text in ("", "   ", None, 42, "Las hojas parecen sanas.", "[1, 2]", '"texto"'):
            with self.subTest(text=text):
                result = parse_report(text)
                self.assertFalse(result.ok)
                self.assertIsNone(result.report)

    def test_missing_or_extra_fields_are_rejected(self):
        missing = {k: v for k, v in self.VALID.items() if k != "riesgo"}
        extra = {**self.VALID, "orden": "avanzar"}
        for data in (missing, extra, {}):
            with self.subTest(claves=sorted(data)):
                self.assertFalse(parse_report(json.dumps(data)).ok)

    def test_non_text_or_empty_fields_are_rejected(self):
        for field in ("observacion", "riesgo", "recomendacion"):
            for value in ("", "  ", None, 3, ["a"]):
                with self.subTest(campo=field, valor=value):
                    self.assertFalse(parse_report(json.dumps({**self.VALID, field: value})).ok)

    def test_unknown_risk_level_is_rejected(self):
        for value in ("crítico", "low", "medio-alto"):
            with self.subTest(riesgo=value):
                self.assertFalse(parse_report(json.dumps({**self.VALID, "riesgo": value})).ok)

    def test_too_long_field_is_rejected(self):
        data = {**self.VALID, "observacion": "x" * 601}
        self.assertFalse(parse_report(json.dumps(data)).ok)

    def test_deeply_nested_json_does_not_raise(self):
        self.assertFalse(parse_report("[" * 100000 + "]" * 100000).ok)


if __name__ == "__main__":
    unittest.main()
