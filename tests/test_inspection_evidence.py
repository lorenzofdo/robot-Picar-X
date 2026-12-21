"""Puerta lógica de evidencia de inspección; no usa HAT ni red."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import tempfile
import unittest
from pathlib import Path

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.inspection_evidence import prepare_stopped_inspection_report
from robotica.mission_state import MissionPhase, MissionStatus
from robotica.sensor_ids import ULTRASONIC_FRONT


NOW = datetime(2026, 11, 17, 18, 0, tzinfo=timezone.utc)


def segment(marker: int, payload: bytes) -> bytes:
    return bytes([0xFF, marker]) + (len(payload) + 2).to_bytes(2, "big") + payload


def jpeg() -> bytes:
    sof = segment(0xC0, bytes([8]) + (480).to_bytes(2, "big") + (640).to_bytes(2, "big") + bytes([1, 1, 0x11, 0]))
    sos = segment(0xDA, bytes([1, 1, 0, 0, 63, 0]))
    return b"\xff\xd8" + segment(0xE0, b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00") + sof + sos + b"x" * 2048 + b"\xff\xd9"


class InspectionEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.photo = Path(self.temp.name) / "station.jpg"
        self.photo.write_bytes(jpeg())

    def tearDown(self):
        self.temp.cleanup()

    def status(self, phase: MissionPhase) -> MissionStatus:
        return MissionStatus(phase=phase, active_start_id="s-1" if phase is MissionPhase.ACTIVE else None,
                             local_link_connected=True, reason="TEST", observed_at=NOW)

    def build(self, **overrides):
        values = dict(
            image_path=self.photo, mission=self.status(MissionPhase.SAFE_STOPPED),
            distance=SensorObservation(ULTRASONIC_FRONT, 42.0, "cm", NOW, ObservationQuality.VALID, sequence=1),
            local_decision="OK", local_confidence=0.9, station_id="PL-003", now=NOW,
            max_distance_age=timedelta(seconds=2),
        )
        values.update(overrides)
        return prepare_stopped_inspection_report(**values)

    def test_safe_stopped_builds_report(self):
        result = self.build()
        self.assertTrue(result.ok, result.reason)
        self.assertEqual(result.request.station_id, "PL-003")

    def test_local_category_passes_through_to_report(self):
        result = self.build(local_decision="INCIDENCIA", local_category="metal")
        self.assertTrue(result.ok, result.reason)
        self.assertEqual(result.request.local_category, "metal")
        self.assertIn("metal", result.request.prompt)

    def test_active_or_idle_mission_blocks_before_report(self):
        for phase in (MissionPhase.ACTIVE, MissionPhase.IDLE):
            with self.subTest(phase=phase):
                result = self.build(mission=self.status(phase))
                self.assertFalse(result.ok)
                self.assertEqual(result.reason, "MISSION_NOT_LOGICALLY_STOPPED")
                self.assertIsNone(result.request)

    def test_invalid_distance_or_photo_keeps_existing_builder_block(self):
        bad_distance = SensorObservation(ULTRASONIC_FRONT, None, "cm", NOW, ObservationQuality.INVALID, "TEST", sequence=1)
        self.assertFalse(self.build(distance=bad_distance).ok)
        self.photo.write_bytes(b"not jpeg")
        self.assertFalse(self.build().ok)

    def test_non_status_mission_is_rejected(self):
        with self.assertRaises(ValueError):
            self.build(mission="SAFE_STOPPED")
