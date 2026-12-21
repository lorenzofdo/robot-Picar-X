"""Contrato de telemetría de H3; pruebas sin red, Pi ni actuadores."""

from datetime import datetime, timedelta, timezone
from pathlib import Path
import tempfile
import time
import unittest
from urllib.parse import quote, quote_plus

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.mission_state import MissionPhase, MissionStatus
from robotica.sensor_ids import ULTRASONIC_FRONT
from robotica.telemetry import (
    ApiReportState,
    DistanceState,
    LocalDecision,
    TelemetryRecorder,
    build_telemetry,
    sanitize_sample,
)


NOW = datetime(2026, 11, 17, 19, 0, tzinfo=timezone.utc)


def mission(*, phase=MissionPhase.ACTIVE, connected=True) -> MissionStatus:
    return MissionStatus(
        phase=phase,
        active_start_id="start-1" if phase is MissionPhase.ACTIVE else None,
        local_link_connected=connected,
        reason="TEST",
        observed_at=NOW,
    )


def distance(*, value=40.0, observed_at=NOW, quality=ObservationQuality.VALID) -> SensorObservation:
    if quality is ObservationQuality.VALID:
        return SensorObservation(ULTRASONIC_FRONT, value, "cm", observed_at, quality, sequence=1)
    return SensorObservation(ULTRASONIC_FRONT, None, "cm", observed_at, quality, "TEST", sequence=1)


class TelemetryTests(unittest.TestCase):
    def build(self, **changes):
        parameters = {
            "mission": mission(),
            "distance": distance(),
            "local_decision": LocalDecision.OK,
            "api_state": ApiReportState.NOT_REQUESTED,
            "now": NOW,
            "max_distance_age": timedelta(seconds=1),
        }
        parameters.update(changes)
        return build_telemetry(**parameters)

    def test_recent_valid_distance_keeps_value_quality_and_timestamp(self):
        snapshot = self.build()

        self.assertEqual(snapshot.distance_state, DistanceState.FRESH)
        self.assertEqual(snapshot.distance_cm, 40.0)
        self.assertEqual(snapshot.distance_quality, ObservationQuality.VALID)
        self.assertEqual(snapshot.distance_observed_at, NOW)
        self.assertTrue(snapshot.local_link_connected)

    def test_old_distance_is_explicitly_stale_and_not_presented_as_current_value(self):
        snapshot = self.build(distance=distance(observed_at=NOW - timedelta(seconds=2)))

        self.assertEqual(snapshot.distance_state, DistanceState.STALE)
        self.assertIsNone(snapshot.distance_cm)
        self.assertEqual(snapshot.distance_observed_at, NOW - timedelta(seconds=2))

    def test_invalid_distance_is_explicitly_invalid_and_has_no_value(self):
        snapshot = self.build(distance=distance(quality=ObservationQuality.INVALID))

        self.assertEqual(snapshot.distance_state, DistanceState.INVALID)
        self.assertIsNone(snapshot.distance_cm)
        self.assertEqual(snapshot.distance_quality, ObservationQuality.INVALID)

    def test_non_positive_valid_ultrasonic_value_is_never_presented_as_current_distance(self):
        for value in (0.0, -1.0):
            with self.subTest(value=value):
                snapshot = self.build(distance=distance(value=value))

                self.assertEqual(snapshot.distance_state, DistanceState.INVALID)
                self.assertIsNone(snapshot.distance_cm)

    def test_unknown_distance_is_explicitly_unknown(self):
        snapshot = self.build(distance=distance(quality=ObservationQuality.UNKNOWN))

        self.assertEqual(snapshot.distance_state, DistanceState.UNKNOWN)
        self.assertIsNone(snapshot.distance_cm)

    def test_link_loss_remains_visible_in_telemetry(self):
        snapshot = self.build(mission=mission(phase=MissionPhase.SAFE_STOPPED, connected=False))

        self.assertFalse(snapshot.local_link_connected)
        self.assertEqual(snapshot.mission_phase, MissionPhase.SAFE_STOPPED)

    def test_api_failure_does_not_replace_local_decision(self):
        snapshot = self.build(local_decision=LocalDecision.INCIDENCIA, api_state=ApiReportState.UNAVAILABLE)

        self.assertEqual(snapshot.local_decision, LocalDecision.INCIDENCIA)
        self.assertEqual(snapshot.api_state, ApiReportState.UNAVAILABLE)

    def test_naive_now_or_invalid_maximum_age_is_rejected(self):
        with self.assertRaises(ValueError):
            self.build(now=datetime(2026, 11, 17, 19, 0))
        with self.assertRaises(ValueError):
            self.build(max_distance_age=timedelta(0))

    def test_wrong_distance_source_or_unit_is_rejected(self):
        wrong_source = SensorObservation("other", 40.0, "cm", NOW, ObservationQuality.VALID, sequence=1)
        wrong_unit = SensorObservation(ULTRASONIC_FRONT, 40.0, "mm", NOW, ObservationQuality.VALID, sequence=1)

        with self.assertRaises(ValueError):
            self.build(distance=wrong_source)
        with self.assertRaises(ValueError):
            self.build(distance=wrong_unit)


class SanitizeSampleTests(unittest.TestCase):
    def test_paths_are_dropped_in_any_position(self):
        for text in (r"C:\fotos\a.jpg","foto en /home/pi/a.jpg", "ver /tmp/x", "en /run/robot/ctl",
                     "ruta /root/a", "usa /usr/lib", "lee /etc/passwd", "file:///x", r"a=D:\b"):
            with self.subTest(text=text):
                self.assertEqual(sanitize_sample({"k": text, "ok": "bien"}), {"ok": "bien"})

    def test_ordinary_text_and_slashes_survive(self):
        self.assertEqual(sanitize_sample({"a": "ida/vuelta 3/4", "n": 1, "x": None}),
                         {"a": "ida/vuelta 3/4", "n": 1, "x": None})

    def test_path_objects_are_converted_and_dropped(self):
        self.assertEqual(sanitize_sample({"foto": Path("/home/pi/a.jpg"), "n": Path("a.jpg")}),
                         {"n": "a.jpg"})

    def test_url_encoded_secret_forms_are_dropped(self):
        secret = "abc d/e+f&g"
        for form in (secret, quote(secret, safe=""), quote_plus(secret)):
            with self.subTest(form=form):
                self.assertEqual(sanitize_sample({"u": f"https://x/?k={form}", "v": 2}, [secret]), {"v": 2})

    def test_secret_keys_are_dropped(self):
        self.assertEqual(sanitize_sample({"api_key": "x", "Authorization": "y", "z": 1}), {"z": 1})


class TelemetryRecorderIoTests(unittest.TestCase):
    def test_mission_thread_never_waits_for_slow_source_or_disk(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder = TelemetryRecorder(tmp, lambda: (time.sleep(0.4), {"a": 1})[1], interval_s=0.02)
            original_flush = recorder._flush
            recorder._flush = lambda: (time.sleep(0.4), original_flush())[1]
            try:
                started = time.perf_counter()
                recorder.start_round(1)
                time.sleep(0.1)  # el hilo ya está dentro de source()
                recorder.end_round()
                elapsed = time.perf_counter() - started - 0.1
                self.assertLess(elapsed, 0.05)
                begin = time.perf_counter()
                recorder.start_round(2)
                recorder.end_round()
                self.assertLess(time.perf_counter() - begin, 0.05)
            finally:
                recorder.close()

    def test_summary_is_written_on_close(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder = TelemetryRecorder(tmp, lambda: {"phase_label": "ESPERA"}, interval_s=0.02)
            recorder.start_round(1)
            deadline = time.time() + 3.0
            while time.time() < deadline and not recorder._pending and not list(Path(tmp).glob("*.jsonl")):
                time.sleep(0.01)
            recorder.end_round()
            recorder.close()
            text = next(Path(tmp).glob("*.jsonl")).read_text(encoding="utf-8")
        self.assertIn('"resumen"', text.splitlines()[-1])

    def _summary_line(self, source):
        import json

        with tempfile.TemporaryDirectory() as tmp:
            recorder = TelemetryRecorder(tmp, source, interval_s=0.02)
            recorder.start_round(1)
            deadline = time.time() + 3.0
            while time.time() < deadline and not recorder._times:
                time.sleep(0.01)
            recorder.end_round()
            recorder.close()
            lines = next(Path(tmp).glob("*.jsonl")).read_text(encoding="utf-8").splitlines()
        return json.loads(lines[0]), json.loads(lines[-1])["resumen"]

    def test_patrol_is_in_samples_and_round_summary(self):
        patrol = {"estado": "EN_CURSO", "bahias_revisadas": 1, "bahias": [{"n": 1, "id": "BAHIA-1"}]}
        sample, summary = self._summary_line(lambda: {"phase_label": "PARADA", "patrulla": patrol})
        self.assertEqual(sample["patrulla"]["bahias"][0]["id"], "BAHIA-1")
        self.assertEqual(summary["patrulla"]["bahias_revisadas"], 1)

    def test_summary_has_no_patrol_without_patrol(self):
        _, summary = self._summary_line(lambda: {"phase_label": "ESPERA", "patrulla": None})
        self.assertNotIn("patrulla", summary)


class TelemetryFailureWarningTests(unittest.TestCase):
    def test_write_failure_warns_visibly_and_reports_not_ok(self):
        logs = []
        with tempfile.TemporaryDirectory() as tmp:
            blocker = Path(tmp) / "ocupado"
            blocker.write_text("x")  # un archivo donde debería haber carpeta: mkdir falla
            recorder = TelemetryRecorder(blocker / "sub", lambda: {"a": 1}, interval_s=0.02, log=logs.append)
            self.assertTrue(recorder.ok)
            recorder.start_round(1)
            deadline = time.monotonic() + 3
            while recorder.ok and time.monotonic() < deadline:
                time.sleep(0.02)
            recorder.close()
        self.assertFalse(recorder.ok)
        warnings = [line for line in logs if line.startswith("AVISO: la telemetría ha dejado de guardarse (")]
        self.assertEqual(len(warnings), 1)
        self.assertTrue(warnings[0].endswith("); la misión sigue"))


if __name__ == "__main__":
    unittest.main()
