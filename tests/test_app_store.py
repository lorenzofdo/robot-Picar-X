"""AppStore: permisos, transiciones, archivo corrupto y compatibilidad con incidencias antiguas."""

import json
import tempfile
import threading
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path

from robotica.app_store import (
    CODE_BAD_NOTE,
    CODE_BAD_USER,
    CODE_FORBIDDEN,
    CODE_NOT_FOUND,
    CODE_STATE,
    STATE_ACKNOWLEDGED,
    STATE_COLLECTED,
    STATE_DISMISSED,
    STATE_NEW,
    AppStore,
)
from robotica.incident_log import IncidentLog
from robotica.zones import load_zones

ROOT = Path(__file__).resolve().parent.parent
NOW = datetime(2026, 12, 1, 10, 0, tzinfo=timezone.utc)
LATER = NOW + timedelta(minutes=1)


class AppStoreTests(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        base = Path(self._dir.name) / "datos"
        self.log = IncidentLog(base / "incidencias.jsonl")
        self.app_path = base / "incidencias_app.jsonl"
        self.store = AppStore(incidents_path=self.log.path, app_path=self.app_path,
                              zones=load_zones(ROOT / "config" / "zonas.example.json"))
        self.inc = self.new_incident()

    def tearDown(self):
        self._dir.cleanup()

    def new_incident(self, **extra) -> str:
        values = dict(decision="INCIDENCIA", confidence=0.9, reason="WASTE", category="plastico",
                      station_id="B", now=NOW, location={"x_cm": 50, "y_cm": 10},
                      zone="Z1", assignees=("R1",))
        values.update(extra)
        result = self.log.record(**values)
        self.assertTrue(result.ok, result.reason)
        return result.incident.incident_id

    # --- lectura ---

    def test_list_adds_zone_assignees_state_and_history(self):
        item = self.store.list()[0]
        self.assertEqual((item["zone"], item["zone_name"]), ("Z1", "Zona A"))
        self.assertEqual(item["assignees"], ["R1"])
        self.assertEqual(item["assignee_aliases"], ["Responsable A"])
        self.assertEqual((item["app_state"], item["history"]), (STATE_NEW, []))

    def test_old_incident_without_extras_gets_default_zone_and_assignees(self):
        self.log.path.write_text(json.dumps({
            "event": "creada", "incident_id": "INC-old", "created_at": NOW.isoformat(), "station_id": "B",
            "category": None, "confidence": 0.5, "reason": "X", "photo": None, "photo_sha256": None,
            "photo_problem": "sin foto", "model_sha256": None}) + "\n", encoding="utf-8")
        item = self.store.get("INC-old")
        self.assertEqual((item["zone"], item["assignees"]), ("SIN_ZONA", ["R1"]))

    def test_zone_is_derived_from_location_when_not_stored(self):
        inc = self.new_incident(zone=None, assignees=(), location={"x_cm": 300, "y_cm": 100})
        item = self.store.get(inc)
        self.assertEqual((item["zone"], item["assignees"]), ("Z3", ["R3", "R2"]))

    def test_missing_files_give_empty_list(self):
        store = AppStore(incidents_path="no/existe.jsonl", app_path="no/app.jsonl", zones=self.store._zones)
        self.assertEqual(store.list(), ())
        self.assertIsNone(store.state_of("INC-x"))
        self.assertFalse(store.is_acknowledged("INC-x"))

    # --- transiciones y permisos ---

    def test_any_user_can_acknowledge_and_robot_is_released(self):
        self.assertFalse(self.store.is_acknowledged(self.inc))
        result = self.store.acknowledge(self.inc, by="R3", now=NOW)
        self.assertTrue(result.ok, result.reason)
        self.assertEqual(self.store.state_of(self.inc), STATE_ACKNOWLEDGED)
        self.assertTrue(self.store.is_acknowledged(self.inc))
        self.assertEqual(self.store.get(self.inc)["history"][0]["by"], "R3")

    def test_double_acknowledge_is_rejected(self):
        self.store.acknowledge(self.inc, by="R1", now=NOW)
        result = self.store.acknowledge(self.inc, by="R1", now=LATER)
        self.assertEqual((result.ok, result.code), (False, CODE_STATE))

    def test_only_assigned_can_collect_and_operator_cannot(self):
        for user in ("R2", "OPERADOR"):
            result = self.store.collect(self.inc, by=user, now=NOW)
            self.assertEqual((result.ok, result.code), (False, CODE_FORBIDDEN), user)
        self.assertEqual(self.store.state_of(self.inc), STATE_NEW)
        self.assertTrue(self.store.collect(self.inc, by="R1", now=NOW, note="lata").ok)
        self.assertEqual(self.store.state_of(self.inc), STATE_COLLECTED)
        self.assertTrue(self.store.is_acknowledged(self.inc))

    def test_collect_after_acknowledge(self):
        self.store.acknowledge(self.inc, by="R2", now=NOW)
        self.assertEqual(self.store.collect(self.inc, by="R1", now=LATER).state, STATE_COLLECTED)
        self.assertEqual(len(self.store.get(self.inc)["history"]), 2)

    def test_dismiss_by_assigned_or_operator_only(self):
        self.assertEqual(self.store.dismiss(self.inc, by="R2", now=NOW).code, CODE_FORBIDDEN)
        self.assertTrue(self.store.dismiss(self.inc, by="OPERADOR", now=NOW, note="falso aviso").ok)
        self.assertEqual(self.store.state_of(self.inc), STATE_DISMISSED)

    def test_final_states_cannot_be_undone(self):
        self.store.collect(self.inc, by="R1", now=NOW)
        for call in (lambda: self.store.acknowledge(self.inc, by="R1", now=LATER),
                     lambda: self.store.collect(self.inc, by="R1", now=LATER),
                     lambda: self.store.dismiss(self.inc, by="R1", now=LATER)):
            result = call()
            self.assertEqual((result.ok, result.code), (False, CODE_STATE))
        self.assertEqual(self.store.state_of(self.inc), STATE_COLLECTED)

    def test_unknown_incident_bad_user_and_bad_note(self):
        self.assertEqual(self.store.acknowledge("INC-nada", by="R1", now=NOW).code, CODE_NOT_FOUND)
        self.assertEqual(self.store.acknowledge(self.inc, by="", now=NOW).code, CODE_BAD_USER)
        self.assertEqual(self.store.collect(self.inc, by="R1", now=NOW, note="x" * 500).code, CODE_BAD_NOTE)
        self.assertEqual(self.store.collect(self.inc, by="R1", now=NOW, note="  ").code, CODE_BAD_NOTE)
        with self.assertRaises(ValueError):
            self.store.acknowledge(self.inc, by="R1", now=datetime(2026, 1, 1))

    def test_incident_closed_from_mission_log_cannot_be_changed_from_app(self):
        self.log.update_status(self.inc, status="retirada", now=LATER)
        self.assertEqual(self.store.collect(self.inc, by="R1", now=LATER).code, CODE_STATE)

    def test_can_flags_per_viewer(self):
        self.assertEqual(self.store.get(self.inc, viewer="R2")["can"],
                         {"aviso": True, "recogida": False, "descartar": False})
        self.assertEqual(self.store.get(self.inc, viewer="OPERADOR")["can"],
                         {"aviso": True, "recogida": False, "descartar": True})
        self.assertTrue(self.store.get(self.inc, viewer="R1")["can"]["recogida"])

    # --- archivo ---

    def test_writes_only_to_app_file(self):
        before = self.log.path.read_bytes()
        self.store.acknowledge(self.inc, by="R1", now=NOW)
        self.assertEqual(self.log.path.read_bytes(), before)
        self.assertEqual(len(self.app_path.read_text(encoding="utf-8").splitlines()), 1)

    def test_corrupt_lines_are_skipped_and_counted(self):
        self.store.acknowledge(self.inc, by="R1", now=NOW)
        with self.app_path.open("a", encoding="utf-8") as handle:
            handle.write('{"event":"recogida","incident_id"\n')  # cortada
            handle.write("basura\n")
            handle.write(json.dumps({"event": "borrar", "incident_id": self.inc, "by": "R1",
                                     "at": NOW.isoformat()}) + "\n")
        self.assertEqual(self.store.state_of(self.inc), STATE_ACKNOWLEDGED)
        self.assertEqual(self.store.skipped_lines, 3)

    def test_truncated_last_line_does_not_swallow_next_event(self):
        self.app_path.parent.mkdir(parents=True, exist_ok=True)
        self.app_path.write_text('{"event":"aviso_recibido","inc', encoding="utf-8")
        self.assertTrue(self.store.acknowledge(self.inc, by="R1", now=NOW).ok)
        self.assertEqual(self.store.state_of(self.inc), STATE_ACKNOWLEDGED)

    def test_invalid_transition_in_file_is_ignored(self):
        self.store.collect(self.inc, by="R1", now=NOW)
        with self.app_path.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps({"event": "aviso_recibido", "incident_id": self.inc, "by": "R2",
                                     "at": LATER.isoformat(), "note": None}) + "\n")
        self.assertEqual(self.store.state_of(self.inc), STATE_COLLECTED)
        self.assertEqual(len(self.store.get(self.inc)["history"]), 1)

    def test_concurrent_acknowledges_write_one_event(self):
        results = []
        threads = [threading.Thread(target=lambda u=u: results.append(
            self.store.acknowledge(self.inc, by=u, now=NOW).ok)) for u in ("R1", "R2", "R3", "OPERADOR")]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self.assertEqual(results.count(True), 1)
        self.assertEqual(len(self.app_path.read_text(encoding="utf-8").splitlines()), 1)


class AppStorePerformanceTests(AppStoreTests):
    """Hereda setUp y helpers; solo se añaden pruebas nuevas (las heredadas se repiten, es barato)."""

    def test_views_hide_paths_and_hashes_and_expose_has_photo(self):
        item = self.store.get(self.inc)
        for hidden in ("photo", "photo_sha256", "model_sha256"):
            self.assertNotIn(hidden, item)
        self.assertIs(item["has_photo"], False)
        photo = Path(self._dir.name) / "f.jpg"
        photo.write_bytes(b"\xff\xd8" + b"\x00" * 10)
        # sin validar la imagen: se escribe el evento a mano con una ruta
        line = json.dumps({"event": "creada", "incident_id": "INC-p", "created_at": NOW.isoformat(),
                           "station_id": "B", "category": None, "confidence": 0.5, "reason": "X",
                           "photo": str(photo), "photo_sha256": "a" * 64, "photo_problem": None,
                           "model_sha256": "m"})
        with self.log.path.open("a", encoding="utf-8") as handle:
            handle.write(line + chr(10))
        self.assertIs(self.store.get("INC-p")["has_photo"], True)
        ref = self.store.photo_ref("INC-p")
        self.assertEqual((ref.path, ref.sha256), (str(photo), "a" * 64))
        self.assertIsNone(self.store.photo_ref("INC-nada"))

    def test_cache_avoids_reparsing_until_files_change(self):
        from unittest import mock
        self.store.list()
        with mock.patch("robotica.app_store.json.loads", side_effect=AssertionError("reparseo")):
            self.store.list()
            self.store.get(self.inc)
        self.store.acknowledge(self.inc, by="R1", now=NOW)  # cambia el archivo de la app
        self.assertEqual(self.store.state_of(self.inc), STATE_ACKNOWLEDGED)
        self.new_incident()  # cambia el de la mision
        self.assertEqual(len(self.store.list()), 2)

    def test_get_uses_index_not_a_full_view_build(self):
        for _ in range(20):
            self.new_incident()
        built = []
        original = self.store._view
        self.store._view = lambda *a, **k: (built.append(1), original(*a, **k))[1]
        self.assertIsNotNone(self.store.get(self.inc))
        self.assertEqual(len(built), 1)

    def test_parsing_happens_outside_the_lock(self):
        held = []
        original = self.store._parse_events_file

        def spy(*args, **kwargs):
            held.append(self.store._lock._is_owned())
            return original(*args, **kwargs)

        self.store._parse_events_file = spy
        self.store.acknowledge(self.inc, by="R1", now=NOW)
        self.store.list()
        self.assertTrue(held)
        self.assertFalse(any(held[:1]))

    def test_read_cap_reads_only_the_tail_and_warns(self):
        store = AppStore(incidents_path=self.log.path, app_path=self.app_path, zones=self.store._zones,
                         max_read_bytes=600)
        for _ in range(8):
            self.new_incident()
        self.assertTrue(self.log.path.stat().st_size > 600)
        items = store.list()
        self.assertTrue(store.truncated)
        self.assertLess(len(items), 9)
        self.assertGreater(len(items), 0)
        self.assertFalse(self.store.truncated)

    def test_list_page_returns_latest_n_oldest_first_and_total(self):
        ids = [self.inc] + [self.new_incident() for _ in range(4)]
        items, total = self.store.list_page(limit=2)
        self.assertEqual(total, 5)
        self.assertEqual([i["incident_id"] for i in items], ids[-2:])
        mine, total_mine = self.store.list_page(limit=10, only_assigned_to="R2")
        self.assertEqual((mine, total_mine), ((), 0))


if __name__ == "__main__":
    unittest.main()
