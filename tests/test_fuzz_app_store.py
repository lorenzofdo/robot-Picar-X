"""Fuzz de eventos de app: los estados terminales no retroceden."""

import json
import random
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path

from robotica.app_store import AppStore, STATE_COLLECTED
from robotica.incident_log import IncidentLog
from robotica.zones import ZoneMap


class FuzzAppStoreTests(unittest.TestCase):
    def test_eventos_corruptos_no_revierten_recogida(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary); incident_path = root / "incidencias.jsonl"; app_path = root / "app.jsonl"
            log = IncidentLog(incident_path)
            created = log.record(decision="INCIDENCIA", station_id="A", now=datetime.now(timezone.utc), reason="x", confidence=.8)
            zones = ZoneMap(100, 100, (), (), ("operador",))
            store = AppStore(incidents_path=incident_path, app_path=app_path, zones=zones)
            self.assertTrue(store.collect(created.incident.incident_id, by="operador", now=datetime.now(timezone.utc)).ok)
            rng = random.Random(2605)
            with app_path.open("a", encoding="utf-8") as handle:
                for _ in range(50): handle.write("".join(chr(rng.randrange(32, 127)) for _ in range(50)) + "\n")
            self.assertEqual(AppStore(incidents_path=incident_path, app_path=app_path, zones=zones).state_of(created.incident.incident_id), STATE_COLLECTED)
