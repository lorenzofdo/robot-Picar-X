"""Zonas del mapa y responsables."""

import json
import tempfile
import unittest
from pathlib import Path

from robotica.zones import EXAMPLE_PATH, NO_ZONE_ID, load_zones, parse_zone_map

ROOT = Path(__file__).resolve().parent.parent


def sample() -> dict:
    return json.loads((ROOT / EXAMPLE_PATH).read_text(encoding="utf-8"))


class ZonesTests(unittest.TestCase):
    def setUp(self):
        self.zones = load_zones(ROOT / EXAMPLE_PATH)

    def test_example_has_three_zones_and_generic_aliases(self):
        self.assertEqual((self.zones.width_cm, self.zones.height_cm), (400.0, 300.0))
        self.assertEqual(len(self.zones.zones), 3)
        self.assertEqual({r.alias for r in self.zones.responsibles},
                         {"Responsable A", "Responsable B", "Responsable C"})

    def test_zone_for_and_assignees(self):
        zone = self.zones.zone_for(50, 20)
        self.assertEqual(zone.zone_id, "Z1")
        self.assertEqual(self.zones.assignees(zone), ("R1",))
        self.assertEqual(self.zones.zone_for(300, 100).zone_id, "Z3")
        self.assertEqual(self.zones.assignees(self.zones.zone_for(300, 100)), ("R3", "R2"))

    def test_outside_map_falls_back_to_default(self):
        self.assertIsNone(self.zones.zone_for(900, 0))
        self.assertEqual(self.zones.locate(900, 0), (NO_ZONE_ID, ("R1",)))
        self.assertEqual(self.zones.locate(float("nan"), 0), (NO_ZONE_ID, ("R1",)))

    def test_border_belongs_to_first_zone(self):
        self.assertEqual(self.zones.zone_for(200, 0).zone_id, "Z1")

    def test_alias_lookup(self):
        self.assertEqual(self.zones.alias_of("R2"), "Responsable B")
        self.assertIsNone(self.zones.alias_of("R9"))

    def test_invalid_configs_are_rejected(self):
        def mutate(fn):
            data = sample()
            fn(data)
            return data
        bad = [
            mutate(lambda d: d["zonas"][0].update(x_cm=[10, 5])),
            mutate(lambda d: d["zonas"][0].update(responsables=["R9"])),
            mutate(lambda d: d["zonas"][1].update(id="Z1")),
            mutate(lambda d: d.update(por_defecto=[])),
            mutate(lambda d: d["mapa"].update(ancho_cm=0)),
            mutate(lambda d: d["responsables"].append({"id": "R1", "alias": "x"})),
            mutate(lambda d: d["zonas"][0].update(id=NO_ZONE_ID)),
            [],
        ]
        for data in bad:
            with self.subTest(data=str(data)[:60]):
                with self.assertRaises(ValueError):
                    parse_zone_map(data)

    def test_load_errors_do_not_leak_content(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "z.json"
            path.write_text("{no json", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_zones(path)
            with self.assertRaises(ValueError):
                load_zones(Path(tmp) / "no_existe.json")


if __name__ == "__main__":
    unittest.main()
