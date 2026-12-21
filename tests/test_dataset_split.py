"""Pruebas de tools/dataset_split.py: división por zona para TODAS las clases (solo stdlib)."""
import sys
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import dataset_split as ds  # noqa: E402

CLASSES = ["sin_residuo", "carton_papel", "plastico", "metal"]


def own(class_name: str, group: str, n: int) -> Path:
    return Path(f"{class_name}/{class_name}_{group}_20261201T1000{n:02d}_{n:03d}.jpg")


def zone_dataset(zones: int = 10, objects: int = 2, photos: int = 3) -> dict[str, list[Path]]:
    """Cada zona tiene fotos de todas las clases (mismo fondo); varios objetos por zona."""
    files: dict[str, list[Path]] = {name: [] for name in CLASSES}
    for zone in range(1, zones + 1):
        for name in CLASSES:
            if name == "sin_residuo":
                files[name] += [own(name, f"z{zone:02d}", n) for n in range(photos)]
                continue
            for obj in range(1, objects + 1):
                files[name] += [own(name, f"z{zone:02d}-o{obj:02d}", n) for n in range(photos)]
    return files


def zones_by_split(splits) -> dict[str, set[str]]:
    result = {}
    for split, items in splits.items():
        result[split] = {ds.zone_of(path.name.split("_20261201")[0].rsplit("_", 1)[-1]) for path, _ in items}
    return result


class GroupOfTests(unittest.TestCase):
    def test_zone_and_zone_object_share_the_zone_key_for_every_class(self):
        self.assertEqual(ds.group_of("sin_residuo", own("sin_residuo", "z03", 0).name), "z03")
        self.assertEqual(ds.group_of("metal", own("metal", "z03-o12", 0).name), "z03")
        self.assertEqual(ds.group_of("carton_papel", own("carton_papel", "z03-o01", 1).name), "z03")

    def test_zone_helpers(self):
        self.assertEqual(ds.zone_of("z07-o3"), "z07")
        self.assertEqual(ds.zone_of("Z10"), "z10")
        for old in ("suelo-01", "zona-3", "z", "z03-x1", "obj-z03", "fondo-madera", "rw-metal-1", "z03-o"):
            with self.subTest(grupo=old):
                self.assertIsNone(ds.zone_of(old))

    def test_old_group_names_keep_their_per_class_key(self):
        self.assertEqual(ds.group_of("sin_residuo", "sin_residuo_suelo-01_20261119T183000_001.jpg"),
                         "sin_residuo:suelo-01")
        self.assertEqual(ds.group_of("metal", "realwaste_metal_12.jpg"), "realwaste_metal_12")
        self.assertEqual(ds.group_of("vidrio", "vidrio_rw-vidrio-x1_paste2.jpg"), "vidrio:rw-vidrio-x1")


class ZoneSplitTests(unittest.TestCase):
    def test_a_zone_never_appears_in_two_splits_across_classes(self):
        splits = ds.split_by_group(zone_dataset(), CLASSES, seed=7, val=0.15, test=0.15)
        zones = zones_by_split(splits)
        self.assertFalse(zones["train"] & zones["val"])
        self.assertFalse(zones["train"] & zones["test"])
        self.assertFalse(zones["val"] & zones["test"])
        self.assertEqual(len(zones["train"] | zones["val"] | zones["test"]), 10)

    def test_every_class_is_in_every_split(self):
        splits = ds.split_by_group(zone_dataset(), CLASSES, seed=3, val=0.15, test=0.15)
        for split, items in splits.items():
            counts = ds.count_by_class(items, CLASSES)
            with self.subTest(split=split):
                self.assertTrue(all(counts.values()), counts)

    def test_is_reproducible_and_depends_on_seed(self):
        files = zone_dataset()
        first = ds.split_by_group(files, CLASSES, seed=1, val=0.15, test=0.15)
        again = ds.split_by_group(files, CLASSES, seed=1, val=0.15, test=0.15)
        self.assertEqual(first, again)
        others = [zones_by_split(ds.split_by_group(files, CLASSES, seed=s, val=0.15, test=0.15))["test"]
                  for s in range(2, 8)]
        self.assertTrue(any(z != zones_by_split(first)["test"] for z in others))

    def test_all_photos_are_kept_once(self):
        files = zone_dataset()
        splits = ds.split_by_group(files, CLASSES, seed=5, val=0.15, test=0.15)
        names = [path for items in splits.values() for path, _ in items]
        self.assertEqual(sorted(names), sorted(p for paths in files.values() for p in paths))

    def test_zone_photos_and_old_photos_can_be_mixed(self):
        files = zone_dataset()
        for name in ("plastico", "metal"):
            files[name] += [Path(f"{name}/realwaste_{name}_{k}.jpg") for k in range(40)]
        splits = ds.split_by_group(files, CLASSES, seed=11, val=0.15, test=0.15)
        zones = zones_by_split({k: [(p, i) for p, i in v if not p.name.startswith("realwaste_")]
                                for k, v in splits.items()})
        self.assertFalse(zones["train"] & (zones["val"] | zones["test"]))
        for name in ("plastico", "metal"):
            for split in ("val", "test"):
                with self.subTest(clase=name, split=split):
                    self.assertTrue(any(p.name.startswith("realwaste_") and CLASSES[i] == name
                                        for p, i in splits[split]))


class FailLoudlyTests(unittest.TestCase):
    def test_class_without_val_or_test_samples_raises(self):
        files = zone_dataset(zones=6)
        files["metal"] = [own("metal", "lata-1", n) for n in range(5)]  # un solo grupo: todo a train
        with self.assertRaises(ValueError) as caught:
            ds.split_by_group(files, CLASSES, seed=1, val=0.15, test=0.15)
        message = str(caught.exception)
        self.assertIn("metal", message)
        self.assertIn("val", message)
        self.assertIn("test", message)

    def test_too_few_zones_raises(self):
        files = {name: [own(name, "z01", n) for n in range(4)] + [own(name, "z02", n) for n in range(4)]
                 for name in CLASSES}
        with self.assertRaises(ValueError):
            ds.split_by_group(files, CLASSES, seed=1, val=0.15, test=0.15)

    def test_check_split_coverage_names_each_missing_split(self):
        splits = {"train": [(Path("a.jpg"), 0), (Path("b.jpg"), 1)], "val": [(Path("c.jpg"), 0)],
                  "test": [(Path("d.jpg"), 0)]}
        with self.assertRaises(ValueError) as caught:
            ds.check_split_coverage(splits, ["sin_residuo", "metal"])
        self.assertIn("metal: sin val, test", str(caught.exception))
        ds.check_split_coverage({"train": [(Path("a"), 0)], "val": [(Path("b"), 0)], "test": [(Path("c"), 0)]},
                                ["sin_residuo"])


class BackwardCompatibilityTests(unittest.TestCase):
    """Con nombres antiguos (sin zona) la división es exactamente la de antes."""

    EXPECTED_VAL = [
        "metal_obj-4_20261119T183000_000.jpg", "metal_obj-4_20261119T183001_001.jpg",
        "metal_obj-4_20261119T183002_002.jpg", "plastico_obj-4_20261119T183000_000.jpg",
        "plastico_obj-4_20261119T183001_001.jpg", "plastico_obj-4_20261119T183002_002.jpg",
        "realwaste_metal_2.jpg", "realwaste_plastico_0.jpg", "sin_residuo_obj-2_20261119T183000_000.jpg",
        "sin_residuo_obj-2_20261119T183001_001.jpg", "sin_residuo_obj-2_20261119T183002_002.jpg"]
    EXPECTED_TEST = [
        "metal_obj-2_20261119T183000_000.jpg", "metal_obj-2_20261119T183001_001.jpg",
        "metal_obj-2_20261119T183002_002.jpg", "metal_obj-3_20261119T183000_000.jpg",
        "metal_obj-3_20261119T183001_001.jpg", "metal_obj-3_20261119T183002_002.jpg",
        "plastico_obj-1_20261119T183000_000.jpg", "plastico_obj-1_20261119T183001_001.jpg",
        "plastico_obj-1_20261119T183002_002.jpg", "realwaste_plastico_1.jpg",
        "sin_residuo_obj-1_20261119T183000_000.jpg", "sin_residuo_obj-1_20261119T183001_001.jpg",
        "sin_residuo_obj-1_20261119T183002_002.jpg"]

    def test_old_dataset_split_is_unchanged(self):
        classes = ["sin_residuo", "plastico", "metal"]
        files = {}
        for name in classes:
            paths = [Path(f"{name}/{name}_obj-{g}_20261119T1830{n:02d}_{n:03d}.jpg") for g in range(6) for n in range(3)]
            if name != "sin_residuo":
                paths += [Path(f"{name}/realwaste_{name}_{k}.jpg") for k in range(4)]
            files[name] = paths
        splits = ds.split_by_group(files, classes, 42, 0.15, 0.15)
        self.assertEqual(sorted(p.name for p, _ in splits["val"]), self.EXPECTED_VAL)
        self.assertEqual(sorted(p.name for p, _ in splits["test"]), self.EXPECTED_TEST)


if __name__ == "__main__":
    unittest.main()
