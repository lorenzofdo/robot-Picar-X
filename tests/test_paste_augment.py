"""Pruebas de paste_augment(_core). Las que necesitan numpy/Pillow se omiten si no están."""
import contextlib
import io
import random
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import dataset_split as ds  # noqa: E402
import paste_augment_core as core  # noqa: E402

if core.HAS_IMAGING:
    import numpy as np
    from PIL import Image
    import paste_augment as cli  # noqa: E402

needs_imaging = unittest.skipUnless(core.HAS_IMAGING, "requiere numpy y Pillow")


class NamingTests(unittest.TestCase):
    def test_realwaste_group_has_no_underscores(self):
        group = core.object_group("metal", "realwaste_metal_Metal_12")
        self.assertEqual(group, "rw-metal-metal-12")
        self.assertNotIn("_", group)

    def test_own_photo_keeps_its_object_id(self):
        self.assertEqual(core.object_group("plastico", "plastico_Botella1_20260101T101010_3"), "own-botella1")

    def test_file_name_format_and_split_group(self):
        name = core.paste_file_name("carton_papel", "rw-carton-papel-x1", 2)
        self.assertEqual(name, "carton_papel_rw-carton-papel-x1_paste2.jpg")
        self.assertEqual(ds.group_of("carton_papel", name), "carton_papel:rw-carton-papel-x1")

    def test_all_pastes_of_one_object_share_group(self):
        group = core.object_group("vidrio", "realwaste_vidrio_Glass_7")
        groups = {ds.group_of("vidrio", core.paste_file_name("vidrio", group, k)) for k in (1, 2, 3)}
        self.assertEqual(len(groups), 1)

    def test_clean_class_groups_by_background(self):
        group = core.background_group("Madera Clara_01")
        name = core.paste_file_name("sin_residuo", group, 4)
        self.assertEqual(name, "sin_residuo_fondo-madera-clara-01_paste4.jpg")
        self.assertEqual(ds.group_of("sin_residuo", name), "sin_residuo:fondo-madera-clara-01")

    def test_group_with_underscore_is_rejected(self):
        with self.assertRaises(ValueError):
            core.paste_file_name("metal", "a_b", 1)


class GeometryTests(unittest.TestCase):
    def test_params_stay_in_requested_ranges(self):
        rng = random.Random(0)
        for _ in range(200):
            p = core.sample_paste_params(rng)
            self.assertTrue(0.20 <= p.width_frac <= 0.70)
            self.assertTrue(-20 <= p.angle <= 20)
            self.assertTrue(2 <= p.feather <= 4)
            self.assertTrue(0.2 <= p.shadow_opacity <= 0.4)

    def test_params_are_reproducible(self):
        self.assertEqual(core.sample_paste_params(random.Random(3)), core.sample_paste_params(random.Random(3)))

    def test_scaled_size_uses_width_fraction(self):
        self.assertEqual(core.scaled_size(100, 50, 0.5, 200), (100, 50))

    def test_scaled_size_limits_tall_objects(self):
        width, height = core.scaled_size(10, 100, 0.7, 200)
        self.assertLessEqual(height, 0.9 * 200 + 1)
        self.assertLess(width, 0.7 * 200)

    def test_bottom_stays_in_lower_half_and_inside(self):
        rng = random.Random(1)
        for _ in range(200):
            w, h = rng.randint(10, 150), rng.randint(10, 150)
            x, y = core.placement(300, w, h, rng.random(), rng.random())
            self.assertGreaterEqual(x, 0)
            self.assertLessEqual(x + w, 300)
            self.assertGreaterEqual(y, 0)
            self.assertLessEqual(y + h, 300)
            self.assertGreaterEqual(y + h, 150)

    def test_brightness_gain_is_mild_and_neutral_when_equal(self):
        self.assertEqual(core.brightness_gain(100, 100), 1.0)
        self.assertEqual(core.brightness_gain(10, 250), 1.12)
        self.assertEqual(core.brightness_gain(250, 10), 0.88)
        self.assertEqual(core.brightness_gain(0, 50), 1.0)

    def test_mask_validation_thresholds(self):
        self.assertIsNone(core.validate_mask_stats(0.30, 0.0))
        self.assertEqual(core.validate_mask_stats(0.0, 0.0), "vacia")
        self.assertEqual(core.validate_mask_stats(0.02, 0.0), "area_pequena")
        self.assertEqual(core.validate_mask_stats(0.90, 0.0), "area_grande")
        self.assertEqual(core.validate_mask_stats(0.30, 0.5), "toca_borde")


def _scene(size=120, box=(40, 35, 90, 85), color=(200, 30, 40)):
    """Fondo gris con degradado suave y un cuadrado de color."""
    yy, xx = np.mgrid[0:size, 0:size]
    base = 150 + (xx + yy) * 0.15
    array = np.stack([base, base, base], axis=-1).astype(np.uint8)
    left, top, right, bottom = box
    array[top:bottom, left:right] = color
    return Image.fromarray(array, "RGB"), box


@needs_imaging
class SegmentationTests(unittest.TestCase):
    def test_threshold_finds_object_on_gradient_background(self):
        image, (left, top, right, bottom) = _scene()
        mask = core.segment_threshold(image)
        truth = np.zeros(mask.shape, dtype=bool)
        truth[top:bottom, left:right] = True
        iou = (mask & truth).sum() / (mask | truth).sum()
        self.assertGreater(iou, 0.9)
        self.assertIsNone(core.validate_mask(mask))

    def test_uniform_image_gives_no_valid_mask(self):
        image = Image.new("RGB", (100, 100), (120, 120, 120))
        self.assertIsNotNone(core.validate_mask(core.segment_threshold(image)))

    def test_mask_touching_border_is_rejected(self):
        mask = np.zeros((100, 100), dtype=bool)
        mask[:, :50] = True
        self.assertEqual(core.validate_mask(mask), "toca_borde")

    def test_keep_largest_and_fill_removes_specks_and_fills_holes(self):
        mask = np.zeros((40, 40), dtype=bool)
        mask[10:30, 10:30] = True
        mask[18:22, 18:22] = False   # hueco
        mask[2, 2] = True            # mota
        result = core.keep_largest_and_fill(mask)
        self.assertTrue(result[20, 20])
        self.assertFalse(result[2, 2])

    def test_lab_distance_discounts_darkening(self):
        lab = core.rgb_to_lab(np.array([[[100, 100, 100], [200, 100, 100]]], dtype=float))
        background = core.rgb_to_lab(np.array([[200, 200, 200]], dtype=float))[0]
        dark, colored = core.lab_distance(lab[0], background)
        self.assertGreater(colored, 0)
        self.assertGreater(dark, 0)

    def test_crop_to_mask_matches_bounding_box(self):
        image, (left, top, right, bottom) = _scene()
        mask = np.zeros((120, 120), dtype=bool)
        mask[top:bottom, left:right] = True
        obj, alpha = core.crop_to_mask(image, mask, margin=0)
        self.assertEqual(obj.size, (right - left, bottom - top))
        self.assertEqual(alpha.size, obj.size)


@needs_imaging
class CompositionTests(unittest.TestCase):
    def setUp(self):
        self.obj = Image.new("RGB", (60, 60), (200, 30, 40))
        self.alpha = Image.new("L", (60, 60), 0)
        self.alpha.paste(255, (4, 4, 56, 56))  # como crop_to_mask: el objeto deja margen transparente
        self.background = Image.new("RGB", (200, 200), (40, 90, 150))

    def params(self, **changes):
        base = dict(width_frac=0.4, angle=0.0, flip=False, feather=3.0, shadow=False, shadow_opacity=0.3,
                    shadow_offset=0.05, x_frac=0.5, bottom_frac=0.5)
        base.update(changes)
        return core.PasteParams(**base)

    def test_output_size_and_object_hue_are_preserved(self):
        out = core.compose(self.obj, self.alpha, self.background, self.params())
        self.assertEqual(out.size, (200, 200))
        array = np.asarray(out).astype(int)
        red = array[..., 0] > array[..., 2] + 60
        self.assertTrue(red.any())
        ys, xs = np.nonzero(red)
        pixel = array[int(ys.mean()), int(xs.mean())]
        ratio = pixel / np.array([200, 30, 40])
        self.assertLess(ratio.max() - ratio.min(), 0.05)  # misma proporción RGB: mismo tono

    def test_object_is_within_requested_width(self):
        out = np.asarray(core.compose(self.obj, self.alpha, self.background, self.params(width_frac=0.5)))
        red = out[..., 0] > out[..., 2] + 60
        self.assertLessEqual(red.any(axis=0).sum(), 0.5 * 200 + 1)
        self.assertGreaterEqual(red.any(axis=0).sum(), 0.5 * 200 - 8)

    def test_edge_is_feathered_without_gray_halo(self):
        out = np.asarray(core.compose(self.obj, self.alpha, self.background, self.params())).astype(int)
        mixed = (out[..., 0] > 60) & (out[..., 0] < 180)
        self.assertTrue(mixed.any())  # hay transición
        # ningún píxel de transición es más oscuro que ambos extremos (halo gris/negro)
        luminance = out.sum(axis=-1)
        low = min(luminance[0, 0], 200 + 30 + 40)
        self.assertGreaterEqual(luminance[mixed].min(), low - 15)

    def test_shadow_darkens_background_next_to_object(self):
        plain = np.asarray(core.compose(self.obj, self.alpha, self.background, self.params())).astype(int)
        shaded = np.asarray(core.compose(self.obj, self.alpha, self.background,
                                         self.params(shadow=True, shadow_opacity=0.4))).astype(int)
        self.assertLess(shaded.sum(), plain.sum())

    def test_background_variation_keeps_size_and_is_reproducible(self):
        source = Image.new("RGB", (300, 200), (90, 120, 60))
        first = core.vary_background(source, 64, random.Random(5))
        second = core.vary_background(source, 64, random.Random(5))
        self.assertEqual(first.size, (64, 64))
        self.assertEqual(first.tobytes(), second.tobytes())


@needs_imaging
class CliTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.dataset, self.backgrounds, self.output = root / "dataset", root / "fondos", root / "salida"
        for class_name in ("metal", "plastico"):
            (self.dataset / class_name).mkdir(parents=True)
            for n in range(3):
                image, _ = _scene(size=96, box=(30 + n, 30, 70, 70))
                image.save(self.dataset / class_name / f"realwaste_{class_name}_Obj_{n}.jpg")
        (self.dataset / "ATTRIBUTION.txt").write_text("Fotos RealWaste CC BY 4.0", encoding="utf-8")
        self.backgrounds.mkdir()
        for n, color in enumerate(((200, 180, 60), (40, 120, 90))):
            Image.new("RGB", (200, 150), color).save(self.backgrounds / f"fondo {n}.png")

    def run_cli(self, *extra):
        argv = ["--dataset", str(self.dataset), "--fondos", str(self.backgrounds), "--salida", str(self.output),
                "--segmentador", "umbral", "--tam", "64", "--por-imagen", "2", *extra]
        with contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(argv)
        return code, out.getvalue()

    def test_generates_expected_files_and_groups(self):
        code, text = self.run_cli("--sin-residuo", "4")
        self.assertEqual(code, 0, text)
        names = sorted(p.name for p in self.output.rglob("*.jpg"))
        self.assertEqual(len([n for n in names if n.startswith("metal_")]), 6)
        self.assertEqual(len([n for n in names if n.startswith("sin_residuo_")]), 4)
        metal = [n for n in names if n.startswith("metal_")]
        groups = {ds.group_of("metal", n) for n in metal}
        self.assertEqual(len(groups), 3)  # 3 objetos, 2 composiciones cada uno
        clean_groups = {ds.group_of("sin_residuo", n) for n in names if n.startswith("sin_residuo_")}
        self.assertEqual(len(clean_groups), 2)  # un grupo por fondo
        with Image.open(self.output / "metal" / metal[0]) as sample:
            self.assertEqual(sample.size, (64, 64))

    def test_attribution_copied_and_missing_background_credit_warned(self):
        code, text = self.run_cli("--sin-residuo", "1")
        self.assertEqual(code, 0)
        attribution = (self.output / "ATTRIBUTION.txt").read_text(encoding="utf-8")
        self.assertIn("RealWaste CC BY 4.0", attribution)
        self.assertIn("NO DOCUMENTADA", attribution)
        self.assertIn("AVISO", text)

    def test_background_credit_is_included_when_present(self):
        (self.backgrounds / "ATTRIBUTION.txt").write_text("Fondos propios, CC0", encoding="utf-8")
        self.run_cli("--sin-residuo", "1")
        self.assertIn("Fondos propios, CC0", (self.output / "ATTRIBUTION.txt").read_text(encoding="utf-8"))

    def test_same_seed_gives_identical_output(self):
        self.run_cli("--sin-residuo", "2", "--semilla", "7")
        first = {p.name: p.read_bytes() for p in self.output.rglob("*.jpg")}
        self.run_cli("--sin-residuo", "2", "--semilla", "7")
        second = {p.name: p.read_bytes() for p in self.output.rglob("*.jpg")}
        self.assertEqual(first, second)

    def test_rejected_masks_are_counted_and_mask_cache_written(self):
        Image.new("RGB", (96, 96), (120, 120, 120)).save(self.dataset / "metal" / "realwaste_metal_Vacia_0.jpg")
        cache = self.output.parent / "mascaras"
        code, text = self.run_cli("--sin-residuo", "0", "--cache-mascaras", str(cache))
        self.assertEqual(code, 0, text)
        self.assertIn("rechazadas 1", text)
        self.assertTrue((cache / "metal" / "realwaste_metal_Obj_0.umbral.png").is_file())

    def test_mosaic_is_written(self):
        mosaic = self.output.parent / "mosaico.jpg"
        code, _ = self.run_cli("--sin-residuo", "4", "--mosaico", str(mosaic))
        self.assertEqual(code, 0)
        self.assertTrue(mosaic.is_file())
        with Image.open(mosaic) as sheet:
            self.assertEqual(sheet.size, (6 * 256, 4 * 256))

    def test_output_equal_to_dataset_is_refused(self):
        with contextlib.redirect_stdout(io.StringIO()):
            code = cli.main(["--dataset", str(self.dataset), "--fondos", str(self.backgrounds),
                             "--salida", str(self.dataset)])
        self.assertEqual(code, 2)


if __name__ == "__main__":
    unittest.main()
