"""Validación de imágenes de cámara con JPEG sintéticos, sin cámara ni SDK.

Las imágenes se generan en archivos temporales; los tamaños son de prueba.
"""

import os
import tempfile
import unittest
from pathlib import Path

from robotica.camera_validation import CameraImageCheck, validate_camera_image


def segment(marker: int, payload: bytes) -> bytes:
    return bytes([0xFF, marker]) + (len(payload) + 2).to_bytes(2, "big") + payload


def sof(width: int, height: int, marker: int = 0xC0) -> bytes:
    # precisión 8 bits, alto, ancho, 1 componente (id 1, muestreo 1x1, tabla 0)
    payload = bytes([8]) + height.to_bytes(2, "big") + width.to_bytes(2, "big") + bytes([1, 1, 0x11, 0])
    return segment(marker, payload)


APP0 = segment(0xE0, b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00")
SOS = segment(0xDA, bytes([1, 1, 0x00, 0, 63, 0]))


def jpeg(width: int = 640, height: int = 480, *, scan_bytes: int = 2048, header: bytes | None = None) -> bytes:
    body = header if header is not None else APP0 + sof(width, height) + SOS
    return b"\xff\xd8" + body + b"\x55" * scan_bytes + b"\xff\xd9"


class CameraValidationTests(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.dir = Path(self._dir.name)

    def tearDown(self):
        self._dir.cleanup()

    def write(self, data: bytes, name: str = "foto.jpg") -> Path:
        path = self.dir / name
        path.write_bytes(data)
        return path

    def check(self, data: bytes, **options) -> CameraImageCheck:
        return validate_camera_image(self.write(data), **options)

    # --- archivo válido ---

    def test_valid_jpeg_passes_and_reports_dimensions(self):
        data = jpeg(640, 480)
        result = self.check(data)
        self.assertTrue(result.ok, result.reason)
        self.assertEqual((result.width, result.height), (640, 480))
        self.assertEqual(result.size_bytes, len(data))

    def test_accepts_str_path_and_progressive_jpeg(self):
        path = self.write(jpeg(header=APP0 + sof(320, 240, marker=0xC2) + SOS))
        result = validate_camera_image(str(path))
        self.assertTrue(result.ok, result.reason)
        self.assertEqual((result.width, result.height), (320, 240))

    def test_fill_bytes_and_restart_markers_are_allowed(self):
        header = APP0 + b"\xff\xff" + b"\xff\xd0" + sof(64, 48) + SOS
        self.assertTrue(self.check(jpeg(header=header)).ok)

    def test_huffman_table_is_not_mistaken_for_frame_header(self):
        dht = segment(0xC4, bytes([0]) + bytes(16))
        result = self.check(jpeg(header=APP0 + dht + sof(800, 600) + SOS))
        self.assertTrue(result.ok, result.reason)
        self.assertEqual((result.width, result.height), (800, 600))

    def test_dimensions_meeting_minimum_pass(self):
        self.assertTrue(self.check(jpeg(640, 480), min_width=640, min_height=480).ok)

    # --- archivo existente ---

    def test_missing_file_fails_without_raising(self):
        result = validate_camera_image(self.dir / "no_existe.jpg")
        self.assertFalse(result.ok)
        self.assertIn("no existe", result.reason)
        self.assertIsNone(result.size_bytes)

    def test_directory_is_not_a_valid_image(self):
        result = validate_camera_image(self.dir)
        self.assertFalse(result.ok)
        self.assertIn("archivo normal", result.reason)

    def test_invalid_path_type_fails_without_raising(self):
        for value in (None, 123):
            with self.subTest(path=value):
                self.assertFalse(validate_camera_image(value).ok)

    @unittest.skipIf(os.name == "nt" or (hasattr(os, "geteuid") and os.geteuid() == 0),
                     "los permisos no impiden la lectura como root o en Windows")
    def test_unreadable_file_fails_without_raising(self):
        path = self.write(jpeg())
        path.chmod(0)
        try:
            result = validate_camera_image(path)
        finally:
            path.chmod(0o600)
        self.assertFalse(result.ok)
        self.assertIn("no se pudo leer", result.reason)

    # --- tamaño ---

    def test_empty_file_fails(self):
        result = self.check(b"")
        self.assertFalse(result.ok)
        self.assertEqual(result.size_bytes, 0)

    def test_file_below_min_bytes_fails(self):
        data = jpeg(scan_bytes=10)
        result = self.check(data, min_bytes=len(data) + 1)
        self.assertFalse(result.ok)
        self.assertIn("mínimo", result.reason)

    def test_file_at_min_bytes_passes(self):
        data = jpeg(scan_bytes=10)
        self.assertTrue(self.check(data, min_bytes=len(data)).ok)

    def test_file_above_max_bytes_fails(self):
        data = jpeg()
        result = self.check(data, max_bytes=len(data) - 1, min_bytes=1)
        self.assertFalse(result.ok)
        self.assertIn("máximo", result.reason)

    # --- estructura JPEG ---

    def test_non_jpeg_content_fails(self):
        for name, data in {
            "png": b"\x89PNG\r\n\x1a\n" + bytes(2048),
            "texto": b"no es una imagen " * 100,
            "solo_soi": b"\xff\xd8" + bytes(2048),
        }.items():
            with self.subTest(contenido=name):
                result = self.check(data)
                self.assertFalse(result.ok)
                self.assertIn("inicio", result.reason)

    def test_missing_end_marker_fails(self):
        result = self.check(jpeg()[:-2])
        self.assertFalse(result.ok)
        self.assertIn("fin", result.reason)

    def test_truncated_photo_fails(self):
        # Simula una foto cortada a mitad de la cabecera, con un FF D9 casual al final.
        data = jpeg()
        truncated = data[:20] + b"\xff\xd9"
        self.assertFalse(self.check(truncated, min_bytes=1).ok)

    def test_segment_length_beyond_file_fails(self):
        bad = b"\xff\xe0\x7f\xff" + b"JFIF"
        result = self.check(jpeg(header=bad + sof(10, 10) + SOS))
        self.assertFalse(result.ok)
        self.assertIn("longitud", result.reason)

    def test_garbage_between_segments_fails(self):
        result = self.check(jpeg(header=APP0 + b"\x00\x12" + sof(10, 10) + SOS))
        self.assertFalse(result.ok)
        self.assertIn("marcador", result.reason)

    def test_missing_frame_header_fails(self):
        result = self.check(jpeg(header=APP0 + SOS))
        self.assertFalse(result.ok)
        self.assertIn("SOF", result.reason)

    def test_missing_scan_fails(self):
        result = self.check(jpeg(header=APP0 + sof(10, 10), scan_bytes=0), min_bytes=1)
        self.assertFalse(result.ok)
        self.assertIn("SOS", result.reason)

    def test_short_frame_header_fails(self):
        result = self.check(jpeg(header=APP0 + segment(0xC0, b"\x08\x00\x10") + SOS))
        self.assertFalse(result.ok)
        self.assertIn("corta", result.reason)

    def test_zero_dimensions_fail(self):
        for width, height in ((0, 480), (640, 0)):
            with self.subTest(width=width, height=height):
                result = self.check(jpeg(width, height))
                self.assertFalse(result.ok)
                self.assertIn("nulas", result.reason)

    def test_scan_without_image_data_fails(self):
        result = self.check(jpeg(scan_bytes=0), min_bytes=1)
        self.assertFalse(result.ok)
        self.assertIn("datos de imagen", result.reason)

    # --- dimensiones mínimas ---

    def test_image_smaller_than_required_fails_and_reports_size(self):
        for options in ({"min_width": 641}, {"min_height": 481}):
            with self.subTest(**options):
                result = self.check(jpeg(640, 480), **options)
                self.assertFalse(result.ok)
                self.assertEqual((result.width, result.height), (640, 480))
                self.assertIn("640x480", result.reason)

    # --- configuración ---

    def test_invalid_thresholds_raise_value_error(self):
        path = self.write(jpeg())
        for name, value in (
            ("min_bytes", 0),
            ("min_bytes", -1),
            ("min_bytes", 1.5),
            ("min_bytes", True),
            ("max_bytes", 0),
            ("max_bytes", "100"),
            ("min_width", 0),
            ("min_height", -5),
            ("min_width", float("nan")),
        ):
            with self.subTest(**{name: value}):
                with self.assertRaises(ValueError):
                    validate_camera_image(path, **{name: value})

    def test_max_below_min_raises_value_error(self):
        with self.assertRaises(ValueError):
            validate_camera_image(self.write(jpeg()), min_bytes=100, max_bytes=99)

    def test_result_is_immutable(self):
        result = self.check(jpeg())
        with self.assertRaises(AttributeError):
            result.ok = False


if __name__ == "__main__":
    unittest.main()
