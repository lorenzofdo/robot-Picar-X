"""Exportación segura de fotos verificadas desde incidencias cerradas."""

import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from robotica.incident_dataset_export import export_feedback


class DatasetExportTests(unittest.TestCase):
    def test_copia_por_estado_y_evita_duplicados(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            photo = root / "capturas" / "a.jpg"
            photo.parent.mkdir(); photo.write_bytes(b"jpeg-sintetico")
            sha = hashlib.sha256(photo.read_bytes()).hexdigest()
            log = root / "incidencias.jsonl"
            events = [{"event": "creada", "incident_id": "i1", "category": "plastico", "photo": str(photo), "photo_sha256": sha},
                      {"event": "estado", "incident_id": "i1", "status": "retirada"}]
            log.write_text("\n".join(json.dumps(item) for item in events), encoding="utf-8")
            output = root / "dataset_feedback"
            self.assertEqual(export_feedback(log, output, photo_root=photo.parent)["copiadas"], 1)
            self.assertEqual(export_feedback(log, output, photo_root=photo.parent)["duplicadas"], 1)
            self.assertTrue((output / "plastico" / "a.jpg").is_file())

    def test_descartada_va_a_sin_residuo_y_respeta_solo_dudosas(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary); photo = root / "foto.jpg"; photo.write_bytes(b"x")
            log = root / "incidencias.jsonl"
            log.write_text(json.dumps({"event": "creada", "incident_id": "i2", "photo": str(photo), "category": "metal"}) + "\n" +
                           json.dumps({"event": "estado", "incident_id": "i2", "status": "descartada"}), encoding="utf-8")
            output = root / "out"
            self.assertEqual(export_feedback(log, output, photo_root=root)["copiadas"], 1)
            self.assertTrue((output / "sin_residuo" / "foto.jpg").is_file())

    def test_omite_foto_fuera_de_la_raiz_permitida(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary); photo = root / "secreto.jpg"; photo.write_bytes(b"x")
            log = root / "incidencias.jsonl"
            log.write_text(json.dumps({"event": "creada", "incident_id": "i", "photo": str(photo), "category": "metal"}) + "\n" +
                           json.dumps({"event": "estado", "incident_id": "i", "status": "retirada"}), encoding="utf-8")
            self.assertEqual(export_feedback(log, root / "out", photo_root=root / "capturas")["omitidas"], 1)


if __name__ == "__main__":
    unittest.main()
