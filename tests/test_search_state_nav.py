"""RobotStateWriter: telemetría de navegación en robot_estado.json y mapa acotado en robot_mapa.json."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from robotica.incident_app import MAX_STATE_BYTES
from robotica.search_state import MAP_FILE_NAME, MAP_MAX_BYTES, RobotStateWriter


class Clock:
    t = 0.0

    def __call__(self) -> float:
        return self.t


def writer() -> tuple[RobotStateWriter, Path]:
    base = Path(tempfile.mkdtemp())
    return RobotStateWriter(base / "robot_estado.json", monotonic=Clock()), base


class ExtraTests(unittest.TestCase):
    def test_extra_se_anade_sin_pisar_los_campos_base(self) -> None:
        state, base = writer()
        self.assertTrue(state.publish((1.0, 2.0, 3.0), "AVANZAR", None,
                                      extra={"recuperaciones": 4, "explorado": 0.25, "estado": "PISADO"}))
        data = json.loads((base / "robot_estado.json").read_text(encoding="utf-8"))
        self.assertEqual((data["recuperaciones"], data["explorado"], data["estado"]), (4, 0.25, "AVANZAR"))

    def test_extra_no_finito_se_descarta_pero_el_estado_se_publica(self) -> None:
        state, base = writer()
        self.assertTrue(state.publish((1.0, 2.0, 3.0), "A", None, extra={"explorado": float("nan")}))
        data = json.loads((base / "robot_estado.json").read_text(encoding="utf-8"))
        self.assertNotIn("explorado", data)

    def test_el_estado_sigue_limitado_a_lo_que_lee_la_app(self) -> None:
        state, base = writer()
        self.assertFalse(state.publish((1.0, 2.0, 3.0), "A", None, extra={"relleno": "x" * (MAX_STATE_BYTES + 1)}))
        self.assertFalse((base / "robot_estado.json").exists())


class MapFileTests(unittest.TestCase):
    GRID = {"width_cm": 1000.0, "cells": [[0, 0, 1], [10, 0, -1]], "target": None}

    def test_publica_el_mapa_en_su_propio_archivo_atomico(self) -> None:
        state, base = writer()
        self.assertTrue(state.publish_map(self.GRID))
        self.assertEqual(json.loads((base / MAP_FILE_NAME).read_text(encoding="utf-8")), self.GRID)
        self.assertEqual(sorted(p.name for p in base.iterdir()), [MAP_FILE_NAME])  # sin temporales

    def test_mapa_demasiado_grande_no_se_escribe(self) -> None:
        state, base = writer()
        self.assertFalse(state.publish_map({"cells": [[i, i, 1] for i in range(MAP_MAX_BYTES)]}))
        self.assertFalse((base / MAP_FILE_NAME).exists())

    def test_mapa_no_serializable_o_con_nan_no_lanza(self) -> None:
        state, _ = writer()
        self.assertFalse(state.publish_map({"x": object()}))
        self.assertFalse(state.publish_map({"x": float("nan")}))


if __name__ == "__main__":
    unittest.main()
