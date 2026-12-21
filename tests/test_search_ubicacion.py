"""Ubicación de la basura: proyección al suelo, método anotado y dedup por posición estimada."""

from __future__ import annotations

import json
import math
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

from robotica.camera_grabber import Frame
from robotica.floor_projection import CameraCalibration, load_calibration
from robotica.incident_log import IncidentLog
from robotica.residue_locator import MapPose, locate_in_frame, pick_pixel
from robotica.search_inspect import Inspector, pose_for_residue
from robotica.search_runner import _projected
from robotica.search_types import RESIDUE_AHEAD_CM
from robotica.zones import load_zones

CAL = CameraCalibration(320, 240, 10.0, 70.0, 55.0)
FRAME = Frame(320, 240, bytes((120, 120, 120)) * (320 * 240))
CENTER_BOX = (150, 100, 20, 40)  # centro u=160; v = 100 + 0.75*40 = 130 (cerca del centro vertical)
ZONES = Path(__file__).resolve().parent.parent / "config" / "zonas.example.json"


def center_box_for_v(v: float) -> tuple[float, float, float, float]:
    return (150.0, v - 15.0, 20.0, 20.0)  # v = y + 0.75 * 20


class ProjectionTests(unittest.TestCase):
    def test_camara_recta_con_tilt_45_pone_la_basura_a_la_altura_en_cm(self) -> None:
        # píxel central, tilt -45: ángulo al suelo 45 grados -> distancia = altura
        box = (150.0, 120.0 - 15.0, 20.0, 20.0)
        sight = locate_in_frame(FRAME, box, 0.0, -45.0, MapPose(0, 0, 0), CAL)
        self.assertAlmostEqual(sight.x_cm, 10.0, delta=0.5)
        self.assertAlmostEqual(sight.y_cm, 0.0, delta=0.5)
        self.assertEqual(sight.anchor, "caja")

    def test_pan_a_la_derecha_desplaza_y_positiva(self) -> None:
        box = (150.0, 105.0, 20.0, 20.0)
        sight = locate_in_frame(FRAME, box, 30.0, -45.0, MapPose(0, 0, 0), CAL)
        self.assertAlmostEqual(sight.x_cm, 8.66, delta=0.5)
        self.assertAlmostEqual(sight.y_cm, 5.0, delta=0.5)

    def test_rumbo_90_y_180_rotan_en_sentido_horario(self) -> None:
        box = (150.0, 105.0, 20.0, 20.0)
        s90 = locate_in_frame(FRAME, box, 30.0, -45.0, MapPose(100, 50, 90), CAL)
        self.assertAlmostEqual(s90.x_cm, 100 - 5.0, delta=0.5)  # la derecha del robot es -x
        self.assertAlmostEqual(s90.y_cm, 50 + 8.66, delta=0.5)
        s180 = locate_in_frame(FRAME, box, 30.0, -45.0, MapPose(100, 50, 180), CAL)
        self.assertAlmostEqual(s180.x_cm, 100 - 8.66, delta=0.5)
        self.assertAlmostEqual(s180.y_cm, 50 - 5.0, delta=0.5)

    def test_pixel_mas_abajo_queda_mas_cerca(self) -> None:
        low = locate_in_frame(FRAME, center_box_for_v(200), 0.0, -30.0, MapPose(0, 0, 0), CAL)
        high = locate_in_frame(FRAME, center_box_for_v(120), 0.0, -30.0, MapPose(0, 0, 0), CAL)
        self.assertLess(low.x_cm, high.x_cm)

    def test_incertidumbre_suma_odometria_calibracion_y_distancia(self) -> None:
        box = (150.0, 105.0, 20.0, 20.0)
        sight = locate_in_frame(FRAME, box, 0.0, -45.0, MapPose(0, 0, 0), CAL, calibration_error_cm=3.0,
                                odometry_uncertainty_cm=10.0)
        self.assertAlmostEqual(sight.uncertainty_cm, 13.0 + 0.08 * 10.0, delta=0.2)

    def test_sin_caja_ni_blob_usa_centro_inferior(self) -> None:
        u, v, anchor = pick_pixel(FRAME, None)
        self.assertEqual((u, anchor), (160.0, "centro_inferior"))
        self.assertGreater(v, 200)

    def test_caja_invalida_cae_a_centro_inferior(self) -> None:
        self.assertEqual(pick_pixel(FRAME, (1, 2, -3, 4))[2], "centro_inferior")
        self.assertEqual(pick_pixel(FRAME, "basura")[2], "centro_inferior")

    def test_sobre_el_horizonte_o_muy_lejos_no_hay_estimacion(self) -> None:
        box = (150.0, 5.0, 20.0, 20.0)
        self.assertIsNone(locate_in_frame(FRAME, box, 0.0, 20.0, MapPose(0, 0, 0), CAL))
        far = CameraCalibration(320, 240, 20.0, 70.0, 55.0)
        self.assertIsNone(locate_in_frame(FRAME, (150.0, 0.0, 20.0, 1.0), 0.0, -26.0, MapPose(0, 0, 0), far))

    def test_carga_de_calibracion(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "cal.json"
            self.assertIsNone(load_calibration(path))
            self.assertIsNone(load_calibration(None))
            path.write_text("{no es json", encoding="utf-8")
            self.assertIsNone(load_calibration(path))
            path.write_text(json.dumps({**CAL.__dict__, "error_medio_cm": 2.5}), encoding="utf-8")
            camera, error = load_calibration(path)
            self.assertEqual((camera, error), (CAL, 2.5))

    def test_constante_de_proyeccion_igual_a_la_del_runner(self) -> None:
        import robotica.search_inspect as module
        self.assertEqual(module.RESIDUE_AHEAD_CM, RESIDUE_AHEAD_CM)


class InspectorLocationTests(unittest.TestCase):
    def make(self, *, calibration=CAL, box=CENTER_BOX, **kw):  # noqa: ANN001, ANN201
        base = Path(tempfile.mkdtemp())
        local = SimpleNamespace(category="plastico", confidence=0.9, box=box, model_sha256=None, decision="INCIDENCIA",
                                scores={}, can_report_ok=True, reason="")
        self.t = [0.0]
        return Inspector(photo_dir=base / "f", save_photo=lambda frame, path: path.write_bytes(b"x"),
                         classify_photo=lambda path: local, incident_log=IncidentLog(base / "i.jsonl"),
                         zones=load_zones(ZONES), station_id="B", monotonic=lambda: self.t[0], inline=True,
                         calibration=calibration, **kw)

    def run_inspection(self, inspector, pose, aim=(0.0, -45.0)):  # noqa: ANN001, ANN201
        inspector.start(FRAME, pose, distance_cm=40.0, aim=aim)
        return inspector.poll()

    def incident(self, inspector):  # noqa: ANN001, ANN201
        return IncidentLog(inspector._log.path).load().incidents[-1]  # noqa: SLF001

    def test_con_calibracion_anota_posicion_de_la_basura_y_pose_del_robot(self) -> None:
        inspector = self.make(box=(150.0, 105.0, 20.0, 20.0), odometry_uncertainty_cm=5.0)
        out = self.run_inspection(inspector, (100.0, 20.0, 0.0))
        self.assertTrue(out.marked)
        loc = self.incident(inspector).location
        self.assertEqual(loc["metodo"], "proyeccion")
        self.assertAlmostEqual(loc["x_cm"], 110.0, delta=0.5)
        self.assertAlmostEqual(loc["y_cm"], 20.0, delta=0.5)
        self.assertEqual(loc["robot"], {"x_cm": 100.0, "y_cm": 20.0, "rumbo_deg": 0.0})
        self.assertGreater(loc["incertidumbre_cm"], 5.0)
        self.assertEqual(loc["fuente"], "estimada")
        self.assertAlmostEqual(out.residue_xy[0], 110.0, delta=0.5)

    def test_sin_calibracion_usa_pose_del_robot_y_lo_marca(self) -> None:
        inspector = self.make(calibration=None)
        out = self.run_inspection(inspector, (100.0, 20.0, 30.0))
        loc = self.incident(inspector).location
        self.assertEqual((loc["x_cm"], loc["y_cm"], loc["rumbo_deg"]), (100.0, 20.0, 30.0))
        self.assertEqual(loc["metodo"], "pose_robot")
        self.assertIsNone(out.residue_xy)

    def test_sin_apuntado_conocido_usa_pose_del_robot(self) -> None:
        inspector = self.make()
        inspector.start(FRAME, (1.0, 2.0, 0.0), distance_cm=None)
        inspector.poll()
        self.assertEqual(self.incident(inspector).location["metodo"], "pose_robot")

    def test_proveedor_de_apuntado(self) -> None:
        inspector = self.make(aim_provider=lambda: (0.0, -45.0), box=(150.0, 105.0, 20.0, 20.0))
        inspector.start(FRAME, (0.0, 0.0, 0.0), distance_cm=None)
        inspector.poll()
        self.assertEqual(self.incident(inspector).location["metodo"], "proyeccion")

    def test_formato_antiguo_de_la_app_sigue_presente(self) -> None:
        inspector = self.make()
        self.run_inspection(inspector, (1.0, 2.0, 0.0))
        data = self.incident(inspector).to_dict()["location"]
        for key in ("x_cm", "y_cm", "rumbo_deg", "fuente"):
            self.assertIn(key, data)

    def test_dedup_usa_la_posicion_estimada_no_la_pose(self) -> None:
        seen = []
        inspector = self.make(box=(150.0, 105.0, 20.0, 20.0))
        inspector.set_suppress(lambda pose: seen.append(pose) or None)
        self.run_inspection(inspector, (100.0, 20.0, 0.0))
        projected = _projected(seen[0])  # lo que calcula el runner
        self.assertAlmostEqual(projected[0], 110.0, delta=0.5)
        self.assertAlmostEqual(projected[1], 20.0, delta=0.5)

    def test_registro_devuelve_poses_que_proyectan_a_la_basura(self) -> None:
        inspector = self.make(box=(150.0, 105.0, 20.0, 20.0))
        self.run_inspection(inspector, (100.0, 20.0, 90.0), aim=(0.0, -45.0))
        spot = _projected(inspector.recorded_locations()[0])
        self.assertAlmostEqual(spot[0], 100.0, delta=0.5)
        self.assertAlmostEqual(spot[1], 30.0, delta=0.5)

    def test_registro_con_pose_robot_se_devuelve_tal_cual(self) -> None:
        inspector = self.make(calibration=None)
        self.run_inspection(inspector, (100.0, 20.0, 30.0))
        self.assertEqual(inspector.recorded_locations(), [(100.0, 20.0, 30.0)])

    def test_pose_for_residue_es_inversa_de_projected(self) -> None:
        for heading in (0.0, 90.0, 180.0, 270.0, 33.0):
            xy = _projected(pose_for_residue((12.0, -7.0), heading))
            self.assertTrue(math.isclose(xy[0], 12.0, abs_tol=1e-9) and math.isclose(xy[1], -7.0, abs_tol=1e-9))

    def test_incidencia_antigua_sin_metodo_sigue_cargando(self) -> None:
        base = Path(tempfile.mkdtemp())
        log = IncidentLog(base / "i.jsonl")
        result = log.record(decision="INCIDENCIA", confidence=0.9, category="plastico", reason="r", station_id="B",
                   now=datetime.now(timezone.utc), photo=None, model_sha256=None,
                   location={"x_cm": 1, "y_cm": 2, "rumbo_deg": 0})
        self.assertTrue(result.ok, result.reason)
        loc = IncidentLog(base / "i.jsonl").load().incidents[0].location
        self.assertNotIn("metodo", loc)


if __name__ == "__main__":
    unittest.main()
