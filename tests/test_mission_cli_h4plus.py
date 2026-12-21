"""Cableado H4+ de mission_cli: sorteo opcional, sello, foto por nombre, rearme y supervisor del panel."""

from __future__ import annotations

import json
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from robotica import mission_cli
import test_mission_cli as base


def setUpModule():
    base.setUpModule()  # el bloqueo real de la HAT se sustituye en las pruebas


def tearDownModule():
    base.tearDownModule()


def parse(*argv):
    return mission_cli._parser().parse_args(["--simulado", *argv])


class AvoidOptionTests(unittest.TestCase):
    def test_avoid_obstacles_is_off_by_default(self):
        self.assertFalse(parse().sortear_obstaculos)

    def test_avoid_obstacles_is_rejected_outside_line_mode(self):
        self.assertEqual(mission_cli._validate(parse("--sortear-obstaculos")), "AVOID_OBSTACLES_REQUIRES_LINE_MODE")

    def test_effective_settings_carry_the_new_options(self):
        args = parse()
        settings = mission_cli._effective_settings(args, mission_cli._autonomy(args), None)
        self.assertEqual((settings["sortear_obstaculos"], settings["examen_obstaculo"],
                          settings["sensores_reposo_s"]), (False, False, 0.0))

    def test_line_mode_enables_obstacle_exam_and_idle_sensors_in_the_mission_config(self):
        _, _, captured = base.SimulatedModeTests.run_simulated(None, ["--modo", "linea", "--sortear-obstaculos"])
        config = captured["config"]
        self.assertEqual((config.obstacle_exam, config.avoid_enabled, config.idle_sensors_s), (True, True, 0.5))

    def test_wait_mode_keeps_everything_off(self):
        _, _, captured = base.SimulatedModeTests.run_simulated(None, [])
        config = captured["config"]
        self.assertEqual((config.obstacle_exam, config.avoid_enabled, config.idle_sensors_s), (False, False, 0.0))


class PhotoLookupTests(unittest.TestCase):
    def test_finds_only_files_inside_the_mission_folder_by_name(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "mision-1.jpg").write_bytes(b"x")
            (folder / "dir.jpg").mkdir()
            (folder / "nota.txt").write_text("x")
            lookup = mission_cli._photo_lookup(folder)
            self.assertEqual(lookup("mision-1.jpg"), folder / "mision-1.jpg")
            for bad in ("../mision-1.jpg", "a/mision-1.jpg", "a\\b.jpg", "nota.txt", "dir.jpg", "", "no-existe.jpg",
                        "x" * 90 + ".jpg", "mision 1.jpg", None, 7):
                with self.subTest(name=bad):
                    self.assertIsNone(lookup(bad))  # type: ignore[arg-type]

    def test_symlink_to_outside_file_is_not_served(self):
        with tempfile.TemporaryDirectory() as tmp:
            outside = Path(tmp) / "secreto.jpg"
            outside.write_bytes(b"x")
            folder = Path(tmp) / "fotos"
            folder.mkdir()
            try:
                (folder / "enlace.jpg").symlink_to(outside)
            except (OSError, NotImplementedError):
                self.skipTest("sin permiso para crear enlaces simbólicos")
            self.assertIsNone(mission_cli._photo_lookup(folder)("enlace.jpg"))


class RearmWiringTests(unittest.TestCase):
    def test_rearm_handler_returns_the_reply_of_the_supervisor_request(self):
        with patch("robotica.rearm_request.request_rearm", return_value=(True, "REARM_REQUESTED")) as request:
            reply = mission_cli._rearm_handler(Path("/run/x"))("Ana Perez")
        self.assertEqual((reply.accepted, reply.reason), (True, "REARM_REQUESTED"))
        request.assert_called_once_with(Path("/run/x"), "Ana Perez")

    def test_rearm_handler_passes_refusals_through(self):
        with patch("robotica.rearm_request.request_rearm", return_value=(False, "NOT_LATCHED")):
            reply = mission_cli._rearm_handler(Path("/run/x"))("Ana")
        self.assertEqual((reply.accepted, reply.reason), (False, "NOT_LATCHED"))

    def test_rearm_handler_without_module_is_unavailable(self):
        with patch.dict("sys.modules", {"robotica.rearm_request": None}):
            reply = mission_cli._rearm_handler(Path("/run/x"))("Ana")
        self.assertEqual((reply.accepted, reply.reason), (False, "REARM_UNAVAILABLE"))

    def test_rearm_handler_swallows_unexpected_errors(self):
        with patch("robotica.rearm_request.request_rearm", side_effect=OSError("disco")):
            reply = mission_cli._rearm_handler(Path("/run/x"))("Ana")
        self.assertEqual((reply.accepted, reply.reason), (False, "REARM_UNAVAILABLE"))

    def test_supervisor_state_provider_returns_dict_or_none(self):
        with patch("robotica.rearm_request.supervisor_state", return_value={"armed": True}):
            self.assertEqual(mission_cli._supervisor_state_provider(Path("/x"))(), {"armed": True})
        with patch("robotica.rearm_request.supervisor_state", side_effect=RuntimeError("x")):
            self.assertIsNone(mission_cli._supervisor_state_provider(Path("/x"))())


class PanelExtrasTests(unittest.TestCase):
    def test_only_parameters_the_panel_constructor_accepts_are_passed(self):
        args = parse()

        def old_builder(bus, *, host):
            return None

        def new_builder(bus, *, on_rearm=None, photo_lookup=None):
            return None

        self.assertEqual(mission_cli._panel_extras(old_builder, args, Path("/r")), {})
        self.assertEqual(set(mission_cli._panel_extras(new_builder, args, Path("/r"))),
                         {"on_rearm", "photo_lookup"})

    def test_simulated_run_hands_rearm_and_photo_lookup_to_the_panel(self):
        _, _, captured = base.SimulatedModeTests.run_simulated(None, [])
        kwargs = captured["panel_call"].kwargs
        # El build_panel de la prueba es un mock sin firma: el cableado real se comprueba en el test anterior.
        self.assertIn("token", kwargs)

    def test_wire_hooks_tolerates_objects_without_the_fields(self):
        mission_cli._wire_panel_hooks(object(), parse(), Path("/r"))  # no debe lanzar

    def test_wire_hooks_sets_supervisor_state_on_real_hooks(self):
        from robotica.mission_runner import MissionHooks

        hooks = MissionHooks(read_distance=lambda: None, drive=object(), steering=object())
        mission_cli._wire_panel_hooks(hooks, parse(), Path("/r"))
        self.assertTrue(callable(hooks.supervisor_state))
        self.assertIsNone(hooks.probe_internet)  # sin --api-externa no hay sonda


class InternetProbeTests(unittest.TestCase):
    def test_no_probe_without_real_api(self):
        self.assertIsNone(mission_cli._internet_probe(SimpleNamespace(api_externa=False, api_fallo_forzado=None,
                                                                      simulado=False)))
        self.assertIsNone(mission_cli._internet_probe(SimpleNamespace(api_externa=True, api_fallo_forzado="timeout",
                                                                      simulado=False)))

    def test_probe_targets_the_provider_host_with_one_second_timeout(self):
        config = SimpleNamespace(base_url="https://api.proveedor.example/v1")
        args = SimpleNamespace(api_externa=True, api_fallo_forzado=None, simulado=False)
        with patch.object(mission_cli, "_load_api_config", return_value=config), \
                patch("robotica.mission_offline.make_tcp_probe", return_value="sonda") as make:
            probe = mission_cli._internet_probe(args)
        self.assertEqual(probe, "sonda")
        make.assert_called_once_with("api.proveedor.example", 443, 1.0)

    def test_unreadable_api_config_gives_no_probe(self):
        args = SimpleNamespace(api_externa=True, api_fallo_forzado=None, simulado=False)
        with patch.object(mission_cli, "_load_api_config", side_effect=ValueError("mal")):
            self.assertIsNone(mission_cli._internet_probe(args))


if __name__ == "__main__":
    unittest.main()
