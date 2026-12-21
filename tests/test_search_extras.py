"""Preflight, batería y avisos del modo búsqueda: bloqueo de arranque, escape con nombre, no bloquear al control."""

from __future__ import annotations

import http.server
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from robotica import search_cli, search_hardware as hw
from robotica.battery_watch import BatteryLevel
from robotica.notifier import BackgroundNotifier, Notification, Notifier
from robotica.preflight_autonomia import PreflightReaders, Verdict, run_preflight


def _readers(**changes) -> PreflightReaders:  # noqa: ANN003
    values = dict(camera=lambda: (bytes([120] * 30), 10, 1), ultrasonic=lambda: 40.0,
                  grayscale=lambda: (500.0, 600.0, 700.0), calibration=lambda: True, battery=lambda: 7.8,
                  disk_free=lambda: 10**9, temperature=lambda: 40.0, api_configured=lambda: True,
                  app_alive=lambda: True)
    values.update(changes)
    return PreflightReaders(**values)


class PreflightGateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        (self.root / "model.tflite").write_bytes(b"m")
        self.zones = self.root / "zonas.json"
        self.zones.write_text('{"mapa":{"ancho_cm":1,"alto_cm":1},"zonas":[]}', encoding="utf-8")

    def args(self, **changes) -> SimpleNamespace:  # noqa: ANN003
        values = dict(modelo_dir=self.root, zonas=self.zones, calibracion_grises=Path("g.json"),
                      sin_preflight_autorizado_por=None)
        values.update(changes)
        return SimpleNamespace(**values)

    def test_fallo_bloquea_el_arranque_y_guarda_json(self) -> None:
        with mock.patch("sys.stderr"), self.assertRaises(search_cli.PreflightBlocked) as caught:
            search_cli.run_preflight_gate(self.args(), self.root, lambda: _readers(ultrasonic=lambda: None))
        self.assertEqual(caught.exception.failures, ["ultrasonido"])
        saved = json.loads((self.root / "preflight.json").read_text(encoding="utf-8"))
        self.assertEqual(saved["veredicto"], "NO_GO")

    def test_aviso_no_bloquea(self) -> None:
        with mock.patch("sys.stderr"):
            result = search_cli.run_preflight_gate(self.args(), self.root, lambda: _readers(app_alive=lambda: False))
        self.assertEqual(result["veredicto"], Verdict.AVISO)

    def test_escape_con_nombre_omite_y_deja_constancia(self) -> None:
        with mock.patch("sys.stderr"):
            result = search_cli.run_preflight_gate(self.args(sin_preflight_autorizado_por="Ana Pérez"), self.root,
                                                   lambda: self.fail("no debe leer el hardware"))
        self.assertEqual(result["veredicto"], "OMITIDO")
        self.assertEqual(json.loads((self.root / "preflight.json").read_text(encoding="utf-8"))["autorizado_por"],
                         "Ana Pérez")

    def test_sin_grises_autorizado_degrada_a_aviso(self) -> None:
        report = run_preflight(_readers(grayscale=lambda: None, calibration=lambda: False),
                               model_path=self.root / "model.tflite", zones_path=self.zones, require_grayscale=False)
        self.assertEqual(report.verdict, Verdict.AVISO)

    def test_flag_de_escape_exige_nombre_valido(self) -> None:
        parse = lambda *a: search_cli.build_parser().parse_args(["--simulado", *a])  # noqa: E731
        self.assertEqual(search_cli.validate(parse("--sin-preflight-autorizado-por", "1")), "INVALID_AUTHORIZER_NAME")
        self.assertEqual(search_cli.validate(parse("--sin-preflight-autorizado-por", " ")), "INVALID_AUTHORIZER_NAME")
        self.assertIsNone(search_cli.validate(parse("--sin-preflight-autorizado-por", "Ana Pérez")))

    def test_avisos_url_solo_lan(self) -> None:
        parse = lambda url: search_cli.build_parser().parse_args(["--simulado", "--avisos-url", url])  # noqa: E731
        self.assertEqual(search_cli.validate(parse("http://example.com/x")), "INVALID_AVISOS_URL")
        self.assertIsNone(search_cli.validate(parse("http://192.168.1.5:9000/aviso")))

    def test_main_real_con_fallo_sale_con_2_sin_armar(self) -> None:
        argv = ["--ultrasonido", "D2:D3", "--modelo-dir", str(self.root), "--cableado-verificado",
                "--zona-despejada-confirmada", "--interruptor-hat-accesible", "--avance-fisico-supervisado",
                "--servo-verificado", "--calibracion-grises", "g.json", "--sin-api", "--zonas", str(self.zones),
                "--datos-dir", str(self.root)]
        with mock.patch("robotica.search_cli._real_runner", side_effect=search_cli.PreflightBlocked(["cámara"])), \
                mock.patch("robotica.zones.load_zones"), mock.patch("builtins.print") as shown,                 mock.patch("robotica.hat_lock.acquire_or_report", return_value=mock.Mock()):
            self.assertEqual(search_cli.main(argv), 2)
        self.assertIn("PREFLIGHT_FALLO", shown.call_args[0][0])

    def test_main_real_con_hat_ocupada_sale_con_2_sin_montar_nada(self) -> None:
        argv = ["--ultrasonido", "D2:D3", "--modelo-dir", str(self.root), "--cableado-verificado",
                "--zona-despejada-confirmada", "--interruptor-hat-accesible", "--avance-fisico-supervisado",
                "--servo-verificado", "--calibracion-grises", "g.json", "--sin-api", "--zonas", str(self.zones),
                "--datos-dir", str(self.root)]

        def busy(mode, report, path=None):
            report("La HAT ya la usa mision (PID 9)")

        with mock.patch("robotica.search_cli._real_runner") as real,                 mock.patch("robotica.hat_lock.acquire_or_report", busy), mock.patch("builtins.print") as shown:
            self.assertEqual(search_cli.main(argv), 2)
        real.assert_not_called()
        self.assertIn("La HAT ya la usa mision (PID 9)", shown.call_args[0][0])


class BatteryTests(unittest.TestCase):
    def test_bateria_simulada_baja_de_nivel_con_el_tiempo(self) -> None:
        now = [0.0]
        battery = hw.SimulatedBattery(start_v=7.6, drain_v_per_min=1.0, clock=lambda: now[0])
        state = hw.battery_state_provider(battery, clock=lambda: now[0], min_interval_s=0.0)
        levels = []
        for minute in range(0, 3):
            now[0] = minute * 60.0
            levels.append(state().level)
        now[0] = 4000.0  # tiempo de sobra para vaciarla
        for _ in range(6):
            final = state().level
        self.assertEqual(levels[0], BatteryLevel.OK)
        self.assertNotEqual(levels[-1], BatteryLevel.OK)
        self.assertIn(final, (BatteryLevel.CRITICA, BatteryLevel.SIN_DATO))

    def test_lector_que_lanza_da_none_y_limita_lecturas(self) -> None:
        calls = []
        state = hw.battery_state_provider(lambda: calls.append(1) or 1 / 0, clock=lambda: 0.0)
        self.assertIsNone(state())
        self.assertIsNone(state())
        self.assertEqual(len(calls), 1)

    def test_robot_hat_ausente_da_sin_dato(self) -> None:
        self.assertIsNone(hw.battery_voltage_reader()())  # sin robot_hat en el PC: None, no excepción

    def test_simulado_expone_battery_state_en_los_hooks(self) -> None:
        with tempfile.TemporaryDirectory() as tmp, mock.patch("sys.stderr"):
            args = search_cli.build_parser().parse_args(["--simulado", "--sin-api", "--datos-dir", tmp])
            runner = search_cli._simulated_runner(args, Path(tmp), search_cli.StopArbiter(), mock.Mock(),  # noqa: SLF001
                                                  __import__("robotica.zones", fromlist=["x"]).load_zones(), [])
        self.assertEqual(runner._h.battery_state().level, BatteryLevel.OK)  # noqa: SLF001


class _Slow(http.server.BaseHTTPRequestHandler):
    bodies: list[bytes] = []

    def do_POST(self) -> None:  # noqa: N802
        type(self).bodies.append(self.rfile.read(int(self.headers["Content-Length"])))
        time.sleep(1.0)
        self.send_response(204)
        self.end_headers()

    def log_message(self, *_a: object) -> None:
        return


class NotifierBackgroundTests(unittest.TestCase):
    def test_servidor_lento_no_bloquea_submit(self) -> None:
        _Slow.bodies = []
        server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), _Slow)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        background = BackgroundNotifier(Notifier(enabled=True, webhook_url=f"http://127.0.0.1:{server.server_port}/a"))
        start = time.monotonic()
        background.submit(Notification("INC-9", "Z-1", "plastico", "/incidencias/INC-9", "equipo-azul"))
        self.assertLess(time.monotonic() - start, 0.2)
        background.close(timeout_s=3.0)
        payload = json.loads(_Slow.bodies[0])
        self.assertEqual(set(payload), {"id", "zona", "categoria", "ruta", "asignado"})  # sin fotos ni datos personales

    def test_fallo_de_red_se_registra_y_no_rompe(self) -> None:
        logs: list[str] = []

        def boom(_url: str, _body: bytes) -> None:
            raise ConnectionRefusedError("sin red")
        notifier = Notifier(enabled=True, webhook_url="http://127.0.0.1:9/a", sender=boom, sleep=lambda _s: None)
        background = BackgroundNotifier(notifier, log=logs.append)
        self.assertTrue(background.submit(Notification("INC-1", "Z", None, "/incidencias/INC-1")))
        background.close(timeout_s=3.0)
        self.assertTrue(any("WEBHOOK_FALLIDO" in line for line in logs))

    def test_cola_llena_descarta_sin_lanzar(self) -> None:
        gate = threading.Event()
        notifier = mock.Mock()
        notifier.notify.side_effect = lambda _n: gate.wait(2)
        background = BackgroundNotifier(notifier)
        results = [background.submit(Notification(f"I{i}", "Z", None, "/x")) for i in range(40)]
        gate.set()
        self.assertIn(False, results)

    def test_aviso_de_la_cli_sin_datos_personales(self) -> None:
        sent: list[Notification] = []
        inspector = mock.Mock()
        zones = mock.Mock()
        zones.alias_of.return_value = "equipo-azul"
        args = SimpleNamespace(avisos_url="http://127.0.0.1:9/a")
        with tempfile.TemporaryDirectory() as tmp, mock.patch("robotica.notifier.BackgroundNotifier") as bg:
            bg.return_value.submit.side_effect = sent.append
            search_cli.attach_incident_notifier(args, inspector, zones, Path(tmp), [])
            inspector.set_on_incident.call_args[0][0]("INC-3", "vidrio", "Z-2", ("r1",))
        self.assertEqual(sent[0].payload(), {"id": "INC-3", "zona": "Z-2", "categoria": "vidrio",
                                             "ruta": "/incidencias/INC-3", "asignado": "equipo-azul"})

    def test_sin_url_no_se_crea_avisador(self) -> None:
        self.assertIsNone(search_cli.attach_incident_notifier(SimpleNamespace(avisos_url=None), mock.Mock(),
                                                              mock.Mock(), Path("."), []))


class CamaraYRutasTests(unittest.TestCase):
    def test_camara_reintenta_antes_de_fallar(self) -> None:
        from robotica import search_hardware

        frames = iter((None, None, SimpleNamespace(rgb=b"abc", width=1, height=1)))
        clock = [0.0]

        def sleep(seconds: float) -> None:
            clock[0] += seconds

        readers = search_hardware.preflight_readers(
            SimpleNamespace(calibracion_grises=None), grab=lambda: next(frames), read_distance=lambda: 40.0,
            read_gray=None, read_battery=lambda: 7.8, api_configured=True, sleep=sleep, monotonic=lambda: clock[0])
        self.assertEqual(readers.camera(), (b"abc", 1, 1))

    def test_camara_sin_fotograma_tras_espera_es_none(self) -> None:
        from robotica import search_hardware

        clock = [0.0]
        readers = search_hardware.preflight_readers(
            SimpleNamespace(calibracion_grises=None), grab=lambda: None, read_distance=lambda: 40.0,
            read_gray=None, read_battery=lambda: 7.8, api_configured=True,
            sleep=lambda s: clock.__setitem__(0, clock[0] + s), monotonic=lambda: clock[0])
        self.assertIsNone(readers.camera())
        self.assertLessEqual(clock[0], 1.7)

    def test_preflight_json_sin_rutas_absolutas(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "model.tflite").write_bytes(b"m")
            zones = root / "zonas.json"
            zones.write_text('{"mapa":{"ancho_cm":1,"alto_cm":1},"zonas":[]}', encoding="utf-8")
            args = SimpleNamespace(modelo_dir=root, zonas=zones, calibracion_grises=Path("g.json"),
                                   sin_preflight_autorizado_por=None)
            with mock.patch("sys.stderr"):
                search_cli.run_preflight_gate(args, root, lambda: _readers(ultrasonic=lambda: 40.0))
            text = (root / "preflight.json").read_text(encoding="utf-8")
            self.assertNotIn(str(root), text.replace("\\\\", "\\"))
            rutas = [c["values"]["ruta"] for c in json.loads(text)["checks"] if "ruta" in c["values"]]
            self.assertTrue(rutas)
            self.assertFalse(any(Path(r).is_absolute() for r in rutas))


if __name__ == "__main__":
    unittest.main()
