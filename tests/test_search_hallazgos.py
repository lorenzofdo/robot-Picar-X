"""Hallazgos de la revisión del modo búsqueda: una prueba por arreglo (ver la tabla del informe)."""

from __future__ import annotations

import os
import random
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from robotica import search_cli, search_hardware as hw
from robotica.camera_grabber import Frame
from robotica.explore import S_END, ExploreCommand, ExploreConfig, ExploreInputs, Explorer
from robotica.incident_log import IncidentLog
from robotica.obstacle_fusion import ObstacleView
from robotica.search_inspect import Inspector
from robotica.search_runner import STOP_ATTEMPTS, SearchConfig
from robotica.search_state import RobotStateWriter
from robotica.search_types import _LoopWatchdog
from robotica.search_vision import CLASSIFY_TIMEOUT_S, SearchPerception
from robotica.stop_arbiter import StopArbiter, StopSource
from robotica.teleop_safety import HardwareBusy, HardwareGate
from robotica.zones import load_zones
from test_search_runner import Clock, Drive, _outcome, make_runner

ZONES = Path(__file__).resolve().parents[1] / "config" / "zonas.example.json"
REAL = ["--ultrasonido", "D2:D3", "--modelo-dir", "m", "--cableado-verificado", "--zona-despejada-confirmada",
        "--interruptor-hat-accesible", "--avance-fisico-supervisado", "--servo-verificado"]


def parse(*argv: str):  # noqa: ANN201
    return search_cli.build_parser().parse_args(list(argv))


class CliValidationTests(unittest.TestCase):  # hallazgos 1, 4, 10
    def test_1_real_sin_grises_ni_autorizacion_no_arranca(self) -> None:
        self.assertEqual(search_cli.validate(parse(*REAL)), "CLIFF_PROTECTION_REQUIRED")
        self.assertIsNone(search_cli.validate(parse(*REAL, "--calibracion-grises", "g.json")))
        self.assertIsNone(search_cli.validate(parse(*REAL, "--sin-precipicio-autorizado-por", "Marta Ruiz")))
        self.assertEqual(search_cli.validate(parse(*REAL, "--calibracion-grises", "g.json",
                                                   "--sin-precipicio-autorizado-por", "Marta")),
                         "CLIFF_FLAGS_CONTRADICT")

    def test_4_nombre_vacio_o_invalido_no_desactiva_protecciones(self) -> None:
        for flag in ("--sin-supervisor-autorizado-por", "--sin-precipicio-autorizado-por"):
            for name in ("", "  ", "123", "x"):
                self.assertEqual(search_cli.validate(parse(*REAL, "--calibracion-grises", "g.json", flag, name)),
                                 "INVALID_AUTHORIZER_NAME", (flag, name))
        with self.assertRaises(ValueError):
            hw.build_supervisor(SimpleNamespace(run_dir=Path(tempfile.mkdtemp()), sin_supervisor_autorizado_por=""),
                                lambda text: None)

    def test_10_simulado_valida_panel_puerto_y_nombre_igual_que_real(self) -> None:
        self.assertEqual(search_cli.validate(parse("--simulado", "--panel-puerto", "70000")), "INVALID_PANEL_PORT")
        self.assertEqual(search_cli.validate(parse("--simulado", "--sin-supervisor-autorizado-por", "")),
                         "INVALID_AUTHORIZER_NAME")
        with mock.patch.dict(os.environ, {"UAX_PANEL_TOKEN": "corto"}):
            self.assertIn("TOKEN", search_cli.validate(parse("--simulado", "--panel")))
        self.assertEqual(parse().panel_host, "127.0.0.1")


class SetupCleanupTests(unittest.TestCase):  # hallazgos 8, 9, 6
    def test_8_un_cierre_que_lanza_no_salta_los_demas(self) -> None:
        done: list[str] = []

        def boom() -> None:
            raise OSError("x")
        search_cli.close_all([lambda: done.append("a"), boom, lambda: done.append("b")])
        self.assertEqual(done, ["a", "b"])

    def test_9_si_el_montaje_falla_a_medias_se_cierra_lo_abierto(self) -> None:
        closed: list[str] = []
        camera = {"close": [lambda: closed.append("camara")], "grab": None, "save_photo": None,
                  "classify_frame": None, "classify_photo": None, "aim": None}
        args = parse(*REAL, "--calibracion-grises", "g.json")
        closers: list = []
        with mock.patch.object(hw, "build_camera", return_value=camera), \
                mock.patch.object(hw, "build_cliff", side_effect=ValueError("grises")), \
                self.assertRaises(ValueError):
            search_cli._real_runner(args, Path(tempfile.mkdtemp()), StopArbiter(), mock.Mock(), None, None, closers)  # noqa: SLF001
        search_cli.close_all(closers)
        self.assertEqual(closed, ["camara"])

    def test_9b_si_falla_el_servo_se_cierra_la_camara(self) -> None:
        camera = mock.Mock()
        args = parse(*REAL, "--calibracion-grises", "g.json", "--pan-pin", "P0", "--tilt-pin", "P2",
                     "--camara-verificada")
        fake_module = mock.Mock(PersistentCamera=mock.Mock(return_value=camera))
        with mock.patch.dict("sys.modules", {"robotica.camera_grabber": fake_module}), \
                mock.patch.object(hw, "_servo", side_effect=RuntimeError("servo")), \
                mock.patch("robotica.floor_classifier.frame_classifier", return_value=None), \
                self.assertRaises(RuntimeError):
            hw.build_camera(args, lambda text: None)
        camera.close.assert_called_once()

    def test_6_parada_con_reintentos_y_codigo_de_salida_distinto(self) -> None:
        class Flaky(Drive):
            fails = 2

            def stop(self) -> None:
                if self.fails:
                    self.fails -= 1
                    raise OSError("bus")
                super().stop()
        runner, drive, *_ = make_runner(drive=Flaky())
        with mock.patch("time.sleep"):
            self.assertTrue(runner.emergency_stop())
        self.assertEqual(drive.calls, [("S", 0.0)])

        class Dead(Drive):
            attempts = 0

            def stop(self) -> None:
                Dead.attempts += 1
                raise OSError("muerto")
        runner, *_ = make_runner(drive=Dead())
        with mock.patch("time.sleep"):
            self.assertFalse(runner.emergency_stop())
        self.assertEqual(Dead.attempts, STOP_ATTEMPTS)
        self.assertFalse(runner.stop_confirmed)

    def test_6b_run_devuelve_3_si_no_se_confirmo_la_parada(self) -> None:
        runner = mock.Mock()
        runner.run.return_value = "FIN:TIEMPO_AGOTADO"
        runner.emergency_stop.return_value = False
        runner.stop_confirmed = False
        runner.stats = SimpleNamespace(cycles=1, dodges=0, unstuck=0, incidents=0, api_failures=0)
        recorder = mock.Mock()
        with mock.patch("robotica.stop_sources.start_stop_sources", return_value=[]), \
                mock.patch("robotica.stop_sources.stop_all"), mock.patch("builtins.print"):
            code = search_cli._run(parse("--simulado"), runner, mock.Mock(), StopArbiter(), recorder, [],  # noqa: SLF001
                                   mock.Mock(), Path(tempfile.mkdtemp()))
        self.assertEqual(code, 3)


class WatchdogAndFinishTests(unittest.TestCase):  # hallazgos 2, 5, 15
    def test_2_watchdog_y_supervisor_con_valores_rapidos(self) -> None:
        cfg = SearchConfig()
        self.assertLessEqual(cfg.watchdog_s, 0.5)
        self.assertLessEqual(cfg.supervisor_poll_s, cfg.period_s)

    def test_2b_el_watchdog_para_los_motores_si_el_bucle_se_cuelga(self) -> None:
        runner, drive, _, _, arbiter, _ = make_runner(max_s=60.0)
        runner._watchdog = _LoopWatchdog(0.2, runner._watchdog_fired)  # noqa: SLF001
        hung = threading.Event()

        def on_cycle() -> None:
            if not hung.is_set():
                hung.set()
                threading.Event().wait(0.7)  # cuelgue real del bucle
        runner._h.on_cycle = on_cycle  # noqa: SLF001
        outcome = runner.run()
        self.assertTrue(outcome.startswith("STOPPED:"), outcome)
        self.assertIn("WATCHDOG_BUCLE", arbiter.latched.reason)
        self.assertEqual(drive.calls[-1], ("S", 0.0))

    def test_5_finish_toca_el_watchdog_y_recoge_la_incidencia_en_curso(self) -> None:
        marked = _outcome(True)
        marked = type(marked)(True, marked.verdict, "INC-1", None, True, False, "")

        class Slow:
            api_expected = False
            polls = 0

            @property
            def busy(self) -> bool:
                return self.polls < 3

            def poll(self):  # noqa: ANN202
                self.polls += 1
                return marked if self.polls == 3 else None
        runner, *_ = make_runner(inspector=Slow())
        touches: list[int] = []
        runner._watchdog.touch = lambda: touches.append(1)  # type: ignore[method-assign]  # noqa: SLF001
        runner._finish(ExploreCommand(S_END, 0.0, 0.0, None, S_END, "TIEMPO_AGOTADO"))  # noqa: SLF001
        self.assertGreaterEqual(len(touches), 3)
        self.assertEqual(runner.stats.incidents, 1)


class CliffFailureTests(unittest.TestCase):  # hallazgo 7
    def test_sensor_de_suelo_que_falla_bloquea_y_no_inunda_el_log(self) -> None:
        logs: list[str] = []

        def broken() -> tuple:
            raise OSError("adc")
        runner, drive, *_ = make_runner(lambda: 250.0, cliff=object(), read_grayscale=broken, max_s=6.0,
                                        log=logs.append)
        runner.run()
        late = [c for c in drive.calls[-40:] if c[0] == "F"]
        self.assertFalse(late, "sin lectura del suelo durante muchos ciclos no se avanza")
        self.assertLessEqual(len([t for t in logs if "grises" in t]), 3)


class ForcedDodgeTests(unittest.TestCase):  # hallazgo 11
    def test_esquiva_pedida_por_la_api_gira_sin_retroceder_a_ciegas(self) -> None:
        explorer = Explorer(ExploreConfig(), rng=random.Random(2))
        free = ObstacleView(250.0, "OK", None, None, "LIBRE", 1.0, "t")
        explorer.step(ExploreInputs(0.0, free, None, False))
        actions = []
        for i in range(1, 40):
            actions.append(explorer.step(ExploreInputs(i * 0.1, free, None, False, None, i == 1)).action)
        self.assertIn("GIRAR", actions)
        self.assertNotIn("RETROCEDER", actions)

    def test_el_runner_pide_la_esquiva_y_la_consume(self) -> None:
        runner, drive, *_ = make_runner(max_s=3.0)
        runner._handle_outcome(_outcome(keep_moving=False), (0.0, 0.0, 0.0))  # noqa: SLF001
        self.assertTrue(runner._force_dodge)  # noqa: SLF001
        runner.run()
        self.assertFalse(runner._force_dodge)  # noqa: SLF001
        self.assertNotIn("B", [c[0] for c in drive.calls])
        self.assertIn("OBSTACULO", runner._h.voice.events)  # noqa: SLF001

    def test_keep_moving_true_no_provoca_esquiva_en_run(self) -> None:
        runner, drive, *_ = make_runner(max_s=3.0)
        runner._handle_outcome(_outcome(keep_moving=True), (0.0, 0.0, 0.0))  # noqa: SLF001
        runner.run()
        self.assertNotIn("OBSTACULO", runner._h.voice.events)  # noqa: SLF001


class InspectorTests(unittest.TestCase):  # hallazgos 12, 17, 18
    def make(self, classify, **kw):  # noqa: ANN001, ANN201
        base = Path(tempfile.mkdtemp())
        return Inspector(photo_dir=base / "f", save_photo=lambda frame, path: path.write_bytes(b"x"),
                         classify_photo=classify, incident_log=IncidentLog(base / "i.jsonl"),
                         zones=load_zones(ZONES), station_id="B", monotonic=self.clock, **kw)

    def setUp(self) -> None:
        self.t = [0.0]
        self.clock = lambda: self.t[0]

    def test_12_no_se_inicia_otra_inspeccion_mientras_viva_la_vencida(self) -> None:
        release = threading.Event()
        inspector = self.make(lambda path: release.wait(5.0), timeout_s=1.0)
        inspector.start(Frame(2, 2, bytes(12)), (0.0, 0.0, 0.0), distance_cm=None)
        self.t[0] = 2.0
        self.assertIsNotNone(inspector.poll())  # vence
        self.assertTrue(inspector.busy)
        with self.assertRaises(RuntimeError):
            inspector.start(Frame(2, 2, bytes(12)), (0.0, 0.0, 0.0), distance_cm=None)
        release.set()
        inspector._thread.join(2.0)  # noqa: SLF001
        self.assertFalse(inspector.busy)

    def test_17_el_texto_crudo_del_error_no_llega_a_la_incidencia(self) -> None:
        def broken(path: Path):  # noqa: ANN202
            raise RuntimeError("secreto /home/pi/clave")
        inspector = self.make(broken, inline=True)
        inspector.start(Frame(2, 2, bytes(12)), (1.0, 1.0, 0.0), distance_cm=None)
        out = inspector.poll()
        incident = IncidentLog(inspector._log.path).load().incidents[0]  # noqa: SLF001
        self.assertNotIn("secreto", f"{out.note} {incident.reason} {out.verdict.reason}")
        self.assertIn("RuntimeError", out.note)

    def test_18_la_politica_de_supresion_se_inyecta_con_metodo_publico(self) -> None:
        inspector = self.make(lambda path: None)
        inspector.set_suppress(lambda pose: "no")
        runner, *_ = make_runner(inspector=inspector)
        self.assertEqual(inspector._suppress, runner._suppress_incident)  # noqa: SLF001


class VisionTests(unittest.TestCase):  # hallazgos 2 y 13
    def test_2_la_camara_lenta_no_bloquea_el_ciclo_de_control(self) -> None:
        hold = threading.Event()
        calls = [0]

        def grab() -> Frame:
            calls[0] += 1
            if calls[0] > 1:
                hold.wait(5.0)  # la cámara real se cuelga
            return Frame(4, 4, bytes(48))
        perception = SearchPerception(grab, None, monotonic=Clock(), threaded=True)
        perception.calibrate()
        done = threading.Event()
        worker = threading.Thread(target=lambda: ([perception.update(n) for n in range(5)], done.set()))
        worker.start()
        self.assertTrue(done.wait(1.0), "update() no puede esperar a la cámara")
        hold.set()
        perception.close()

    def test_13_clasificador_colgado_se_abandona_y_se_reintenta(self) -> None:
        clock = Clock()
        hold = threading.Event()
        started = [0]

        def classify(frame: Frame):  # noqa: ANN202
            started[0] += 1
            hold.wait(5.0)
        logs: list[str] = []
        perception = SearchPerception(lambda: Frame(4, 4, bytes(48)), classify, monotonic=clock, threaded=True,
                                      every=1, log=logs.append)
        perception.update(0)
        perception._grabber and None  # noqa: SLF001
        for _ in range(50):  # el hilo productor deja el primer fotograma
            if perception._latest is not None:  # noqa: SLF001
                break
            threading.Event().wait(0.02)
        perception.update(1)
        perception.update(2)
        first = started[0]
        clock.t += CLASSIFY_TIMEOUT_S + 1
        perception.update(3)
        threading.Event().wait(0.1)
        hold.set()
        perception.close()
        self.assertGreater(started[0], first)
        self.assertTrue(any("no responde" in t for t in logs))


class ArbiterAndStateTests(unittest.TestCase):  # hallazgos 14, 16
    def test_14_el_arbitro_es_reentrante_para_el_manejador_de_senal(self) -> None:
        arbiter = StopArbiter()
        result: list[bool] = []

        def hold_and_request() -> None:
            with arbiter._lock:  # noqa: SLF001 - la señal llega con el cerrojo tomado
                arbiter.request(StopSource.OPERATOR_SIGNAL, "SIGTERM")
            result.append(arbiter())
        worker = threading.Thread(target=hold_and_request, daemon=True)
        worker.start()
        worker.join(1.0)
        self.assertEqual(result, [True], "interbloqueo")

    def test_16_robot_estado_legible_por_otros_usuarios(self) -> None:
        path = Path(tempfile.mkdtemp()) / "robot_estado.json"
        RobotStateWriter(path, monotonic=Clock()).publish((0.0, 0.0, 0.0), "A", None)
        if os.name != "nt":
            self.assertEqual(path.stat().st_mode & 0o044, 0o044)
        self.assertTrue(path.is_file())

    def test_search_state_con_fallo_de_disco_no_lanza(self) -> None:
        blocker = Path(tempfile.mkdtemp()) / "archivo"
        blocker.write_text("x")
        writer = RobotStateWriter(blocker / "sub" / "e.json", monotonic=Clock())  # el padre es un archivo
        self.assertFalse(writer.publish((0.0, 0.0, 0.0), "A", None))


class GateTests(unittest.TestCase):  # hallazgo 3
    def test_los_motores_pasan_por_el_cerrojo_y_la_parada_nunca_se_abandona(self) -> None:
        gate, drive = HardwareGate(), Drive()
        gated = hw.GatedDrive(drive, gate)
        gate._lock.acquire()  # noqa: SLF001 - otra rutina tiene la HAT
        try:
            gated.stop()  # urgente: espera el tiempo del cerrojo y ejecuta igualmente
        finally:
            gate._lock.release()  # noqa: SLF001
        self.assertEqual(drive.calls, [("S", 0.0)])

    def test_servo_no_urgente_con_hat_ocupada_lanza_busy_y_el_aimer_reintenta(self) -> None:
        gate = HardwareGate()
        pans: list[float] = []
        servo = SimpleNamespace(set_pan=pans.append, set_tilt=lambda deg: None, park=lambda: None)
        gate._lock.acquire()  # noqa: SLF001
        try:
            with self.assertRaises(HardwareBusy):
                hw.GatedServo(servo, gate).set_pan(5.0)
            aimer = hw.CameraAimer(hw.GatedServo(servo, gate), lambda text: None)
            aimer.aim(7.0, -20.0)
            threading.Event().wait(0.4)
        finally:
            gate._lock.release()  # noqa: SLF001
        for _ in range(40):
            if pans:
                break
            threading.Event().wait(0.05)
        aimer.close()
        self.assertIn(7.0, pans)


class SignalAndLinkTests(unittest.TestCase):  # cobertura pedida
    def test_sigterm_para_los_motores_antes_de_enclavar(self) -> None:
        order: list[str] = []
        runner = mock.Mock()
        runner.emergency_stop.side_effect = lambda: order.append("motores")
        arbiter = mock.Mock()
        arbiter.request.side_effect = lambda *a: order.append("arbitro")
        handlers: dict = {}
        with mock.patch("signal.signal", side_effect=lambda n, h: handlers.setdefault(n, h)):
            search_cli._install_signals(arbiter, [runner])  # noqa: SLF001
        import signal
        handlers[signal.SIGTERM](signal.SIGTERM, None)
        self.assertEqual(order, ["motores", "arbitro"])

    def test_latido_perdido_enclava_link_lost(self) -> None:
        ages = iter([0.1, 0.1, None] + [None] * 1000)
        runner, drive, _, _, arbiter, _ = make_runner(link_age=lambda: next(ages), max_s=60.0)
        self.assertEqual(runner.run(), "STOPPED:LINK_LOST")
        self.assertEqual(drive.calls[-1], ("S", 0.0))


if __name__ == "__main__":
    unittest.main()
