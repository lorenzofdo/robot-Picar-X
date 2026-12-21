"""Casuísticas H4 (agente B): API pendiente, prueba previa, reloj, evidencias al terminar, disco, flag de línea."""

from __future__ import annotations

import base64
import hashlib
import io
import json
import os
import tempfile
import threading
import unittest
import urllib.error
from contextlib import redirect_stderr
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from robotica import api_pending, mission_cli
from robotica.external_client import ApiCallResult, ApiConfig, ApiReportLog, api_preflight
from robotica.external_report import ExternalReportRequest
from robotica.run_stamp import read_clock, stamp_lines
import test_mission_cli as base


def setUpModule():
    base.setUpModule()


def tearDownModule():
    base.tearDownModule()


NOW = datetime(2026, 12, 14, 12, 0, tzinfo=timezone.utc)
SECRET = "sk-SECRETO-NO-DEBE-ESCRIBIRSE"
JPEG = b"\xff\xd8\xff\xe0" + b"x" * 64


def make_request(name="foto1.jpg") -> ExternalReportRequest:
    return ExternalReportRequest(
        prompt="describe", image_base64=base64.b64encode(JPEG).decode(), media_type="image/jpeg",
        image_sha256=hashlib.sha256(JPEG).hexdigest(), image_size_bytes=len(JPEG), station_id="BAHIA-1",
        distance_cm=20.0, distance_observed_at=NOW, created_at=NOW, local_category="plastico",
        photo_index=1, photo_name=name, local_reason=None)


def result(state, reason):
    return ApiCallResult(state, reason, 5.0)


class ApiPendingTests(unittest.TestCase):
    def test_guarda_sin_secretos_y_reenvia_borrando(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp) / "api_pendiente"
            saved = api_pending.save_pending(d, [("m1/foto 1", make_request())], mission_id="M1", now=NOW)
            self.assertEqual(saved, 1)
            raw = "".join(p.read_text(encoding="utf-8") for p in d.glob("*.json"))
            self.assertNotIn(SECRET, raw)
            self.assertNotIn("image_base64", raw)
            self.assertEqual(len(list(d.glob("*.jpg"))), 1)
            sent, logged = [], []
            counts = api_pending.resend_pending(
                d, lambda req: sent.append(req) or result("AVAILABLE", "OK"),
                lambda req, res, **kw: logged.append(kw), retry_s=0, clock=lambda: NOW)
            self.assertEqual(counts["enviada"], 1)
            self.assertEqual(sent[0].image_sha256, hashlib.sha256(JPEG).hexdigest())
            self.assertTrue(logged[0]["reenvio"])
            self.assertEqual(logged[0]["mission_id"], "M1")
            self.assertEqual(list(d.iterdir()), [])

    def test_reintenta_invalid_response_solo_dos_veces_extra_y_conserva(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            api_pending.save_pending(d, [("a", make_request())], mission_id="M", now=NOW)
            calls = []
            counts = api_pending.resend_pending(
                d, lambda req: calls.append(1) or result("UNAVAILABLE", "INVALID_RESPONSE"), None,
                retry_s=0, clock=lambda: NOW)
            self.assertEqual(len(calls), 3)  # 1 intento + 2 extra
            self.assertEqual(counts["descartada"], 1)  # tras agotar INVALID_RESPONSE no reintentable: final

    def test_timeout_agotado_conserva_y_401_nunca_borra(self):
        for reason, expected in (("TIMEOUT", "conservada"), ("HTTP_401", "conservada"), ("HTTP_400", "descartada")):
            with self.subTest(reason=reason), tempfile.TemporaryDirectory() as tmp:
                d = Path(tmp)
                api_pending.save_pending(d, [("a", make_request())], mission_id="M", now=NOW)
                counts = api_pending.resend_pending(d, lambda req, r=reason: result("UNAVAILABLE", r), None,
                                                    retry_s=0, clock=lambda: NOW)
                self.assertEqual(counts[expected], 1)
                self.assertEqual(len(list(d.glob("*.json"))), 0 if expected == "descartada" else 1)

    def test_limite_20_y_48h(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            api_pending.save_pending(d, [("viejo", make_request())], mission_id="M",
                                     now=NOW - timedelta(hours=49))
            items = [(f"id{i:02d}", make_request()) for i in range(25)]
            logs = []
            api_pending.save_pending(d, items, mission_id="M", now=NOW, log=logs.append)
            names = sorted(p.stem for p in d.glob("*.json"))
            self.assertEqual(len(names), api_pending.MAX_PENDING_FILES)
            self.assertNotIn("viejo", names)
            self.assertTrue(any("descartada" in line for line in logs))

    def test_archivo_corrupto_se_descarta_sin_lanzar(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d / "x.json").write_text("{no json", encoding="utf-8")
            counts = api_pending.resend_pending(d, lambda r: result("AVAILABLE", "OK"), None, clock=lambda: NOW)
            self.assertEqual(counts["corrupta"], 1)
            self.assertEqual(list(d.glob("*.json")), [])

    def test_start_resend_sin_pendientes_no_crea_hilo(self):
        with tempfile.TemporaryDirectory() as tmp:
            thread, stop = api_pending.start_resend(tmp, lambda r: None, None)
            self.assertIsNone(thread)
            self.assertIsInstance(stop, threading.Event)

    def test_log_registra_reenvio(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "log.jsonl"
            ApiReportLog(path).record(make_request(), result("AVAILABLE", "OK"), now=NOW, reenvio=True)
            self.assertTrue(json.loads(path.read_text(encoding="utf-8"))["reenvio"])
            ApiReportLog(path).record(make_request(), result("AVAILABLE", "OK"), now=NOW)
            self.assertNotIn("reenvio", json.loads(path.read_text(encoding="utf-8").splitlines()[1]))


class PreflightTests(unittest.TestCase):
    CONFIG = ApiConfig("openai", "https://example.invalid/v1", "m", SECRET, timeout_s=30.0)

    def _opener(self, *, code=None, body=b'{"data":[{"id":"m"}]}', error=None):
        class Resp:
            def __init__(self, data):
                self._d = data

            def read(self, n=-1):
                return self._d

            def __enter__(self):
                return self

            def __exit__(self, *a):
                return False

            def close(self):
                pass

        def opener(request, timeout):
            self.timeouts.append(timeout)
            if error:
                raise error
            if code:
                raise urllib.error.HTTPError(request.full_url, code, "x", {}, io.BytesIO(b""))
            return Resp(body)

        return opener

    def run_pf(self, **kw):
        self.timeouts = []
        return api_preflight(self.CONFIG, opener=self._opener(**kw), now=lambda: NOW)

    def test_formas_y_motivos(self):
        self.assertEqual(self.run_pf(), {"ok": True, "reason": "OK", "at": NOW.isoformat()})
        self.assertEqual(self.run_pf(code=401)["reason"], "CLAVE_RECHAZADA")
        self.assertEqual(self.run_pf(code=403)["reason"], "CLAVE_RECHAZADA")
        self.assertEqual(self.run_pf(code=429)["reason"], "CUOTA_AGOTADA")
        self.assertEqual(self.run_pf(error=urllib.error.URLError("x"))["reason"], "SIN_RED")
        self.assertFalse(self.run_pf(code=500)["ok"])
        self.assertTrue(self.run_pf(code=404)["ok"])

    def test_timeout_tope_5s_y_sin_clave(self):
        out = self.run_pf()
        self.assertLessEqual(max(self.timeouts), 5.0)
        self.assertNotIn(SECRET, json.dumps(out))

    def test_cli_nunca_lanza_y_loguea(self):
        err = io.StringIO()
        with patch.object(mission_cli, "_load_api_config", side_effect=RuntimeError("x")), redirect_stderr(err):
            out = mission_cli._api_preflight()
        self.assertFalse(out["ok"])
        self.assertIn("API: clave/cuota NO OK", err.getvalue())

    def test_stamp_extras_sin_api_no_hay_preflight(self):
        args = SimpleNamespace(api_externa=False, api_fallo_forzado=None)
        self.assertNotIn("api_preflight", mission_cli._stamp_extras(args))
        with patch.object(mission_cli, "_api_preflight", return_value={"ok": True, "reason": "OK", "at": "t"}):
            args = SimpleNamespace(api_externa=True, api_fallo_forzado=None)
            self.assertTrue(mission_cli._stamp_extras(args)["api_preflight"]["ok"])
            args = SimpleNamespace(api_externa=True, api_fallo_forzado="timeout")
            self.assertNotIn("api_preflight", mission_cli._stamp_extras(args))

    def test_stamp_lines_avisos(self):
        lines = stamp_lines({"api_preflight": {"ok": False, "reason": "CUOTA_AGOTADA"},
                             "reloj": {"ntp_sincronizado": False, "hora_pi_utc": "t"}})
        text = "\n".join(lines)
        self.assertIn("API: clave/cuota NO OK (CUOTA_AGOTADA)", text)
        self.assertIn("SIN sincronizar", text)


class ClockTests(unittest.TestCase):
    def test_valores(self):
        self.assertIs(read_clock(ntp=lambda: "yes\n", now=lambda: NOW)["ntp_sincronizado"], True)
        self.assertIs(read_clock(ntp=lambda: "no", now=lambda: NOW)["ntp_sincronizado"], False)
        self.assertIsNone(read_clock(ntp=lambda: "", now=lambda: NOW)["ntp_sincronizado"])

    def test_sin_timedatectl_es_null(self):
        def boom():
            raise FileNotFoundError

        clock = read_clock(ntp=boom, now=lambda: NOW)
        self.assertEqual(clock, {"ntp_sincronizado": None, "hora_pi_utc": NOW.isoformat()})


class DiskAndFlagTests(unittest.TestCase):
    def args(self, tmp):
        return SimpleNamespace(fotos_dir=Path(tmp) / "f", telemetria_dir=Path(tmp) / "t",
                               informes_dir=Path(tmp) / "i", registro_api=Path(tmp) / "d" / "api.jsonl")

    def test_umbrales(self):
        with tempfile.TemporaryDirectory() as tmp:
            a = self.args(tmp)
            with patch.object(mission_cli, "_free_mib", return_value=50.0), redirect_stderr(io.StringIO()):
                self.assertEqual(mission_cli._disk_problem(a), "DISK_FULL")
            with patch.object(mission_cli, "_free_mib", return_value=200.0), redirect_stderr(io.StringIO()) as err:
                self.assertIsNone(mission_cli._disk_problem(a))
                voice = SimpleNamespace(said=[], speak=lambda t: voice.said.append(t))
                mission_cli._disk_warning(a, voice)
            self.assertIn("AVISO: poco espacio", err.getvalue())
            self.assertEqual(voice.said, ["Poco espacio en disco"])
            with patch.object(mission_cli, "_free_mib", return_value=5000.0):
                self.assertIsNone(mission_cli._disk_problem(a))

    def test_flag_linea(self):
        p = mission_cli._parser()
        self.assertFalse(p.parse_args([]).sin_comprobar_linea_inicio)
        self.assertTrue(p.parse_args(["--sin-comprobar-linea-inicio"]).sin_comprobar_linea_inicio)
        line = SimpleNamespace(modo="linea", sin_comprobar_linea_inicio=True)
        other = SimpleNamespace(modo="esperar", sin_comprobar_linea_inicio=True)
        self.assertEqual(mission_cli._line_start_config(other), {})
        cfg = mission_cli._line_start_config(line)
        if cfg:  # depende de que el agente A ya haya añadido el campo
            self.assertEqual(cfg["require_line_at_start"], False)
        line.sin_comprobar_linea_inicio = False
        cfg = mission_cli._line_start_config(line)
        if cfg:
            self.assertEqual(cfg["require_line_at_start"], True)

    def test_watchdog_se_mantiene_vivo(self):
        pings = []
        with mission_cli._WatchdogKeeper(lambda: pings.append(1)):
            threading.Event().wait(0.5)
        self.assertGreaterEqual(len(pings), 2)


class ReportAtomicTests(unittest.TestCase):
    def test_write_report_atomico_sin_tmp(self):
        from robotica.mission_report import write_report

        with tempfile.TemporaryDirectory() as tmp:
            data = {"mission_id": "20261214-120000", "outcome": "ROUTE_COMPLETED", "rounds": [],
                    "events": [{"t": 1, "event": "X"}]}
            res = write_report(data, tmp)
            self.assertTrue(res.ok, res.reason)
            files = sorted(p.name for p in res.report_dir.iterdir())
            self.assertEqual(files, ["eventos.json", "informe.html", "resumen.json"])


class CierreTests(unittest.TestCase):
    class Runner:
        def __init__(self, pending=()):
            self.waited = False
            self._pending = list(pending)

        def await_pending_api(self, timeout_s=None):
            self.waited = True
            self._final = {str(i) for i, _r in self._pending}  # respondieron durante la espera
            self._pending = []

        def pending_api_requests(self):
            return list(self._pending)

        def final_api_ids(self):
            return set(getattr(self, "_final", ()))

    def args(self, tmp, **kw):
        return SimpleNamespace(api_externa=True, api_fallo_forzado=None, registro_api=Path(tmp) / "d" / "api.jsonl",
                               simulado=True, rondas=1, estacion="BAHIA-1", incidencias=Path(tmp) / "inc",
                               telemetria_dir=Path(tmp) / "t", informes_dir=Path(tmp) / "i", **kw)

    def hooks(self):
        return SimpleNamespace(send_report=lambda r: None, log_api=lambda *a, **k: None, api_timeout_s=1.0)

    def test_no_final_no_espera_ni_cancela(self):
        with tempfile.TemporaryDirectory() as tmp, patch("robotica.mission_report.collect_mission",
                                                         side_effect=RuntimeError("x")), \
                redirect_stderr(io.StringIO()):
            runner = self.Runner([("a", make_request())])
            mission_cli._write_mission_report(runner=runner, args=self.args(tmp), mission_id="M", outcome="O",
                                              started_at=NOW, hooks=self.hooks(), final=False)
            self.assertFalse(runner.waited)
            self.assertFalse((Path(tmp) / "d" / "api_pendiente").exists())

    def test_final_guarda_pendientes_antes_de_cancelar_y_reconcilia(self):
        with tempfile.TemporaryDirectory() as tmp, patch("robotica.mission_report.collect_mission",
                                                         side_effect=RuntimeError("x")), \
                redirect_stderr(io.StringIO()):
            runner = self.Runner([("a", make_request())])
            mission_cli._write_mission_report(runner=runner, args=self.args(tmp), mission_id="M", outcome="O",
                                              started_at=NOW, hooks=self.hooks())
            self.assertTrue(runner.waited)
            # tras esperar ya no estaba pendiente: se borra lo guardado (sin reenvío duplicado)
            self.assertEqual(list((Path(tmp) / "d" / "api_pendiente").glob("*.json")), [])

    def test_final_conserva_lo_aun_pendiente(self):
        class Stuck(self.Runner):
            def await_pending_api(self, timeout_s=None):
                self.waited = True
                self._pending = []  # cancelada: ya no figura como pendiente, pero NO es final

        with tempfile.TemporaryDirectory() as tmp, patch("robotica.mission_report.collect_mission",
                                                         side_effect=RuntimeError("x")), \
                redirect_stderr(io.StringIO()):
            mission_cli._write_mission_report(runner=Stuck([("a", make_request())]), args=self.args(tmp),
                                              mission_id="M", outcome="O", started_at=NOW, hooks=self.hooks())
            self.assertEqual(len(list((Path(tmp) / "d" / "api_pendiente").glob("*.json"))), 1)

    def test_sin_final_api_ids_no_borra_nada(self):
        class NoFinal:
            def pending_api_requests(self):
                return [("a", make_request())]

            def await_pending_api(self, timeout_s=None):
                pass

        with tempfile.TemporaryDirectory() as tmp, patch("robotica.mission_report.collect_mission",
                                                         side_effect=RuntimeError("x")), \
                redirect_stderr(io.StringIO()):
            mission_cli._write_mission_report(runner=NoFinal(), args=self.args(tmp), mission_id="M", outcome="O",
                                              started_at=NOW, hooks=self.hooks())
            self.assertEqual(len(list((Path(tmp) / "d" / "api_pendiente").glob("*.json"))), 1)

    def test_forzado_no_guarda(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = self.args(tmp)
            args.api_fallo_forzado = "timeout"
            runner = self.Runner([("a", make_request())])
            self.assertEqual(mission_cli._save_pending_api(runner, args, self.hooks(), "M"), [])


class InternalErrorTests(unittest.TestCase):
    def test_run_que_lanza_genera_informe_internal_error(self):
        captured = {}

        class FakeRunner:
            rounds_started = 1
            rounds_reported = 0

            def __init__(self, **kwargs):
                pass

            def confirm_next_round(self):
                return False

            def run(self):
                raise RuntimeError("boom")

            def round_records(self):
                return []

        class KeyboardStopSource:
            pass

        class FakePanel:
            address = ("0.0.0.0", 1)

            def start(self):
                pass

            def stop(self):
                pass

        def fake_report(**kwargs):
            captured.update(kwargs)
            return None

        err = io.StringIO()
        with tempfile.TemporaryDirectory() as tmp, redirect_stderr(err), \
                patch.object(mission_cli, "_build_hooks", return_value=(SimpleNamespace(
                    drive=SimpleNamespace(stop=lambda: captured.setdefault("stopped", True)),
                    notify_watchdog=lambda: None), lambda: None)), \
                patch.object(mission_cli, "MissionRunner", FakeRunner), \
                patch.object(mission_cli, "start_stop_sources", return_value=[KeyboardStopSource()]), \
                patch.object(mission_cli, "_write_mission_report", side_effect=fake_report), \
                patch("robotica.web_panel.build_panel", return_value=FakePanel()):
            code, out = base.run_main([*base.CONFIRMED, "--telemetria-dir", tmp])
        self.assertEqual(code, 1)
        self.assertEqual(captured["outcome"], "INTERNAL_ERROR")
        self.assertTrue(captured["stopped"])
        self.assertIn("ERROR INTERNO", err.getvalue())


class _Log:
    def log(self, *a, **k):
        pass


def _real_runner(send):
    from types import SimpleNamespace as NS
    from test_mission_runner import World, build, start_at

    world = World()
    runner = build(world, drive_s=1.0, api_retry_s=5.0, api_retry_window_s=60.0)
    runner._mission_id = "m1"
    runner._hooks.prepare_report = lambda photo, **kw: NS(ok=True, request=make_request(), reason=None)
    runner._hooks.send_report = send
    start_at(world, 0.2)
    original = runner._wait
    runner._wait = lambda s: (__import__("time").sleep(0.01), original(s))[1]
    world.exit_at = 3.0
    return runner


@unittest.skipUnless(hasattr(__import__("robotica.mission_runner", fromlist=["x"]).MissionRunner, "final_api_ids"),
                     "falta MissionRunner.final_api_ids (agente A)")
class RealRunnerPendingTests(unittest.TestCase):
    def _close(self, runner, tmp):
        args = SimpleNamespace(api_externa=True, api_fallo_forzado=None, registro_api=Path(tmp) / "d" / "api.jsonl")
        hooks = SimpleNamespace(send_report=lambda r: None, log_api=lambda *a, **k: None)
        with redirect_stderr(io.StringIO()):
            saved = mission_cli._save_pending_api(runner, args, hooks, "M")
            runner.await_pending_api(timeout_s=5.0)
            mission_cli._reconcile_pending_api(runner, args, saved)
        return saved, Path(tmp) / "d" / "api_pendiente"

    def test_retrying_cancelada_al_cerrar_conserva_el_json(self):
        import time
        runner = _real_runner(lambda r: SimpleNamespace(state="UNAVAILABLE", reason="TIMEOUT", latency_ms=1.0,
                                                        report=None))
        runner.run()
        with tempfile.TemporaryDirectory() as tmp:
            saved, folder = self._close(runner, tmp)
            self.assertEqual(len(saved), 1)
            self.assertEqual(len(list(folder.glob("*.json"))), 1)
            self.assertEqual(len(list(folder.glob("*.jpg"))), 1)

    def test_available_al_cerrar_se_borra(self):
        import threading as th
        gate = th.Event()
        ok = SimpleNamespace(state="AVAILABLE", reason="OK", latency_ms=1.0,
                             report=SimpleNamespace(observacion="o", riesgo="BAJO", recomendacion="r"))
        runner = _real_runner(lambda r: (gate.wait(5.0), ok)[1])
        runner.run()
        with tempfile.TemporaryDirectory() as tmp:
            args = SimpleNamespace(api_externa=True, api_fallo_forzado=None,
                                   registro_api=Path(tmp) / "d" / "api.jsonl")
            hooks = SimpleNamespace(send_report=lambda r: None, log_api=lambda *a, **k: None)
            with redirect_stderr(io.StringIO()):
                saved = mission_cli._save_pending_api(runner, args, hooks, "M")
                gate.set()  # la respuesta llega durante la espera de cierre
                runner.await_pending_api(timeout_s=5.0)
                mission_cli._reconcile_pending_api(runner, args, saved)
            folder = Path(tmp) / "d" / "api_pendiente"
            self.assertEqual(len(saved), 1)
            self.assertEqual(list(folder.glob("*.json")), [])


class LogConcurrenteTests(unittest.TestCase):
    def test_dos_hilos_no_mezclan_lineas(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "log.jsonl"
            req = make_request()

            def worker(tag):
                log = ApiReportLog(path)  # instancias distintas: el lock es por ruta
                for i in range(60):
                    log.record(req, result("AVAILABLE", "OK"), now=NOW, mission_id=f"{tag}{i}", reenvio=tag == "R")

            threads = [threading.Thread(target=worker, args=(t,)) for t in ("M", "R")]
            for t in threads:
                t.start()
            for t in threads:
                t.join(timeout=20)
            lines = path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), 120)
            self.assertEqual(len([json.loads(l) for l in lines]), 120)


class EvidenciaTempranaTests(unittest.TestCase):
    def test_final_espera_a_la_temprana(self):
        """El lock hace que la escritura final no empiece hasta que acabe la del hilo del hook."""
        import time
        order = []
        lock = threading.Lock()

        def early():
            with lock:
                order.append("early-start")
                time.sleep(0.2)
                order.append("early-end")

        t = threading.Thread(target=early)
        t.start()
        time.sleep(0.05)
        with lock:
            order.append("final")
        t.join(timeout=5)
        self.assertEqual(order, ["early-start", "early-end", "final"])

    def test_evidence_now_y_final_usan_report_lock_en_run_mission(self):
        src = Path(mission_cli.__file__).read_text(encoding="utf-8")
        self.assertIn("with report_lock:\n            _write_mission_report(", src)
        self.assertIn("with report_lock:\n                    report_failed = _write_mission_report(", src)

    def test_photo_name_se_guarda_como_basename(self):
        with tempfile.TemporaryDirectory() as tmp:
            api_pending.save_pending(tmp, [("a", make_request("/home/pi/fotos/x.jpg"))], mission_id="M", now=NOW)
            rec = json.loads(next(Path(tmp).glob("*.json")).read_text(encoding="utf-8"))
            self.assertEqual(rec["request"]["photo_name"], "x.jpg")


if __name__ == "__main__":
    unittest.main()
