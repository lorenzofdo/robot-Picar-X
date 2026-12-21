"""Pruebas del informe final automático de misión (HTML autocontenido y resumen JSON)."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import io
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from contextlib import redirect_stderr, redirect_stdout

from robotica import mission_cli
from robotica.autonomy import AutonomyConfig, DriveMode
from robotica.contracts import ObservationQuality, SensorObservation
from robotica.control_bus import ControlBus
from robotica.external_client import ApiCallResult, ApiReportLog
from robotica.external_report import ExternalReport, build_report_request
from robotica.incident_log import IncidentLog
from robotica.mission_report import (
    SAFETY_NOTICE,
    build_summary,
    collect_mission,
    render_html,
    write_report,
)
from robotica.mission_runner import MissionConfig, MissionHooks, MissionRunner
from robotica.simulation import build_sim_jpeg
from robotica.stop_arbiter import StopArbiter

BASE_TIME = datetime(2026, 12, 1, 20, 15, 0, tzinfo=timezone.utc)
MISSION_ID = "20261201-201500"
FAKE_API_KEY = "sk-secreto-no-exponer-99887766"
FAKE_PANEL_TOKEN = "token-panel-secreto-1234567890"


class _FakeWorld:
    def __init__(self) -> None:
        self.t = 0.0
        self.events: list[tuple] = []
        self.script: list[tuple[float, callable]] = []
        self.exit_at: float | None = None
        self.bus: ControlBus | None = None

    def monotonic(self) -> float:
        return self.t

    def wall(self) -> datetime:
        return BASE_TIME + timedelta(seconds=self.t)

    def wait(self, seconds: float) -> None:
        self.t = round(self.t + seconds, 6)
        if self.bus is not None:
            self.bus.heartbeat()
        for item in list(self.script):
            if self.t >= item[0]:
                self.script.remove(item)
                item[1]()

    def should_exit(self) -> bool:
        return self.exit_at is not None and self.t >= self.exit_at

    def read_distance(self) -> SensorObservation:
        return SensorObservation("ultrasonic_front", 120.0, "cm", self.wall(), ObservationQuality.VALID)

    def drive_forward(self, speed: float) -> None:
        self.events.append(("forward", speed))

    def stop(self) -> None:
        self.events.append(("stop",))

    def set_steering(self, deg: float) -> None:
        self.events.append(("steer", deg))

    def center(self) -> None:
        self.events.append(("center",))


def _write_photos(folder: Path, count: int = 3, *, residue: bool = True) -> list[Path]:
    folder.mkdir(parents=True, exist_ok=True)
    paths: list[Path] = []
    for i in range(count):
        p = folder / f"evidencia_{i}.jpg"
        p.write_bytes(build_sim_jpeg(residue=residue, variant=i))
        paths.append(p)
    return paths


def _build_runner(
    world: _FakeWorld,
    *,
    photos: list[Path],
    classify_fn,
    send_report=None,
    log_api=None,
    log_incident=None,
    prepare_report=None,
    station_id: str = "BAHIA-1",
    rounds: int = 1,
) -> MissionRunner:
    arbiter = StopArbiter(monotonic=world.monotonic)
    bus = ControlBus(arbiter=arbiter, monotonic=world.monotonic)
    world.bus = bus
    photo_iter = iter(photos)
    hooks = MissionHooks(
        read_distance=world.read_distance,
        drive=world,
        steering=world,
        beat_control=lambda: True,
        set_armed=lambda armed: None,
        supervisor_ready=lambda: (True, "OK"),
        capture_photo=lambda: next(photo_iter, None),
        classify=classify_fn,
        station_photos=len(photos) if photos else 3,
        station_id=station_id,
        log_incident=log_incident,
        prepare_report=prepare_report,
        send_report=send_report,
        log_api=log_api,
    )
    return MissionRunner(
        config=MissionConfig(drive_s=1.0, require_supervisor=False, rounds=rounds),
        autonomy=AutonomyConfig(mode=DriveMode.ESPERAR, stop_cm=20, avoid_cm=40, clear_cm=60),
        hooks=hooks,
        bus=bus,
        arbiter=arbiter,
        monotonic=world.monotonic,
        wall_clock=world.wall,
        wait=world.wait,
        should_exit=world.should_exit,
        mission_id=MISSION_ID,
    )


class MissionReportTests(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory(prefix="test-report-")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)

    def test_incident_with_three_photos_and_api_generates_complete_html_and_summary(self) -> None:
        photos = _write_photos(self.tmp / "capturas", 3, residue=True)
        inc_path = self.tmp / "incidencias.jsonl"
        api_path = self.tmp / "informes_api.jsonl"
        telem_dir = self.tmp / "telemetria"
        telem_dir.mkdir(parents=True, exist_ok=True)
        (telem_dir / f"mision_{MISSION_ID}_r1.jsonl").write_text(
            json.dumps({"resumen": {
                "ronda": 1, "muestras": 14, "intervalo_medio_ms": 250.0, "intervalo_max_ms": 290.0,
                "fases": [{"fase": "DESPLAZAMIENTO", "duracion_s": 1.0}, {"fase": "INSPECCIÓN", "duracion_s": 0.5}],
            }}) + "\n",
            encoding="utf-8",
        )
        inc_log = IncidentLog(inc_path)
        api_log = ApiReportLog(api_path)

        votes = iter([
            SimpleNamespace(decision="OK", confidence=0.92, latency_ms=32.0, reason="CLASSIFIED",
                            category="sin_residuo", can_report_ok=True),
            SimpleNamespace(decision="INCIDENCIA", confidence=0.89, latency_ms=38.0, reason="WASTE_DETECTED",
                            category="plastico", can_report_ok=True),
            SimpleNamespace(decision="OK", confidence=0.94, latency_ms=30.0, reason="CLASSIFIED",
                            category="sin_residuo", can_report_ok=True),
        ])

        def send_fn(req):
            idx = req.photo_index
            rep = ExternalReport(
                observacion=f"Observacion detallada foto {idx}",
                riesgo="medio" if idx == 1 else "bajo",
                recomendacion=f"Recomendacion operativa {idx}",
            )
            return ApiCallResult(
                state="AVAILABLE",
                reason="OK",
                latency_ms=410.0 + idx * 10,
                report=rep,
                response_text=json.dumps({
                    "observacion": rep.observacion, "riesgo": rep.riesgo, "recomendacion": rep.recomendacion,
                }),
            )

        from functools import partial
        world = _FakeWorld()
        runner = _build_runner(
            world,
            photos=photos,
            classify_fn=lambda path: next(votes),
            log_incident=inc_log.record,
            prepare_report=partial(build_report_request, mission_state="SAFE_STOPPED",
                                   max_distance_age=timedelta(seconds=30)),
            send_report=send_fn,
            log_api=partial(api_log.record, provider="openai", model="gpt-4o-mini"),
        )
        world.script.append((0.2, lambda: world.bus.submit_start("inicio-1")))
        world.exit_at = 3.0
        outcome = runner.run()
        runner.await_pending_api(timeout_s=5.0)
        self.assertEqual(outcome, "ROUTE_COMPLETED")

        records = runner.round_records()
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0]["final_state"], "INCIDENCIA_ABIERTA")
        self.assertEqual(len(records[0]["votes"]), 3)
        self.assertEqual([v["ok"] for v in records[0]["votes"]], [True, False, True])

        data = collect_mission(
            runner,
            mission_id=MISSION_ID,
            outcome=outcome,
            simulated=True,
            api_log_path=api_path,
            incidents_path=inc_path,
            telemetry_dir=telem_dir,
        )
        res = write_report(data, self.tmp / "misiones")
        self.assertTrue(res.ok, res.reason)
        self.assertTrue(res.html_path.is_file())
        self.assertTrue(res.summary_path.is_file())

        summary = json.loads(res.summary_path.read_text(encoding="utf-8"))
        expected_keys = {
            "mission_id", "started_at", "ended_at", "outcome", "simulated",
            "rounds_completed", "rounds_total", "bays", "photos_total",
            "incidents_total", "api_calls_total", "api_calls_ok",
            "api_calls_failed", "api_calls_pending", "has_report_html", "modelo",
        }
        self.assertEqual(set(summary.keys()), expected_keys)
        self.assertEqual(summary["mission_id"], MISSION_ID)
        self.assertEqual(summary["outcome"], "ROUTE_COMPLETED")
        self.assertTrue(summary["simulated"])
        self.assertEqual(summary["rounds_completed"], 1)
        self.assertEqual(summary["rounds_total"], 1)
        self.assertEqual(summary["photos_total"], 3)
        self.assertEqual(summary["incidents_total"], 1)
        self.assertEqual(summary["api_calls_total"], 3)
        self.assertEqual(summary["api_calls_ok"], 3)
        self.assertEqual(summary["api_calls_failed"], 0)
        self.assertTrue(summary["has_report_html"])
        self.assertEqual(summary["bays"], [{
            "station_id": "BAHIA-1",
            "round": 1,
            "final_state": "INCIDENCIA_ABIERTA",
            "local_decision": "INCIDENCIA",
        }])

        html_text = res.html_path.read_text(encoding="utf-8")
        # 3 fotos incrustadas en base64
        self.assertEqual(html_text.count("data:image/jpeg;base64,"), 3)
        # Mapa SVG con BAHIA-1 coloreada como incidencia (#ffd0c2 / #d9352b)
        self.assertIn("<svg", html_text)
        self.assertIn('data-station="BAHIA-1"', html_text)
        self.assertIn('data-state="INCIDENCIA_ABIERTA"', html_text)
        self.assertIn("#d9352b", html_text)
        # Datos por foto: decisión local y API (observacion, riesgo, recomendacion, modelo, latencia)
        for idx in range(3):
            self.assertIn(f"evidencia_{idx}.jpg", html_text)
            self.assertIn(f"Observacion detallada foto {idx}", html_text)
            self.assertIn(f"Recomendacion operativa {idx}", html_text)
        self.assertIn("gpt-4o-mini", html_text)
        self.assertIn("410 ms", html_text)
        self.assertIn("plastico", html_text)
        self.assertIn("@media print", html_text)
        self.assertIn(SAFETY_NOTICE, html_text)

    def test_mission_without_api_and_with_partial_api_failure(self) -> None:
        photos = _write_photos(self.tmp / "fotos_sin_api", 2, residue=False)
        world = _FakeWorld()
        runner = _build_runner(
            world,
            photos=photos,
            classify_fn=lambda path: SimpleNamespace(
                decision="OK", confidence=0.95, latency_ms=20.0, reason="CLASSIFIED",
                category="sin_residuo", can_report_ok=True,
            ),
        )
        world.script.append((0.2, lambda: world.bus.submit_start("s1")))
        world.exit_at = 2.5
        outcome = runner.run()
        data_no_api = collect_mission(runner, mission_id=MISSION_ID, outcome=outcome, simulated=False)
        res_no_api = write_report(data_no_api, self.tmp / "misiones_no_api")
        self.assertTrue(res_no_api.ok)
        summary_no_api = json.loads(res_no_api.summary_path.read_text(encoding="utf-8"))
        self.assertEqual(summary_no_api["api_calls_total"], 0)
        self.assertEqual(summary_no_api["api_calls_ok"], 0)
        self.assertEqual(summary_no_api["api_calls_failed"], 0)
        self.assertFalse(summary_no_api["simulated"])
        html_no_api = res_no_api.html_path.read_text(encoding="utf-8")
        self.assertIn("NOT_REQUESTED", html_no_api)
        self.assertIn('data-state="BAHIA_LIMPIA"', html_no_api)
        self.assertIn(">REAL<", html_no_api)

        # Ahora con fallo parcial de la API (foto 0 OK, foto 1 HTTP_500, foto 2 OK)
        photos_p = _write_photos(self.tmp / "fotos_parcial", 3, residue=False)
        api_path = self.tmp / "api_parcial.jsonl"
        api_log = ApiReportLog(api_path)
        from functools import partial

        def send_partial(req):
            if req.photo_index == 1:
                return ApiCallResult(state="UNAVAILABLE", reason="HTTP_500", latency_ms=120.0)
            rep = ExternalReport("Limpio", "bajo", "Continuar")
            return ApiCallResult(state="AVAILABLE", reason="OK", latency_ms=200.0, report=rep,
                                 response_text='{"observacion":"Limpio","riesgo":"bajo","recomendacion":"Continuar"}')

        world2 = _FakeWorld()
        runner2 = _build_runner(
            world2,
            photos=photos_p,
            classify_fn=lambda path: SimpleNamespace(
                decision="OK", confidence=0.95, latency_ms=20.0, reason="CLASSIFIED",
                category="sin_residuo", can_report_ok=True,
            ),
            prepare_report=partial(build_report_request, mission_state="SAFE_STOPPED",
                                   max_distance_age=timedelta(seconds=30)),
            send_report=send_partial,
            log_api=partial(api_log.record, provider="openai", model="modelo-prueba"),
        )
        world2.script.append((0.2, lambda: world2.bus.submit_start("s2")))
        world2.exit_at = 3.0
        outcome2 = runner2.run()
        runner2.await_pending_api(timeout_s=5.0)
        data_partial = collect_mission(
            runner2, mission_id=MISSION_ID, outcome=outcome2, api_log_path=api_path,
        )
        res_partial = write_report(data_partial, self.tmp / "misiones_parcial")
        self.assertTrue(res_partial.ok)
        summary_p = json.loads(res_partial.summary_path.read_text(encoding="utf-8"))
        self.assertEqual(
            (summary_p["api_calls_total"], summary_p["api_calls_ok"], summary_p["api_calls_failed"]),
            (3, 2, 1),
        )
        html_p = res_partial.html_path.read_text(encoding="utf-8")
        self.assertIn("HTTP_500", html_p)
        self.assertIn("AVAILABLE", html_p)

    def test_early_stop_by_parada_before_reaching_bay_generates_grey_bay_and_zero_photos(self) -> None:
        world = _FakeWorld()
        arbiter = StopArbiter(monotonic=world.monotonic)
        bus = ControlBus(arbiter=arbiter, monotonic=world.monotonic)
        world.bus = bus
        hooks = MissionHooks(
            read_distance=world.read_distance,
            drive=world,
            steering=world,
            beat_control=lambda: True,
            set_armed=lambda armed: None,
            supervisor_ready=lambda: (True, "OK"),
            station_id="BAHIA-1",
        )
        runner = MissionRunner(
            config=MissionConfig(drive_s=10.0, require_supervisor=False),
            autonomy=AutonomyConfig(mode=DriveMode.ESPERAR, stop_cm=20, avoid_cm=40, clear_cm=60),
            hooks=hooks,
            bus=bus,
            arbiter=arbiter,
            monotonic=world.monotonic,
            wall_clock=world.wall,
            wait=world.wait,
            should_exit=world.should_exit,
            mission_id=MISSION_ID,
        )
        world.script.append((0.2, lambda: world.bus.submit_start("inicio-parada")))
        world.script.append((0.8, lambda: world.bus.submit_stop("parada-panel")))
        world.exit_at = 2.0
        outcome = runner.run()
        self.assertEqual(outcome, "STOPPED:PANEL")

        data = collect_mission(runner, mission_id=MISSION_ID, outcome=outcome, simulated=True)
        res = write_report(data, self.tmp / "misiones_parada")
        self.assertTrue(res.ok)
        summary = json.loads(res.summary_path.read_text(encoding="utf-8"))
        self.assertEqual(summary["outcome"], "STOPPED:PANEL")
        self.assertEqual(summary["photos_total"], 0)
        self.assertEqual(summary["rounds_completed"], 0)
        self.assertEqual(summary["bays"], [{
            "station_id": "BAHIA-1",
            "round": 1,
            "final_state": None,
            "local_decision": "UNKNOWN",
        }])
        html_text = res.html_path.read_text(encoding="utf-8")
        self.assertIn('data-state="SIN_DATOS"', html_text)
        self.assertIn("SIN DATOS", html_text)
        self.assertIn("#6e6e77", html_text)  # gris de bahía sin datos
        self.assertIn("0 fotos capturadas", html_text)

    def test_xss_payloads_in_observacion_station_id_and_response_text_are_escaped(self) -> None:
        xss_obs = '<script>alert("obs")</script><img src=x onerror=alert(1)>'
        xss_station = 'BAHIA-1"><script>alert("st")</script>'
        xss_resp = '<script>alert("resp")</script>'
        data = {
            "summary": {
                "mission_id": MISSION_ID,
                "started_at": "2026-12-01T20:15:00+00:00",
                "ended_at": "2026-12-01T20:15:05+00:00",
                "outcome": 'ROUTE_COMPLETED<script>alert("out")</script>',
                "simulated": True,
                "rounds_completed": 1,
                "rounds_total": 1,
                "bays": [{"station_id": xss_station, "round": 1, "final_state": "INCIDENCIA_ABIERTA",
                          "local_decision": "INCIDENCIA"}],
                "photos_total": 1,
                "incidents_total": 1,
                "api_calls_total": 1,
                "api_calls_ok": 1,
                "api_calls_failed": 0,
            },
            "default_station": xss_station,
            "rounds": [{
                "round": 1,
                "station_id": xss_station,
                "outcome": "ROUTE_COMPLETED",
                "final_state": "INCIDENCIA_ABIERTA",
                "local_decision": "INCIDENCIA",
                "local_category": '<script>alert("cat")</script>',
                "local_confidence": 0.8,
                "local_reason": '<script>alert("reason")</script>',
                "photos": [{
                    "index": 0,
                    "path": None,
                    "photo_name": 'foto"><script>alert(1)</script>.jpg',
                    "ok": False,
                    "category": '<script>alert("vcat")</script>',
                    "confidence": 0.8,
                    "reason": '<script>alert("vreason")</script>',
                    "latency_ms": 15.0,
                    "sha256": "abc123",
                    "api": {
                        "state": "AVAILABLE",
                        "model": 'gpt"><script>alert("m")</script>',
                        "provider": "openai",
                        "latency_ms": 100.0,
                        "sent_at": "2026-12-01T20:15:02+00:00",
                        "report": {
                            "observacion": xss_obs,
                            "riesgo": 'alto<script>alert("r")</script>',
                            "recomendacion": '<script>alert("rec")</script>',
                        },
                        "response_text": xss_resp,
                    },
                }],
            }],
            "incidents": [{
                "incident_id": 'INC-1<script>alert("inc")</script>',
                "created_at": "2026-12-01T20:15:02+00:00",
                "station_id": xss_station,
                "category": "plastico",
                "confidence": 0.8,
                "reason": '<script>alert("increason")</script>',
                "photo_name": "f0.jpg",
                "status": "pendiente",
            }],
        }
        html_text = render_html(data)
        self.assertNotIn("<script>", html_text)
        self.assertNotIn("<img src=x onerror=", html_text)
        self.assertIn("&lt;script&gt;alert(&quot;obs&quot;)&lt;/script&gt;", html_text)
        self.assertIn("&lt;script&gt;alert(&quot;st&quot;)&lt;/script&gt;", html_text)

    def test_privacy_no_paths_no_secrets_oversized_photo_placeholder_and_unwritable_dir(self) -> None:
        photo_dir = self.tmp / "carpeta_secreta_usuario"
        photos = _write_photos(photo_dir, 2, residue=False)
        # Segunda foto: supera el límite por foto
        oversized = photo_dir / "grande.jpg"
        oversized.write_bytes(build_sim_jpeg(residue=False, variant=9) + b"\x00" * 20_000)

        world = _FakeWorld()
        runner = _build_runner(
            world,
            photos=[photos[0], oversized],
            classify_fn=lambda path: SimpleNamespace(
                decision="OK", confidence=0.95, latency_ms=12.0, reason=f"OK en {photo_dir} con {FAKE_API_KEY}",
                category="sin_residuo", can_report_ok=True,
            ),
        )
        world.script.append((0.2, lambda: world.bus.submit_start("s-priv")))
        world.exit_at = 2.5
        outcome = runner.run()

        with patch.dict(os.environ, {"UAX_API_KEY": FAKE_API_KEY, "UAX_PANEL_TOKEN": FAKE_PANEL_TOKEN}):
            data = collect_mission(runner, mission_id=MISSION_ID, outcome=outcome, simulated=True)
            res = write_report(
                data,
                self.tmp / "misiones_priv",
                max_photo_bytes=10_000,  # primera foto (~1,5 KB) entra; segunda (>20 KB) pasa a placeholder
            )
        self.assertTrue(res.ok)
        html_text = res.html_path.read_text(encoding="utf-8")
        summary_text = res.summary_path.read_text(encoding="utf-8")

        for forbidden in (FAKE_API_KEY, FAKE_PANEL_TOKEN, str(photo_dir), "carpeta_secreta_usuario",
                          str(self.tmp)):
            self.assertNotIn(forbidden, html_text)
            self.assertNotIn(forbidden, summary_text)

        # Primera foto incrustada, segunda con placeholder que muestra nombre y SHA-256
        self.assertEqual(html_text.count("data:image/jpeg;base64,"), 1)
        self.assertIn("grande.jpg", html_text)
        self.assertIn("supera el tope por foto", html_text)

        # Ruta no escribible (archivo donde debería ir un directorio): devuelve ok=False sin lanzar
        blocker = self.tmp / "bloqueador_archivo"
        blocker.write_text("ocupado", encoding="utf-8")
        messages: list[str] = []
        bad = write_report(data, blocker / "sub", log=messages.append)
        self.assertFalse(bad.ok)
        self.assertTrue(bad.reason)
        self.assertEqual(len(messages), 1)

    def test_cli_simulated_mission_writes_report_and_summary_on_exit(self) -> None:
        out, err = io.StringIO(), io.StringIO()
        sim_run = self.tmp / "sim_cli"
        photos = _write_photos(self.tmp / "fotos_cli", 3, residue=False)

        class FakePanel:
            address = ("127.0.0.1", 8080)

            def start(self) -> None:
                pass

            def stop(self) -> None:
                pass

        original_runner = mission_cli.MissionRunner

        def runner_with_auto_start(**kwargs):
            bus = kwargs["bus"]
            bus.heartbeat()
            kwargs["config"] = MissionConfig(drive_s=1.0, tick_s=0.05, require_supervisor=False)
            real_wait = kwargs["wait"]
            ticks = {"n": 0}

            def fast_wait(seconds: float) -> None:
                ticks["n"] += 1
                bus.heartbeat()
                if ticks["n"] == 1:
                    bus.submit_start("cli-auto-1")
                real_wait(0.01)

            kwargs["wait"] = fast_wait
            kwargs["should_exit"] = lambda: bus.latest().get("final_state") == "BAHIA_LIMPIA"
            r = original_runner(**kwargs)
            photo_it = iter(photos)
            r._hooks.capture_photo = lambda: next(photo_it, photos[0])
            r._hooks.classify = lambda p: SimpleNamespace(
                decision="OK", confidence=0.96, latency_ms=15.0, reason="CLASSIFIED",
                category="sin_residuo", can_report_ok=True,
            )
            return r

        env = {mission_cli.TOKEN_ENV: FAKE_PANEL_TOKEN}
        with patch.dict(os.environ, env, clear=False), \
                patch("robotica.web_panel.build_panel", return_value=FakePanel()), \
                patch.object(mission_cli, "MissionRunner", side_effect=runner_with_auto_start), \
                redirect_stdout(out), redirect_stderr(err):
            code = mission_cli.main([
                "--simulado", "--run-dir", str(sim_run), "--sin-parada-teclado", "--duracion-s", "1",
            ])
        self.assertEqual(code, 0, err.getvalue())
        misiones_dir = sim_run / "misiones"
        self.assertTrue(misiones_dir.is_dir(), f"no existe {misiones_dir}")
        subdirs = [p for p in misiones_dir.iterdir() if p.is_dir()]
        self.assertEqual(len(subdirs), 1)
        report_dir = subdirs[0]
        self.assertTrue((report_dir / "informe.html").is_file())
        self.assertTrue((report_dir / "resumen.json").is_file())
        summary = json.loads((report_dir / "resumen.json").read_text(encoding="utf-8"))
        self.assertEqual(summary["mission_id"], report_dir.name)
        self.assertEqual(summary["outcome"], "ROUTE_COMPLETED")
        self.assertTrue(summary["simulated"])
        self.assertEqual(summary["photos_total"], 3)
        self.assertTrue(summary["has_report_html"])
        # _print_round sigue siendo JSON limpio en stdout
        lines = [json.loads(line) for line in out.getvalue().splitlines() if line.strip()]
        self.assertEqual(len(lines), 1)
        self.assertEqual((lines[0]["tool"], lines[0]["outcome"]), ("mission", "ROUTE_COMPLETED"))


class ApiErrorLineTests(unittest.TestCase):
    def test_line_names_error_type_and_keeps_local_decision(self) -> None:
        from robotica.mission_report import api_error_line
        self.assertEqual(
            api_error_line("TIMEOUT", "INCIDENCIA", "plastico", 0.93),
            "API: ERROR (timeout) \u2014 decisi\u00f3n local conservada: INCIDENCIA, clase plastico, confianza 0.93")
        self.assertIn("(HTTP 503)", api_error_line("HTTP_503", "OK", None, None))
        self.assertIn("(red)", api_error_line("NETWORK_ERROR", "OK", None, None))
        self.assertIn("(respuesta inv\u00e1lida)", api_error_line("INVALID_RESPONSE", "OK", None, None))
        self.assertIn("OK, clase -, confianza -", api_error_line("TIMEOUT", "OK", None, None))

    def test_unknown_reason_is_bounded_and_cleaned(self) -> None:
        from robotica.mission_report import api_error_line
        line = api_error_line("x<b>" * 100, "OK", "a" * 200, 0.5)
        self.assertLess(len(line), 300)


class PanelIntervalsSummaryTests(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory(prefix="test-intervalos-")
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "panel_intervalos.jsonl"

    def _write(self, *items) -> None:
        self.path.write_text("".join((i if isinstance(i, str) else json.dumps(i)) + "\n" for i in items),
                             encoding="utf-8")

    def test_summary_aggregates_batches(self) -> None:
        from robotica.mission_report import summarize_panel_intervals
        self._write(
            {"n": 10, "media_ms": 500.0, "p50_ms": 498.0, "p95_ms": 560.0, "max_ms": 600.0, "perdidas": 0,
             "nominal_ms": 500},
            {"n": 30, "media_ms": 520.0, "p50_ms": 505.0, "p95_ms": 700.0, "max_ms": 900.0, "perdidas": 2,
             "nominal_ms": 500},
            "basura que no es json",
            {"n": -5, "media_ms": 1.0, "p50_ms": 1.0, "p95_ms": 1.0, "max_ms": 1.0, "perdidas": 0,
             "nominal_ms": 500},
        )
        summary = summarize_panel_intervals(self.path)
        self.assertEqual(summary["lotes"], 2)
        self.assertEqual(summary["n"], 40)
        self.assertAlmostEqual(summary["media_ms"], 515.0)  # media ponderada por n
        self.assertEqual(summary["p95_max_lotes_ms"], 700.0)
        self.assertEqual(summary["max_ms"], 900.0)
        self.assertEqual(summary["perdidas"], 2)
        self.assertEqual(summary["nominal_ms"], 500)
        self.assertAlmostEqual(summary["tasa_perdida"], 2 / 42, places=4)

    def test_batches_without_samples_do_not_distort_p50(self) -> None:
        from robotica.mission_report import summarize_panel_intervals
        self._write(
            {"n": 10, "media_ms": 500.0, "p50_ms": 500.0, "p95_ms": 550.0, "max_ms": 560.0, "perdidas": 0,
             "nominal_ms": 500},
            {"n": 0, "media_ms": 0, "p50_ms": 0, "p95_ms": 0, "max_ms": 0, "perdidas": 9, "nominal_ms": 500},
        )
        summary = summarize_panel_intervals(self.path)
        self.assertEqual((summary["p50_mediana_lotes_ms"], summary["perdidas"]), (500.0, 9))

    def test_missing_or_empty_file_gives_none(self) -> None:
        from robotica.mission_report import summarize_panel_intervals
        self.assertIsNone(summarize_panel_intervals(self.path))
        self.assertIsNone(summarize_panel_intervals(None))
        self._write("")
        self.assertIsNone(summarize_panel_intervals(self.path))


class TraceabilityReportTests(unittest.TestCase):
    """H3-04/05/07 en el informe: error de API con decisi\u00f3n local, intervalos del navegador y sello."""

    STAMP = {"sha": "b" * 40, "arbol": "MODIFICADO", "archivos_modificados": ["autonomy.py"],
             "archivos_total": 1, "config_sha256": "c" * 64, "velocidad": 0.6, "api_fallo_forzado": "timeout"}

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory(prefix="test-traza-")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)

    def _mission_with_failing_api(self):
        from functools import partial
        photos = _write_photos(self.tmp / "fotos", 2, residue=True)
        api_path = self.tmp / "informes_api.jsonl"
        api_log = ApiReportLog(api_path)
        world = _FakeWorld()
        runner = _build_runner(
            world, photos=photos,
            classify_fn=lambda path: SimpleNamespace(decision="INCIDENCIA", confidence=0.89, latency_ms=38.0,
                                                     reason="WASTE_DETECTED", category="plastico",
                                                     can_report_ok=True),
            prepare_report=partial(build_report_request, mission_state="SAFE_STOPPED",
                                   max_distance_age=timedelta(seconds=30)),
            send_report=lambda req: ApiCallResult(state="UNAVAILABLE", reason="TIMEOUT", latency_ms=10000.0),
            log_api=partial(api_log.record, provider="openai", model="m"),
        )
        world.script.append((0.2, lambda: world.bus.submit_start("t1")))
        world.exit_at = 3.0
        outcome = runner.run()
        runner.await_pending_api(timeout_s=5.0)
        return runner, outcome, api_path

    def test_report_records_api_error_and_local_decision_together(self) -> None:
        runner, outcome, api_path = self._mission_with_failing_api()
        data = collect_mission(runner, mission_id=MISSION_ID, outcome=outcome, api_log_path=api_path)
        html_text = render_html(data)
        self.assertIn("API: ERROR (timeout)", html_text)
        self.assertIn("decisi\u00f3n local conservada: INCIDENCIA, clase plastico, confianza 0.89", html_text)

    def test_report_and_summary_carry_stamp_and_intervals(self) -> None:
        runner, outcome, api_path = self._mission_with_failing_api()
        intervals = self.tmp / "panel_intervalos.jsonl"
        intervals.write_text(json.dumps({"n": 10, "media_ms": 501.0, "p50_ms": 500.0, "p95_ms": 560.0,
                                         "max_ms": 640.0, "perdidas": 1, "nominal_ms": 500}) + "\n",
                             encoding="utf-8")
        data = collect_mission(runner, mission_id=MISSION_ID, outcome=outcome, api_log_path=api_path,
                               run_stamp=self.STAMP, panel_intervals_path=intervals)
        res = write_report(data, self.tmp / "misiones")
        self.assertTrue(res.ok, res.reason)
        html_text = res.html_path.read_text(encoding="utf-8")
        self.assertIn("b" * 40, html_text)
        self.assertIn("c" * 64, html_text)
        self.assertIn("C\u00d3DIGO MODIFICADO", html_text)
        self.assertIn("autonomy.py", html_text)
        self.assertIn("0.6", html_text)
        self.assertIn("Intervalo de sondeo en el navegador", html_text)
        self.assertIn("560", html_text)
        summary = json.loads(res.summary_path.read_text(encoding="utf-8"))
        self.assertEqual(summary["sello"]["sha"], "b" * 40)
        self.assertEqual(summary["sello"]["arbol"], "MODIFICADO")
        self.assertEqual(summary["intervalos_panel"]["n"], 10)

    def test_clean_stamp_has_no_modified_warning_and_no_stamp_keeps_old_summary(self) -> None:
        runner, outcome, api_path = self._mission_with_failing_api()
        clean = dict(self.STAMP, arbol="LIMPIO", archivos_modificados=[], archivos_total=0)
        html_text = render_html(collect_mission(runner, mission_id=MISSION_ID, outcome=outcome,
                                                run_stamp=clean))
        self.assertNotIn("C\u00d3DIGO MODIFICADO", html_text)
        plain = build_summary(collect_mission(runner, mission_id=MISSION_ID, outcome=outcome))
        self.assertNotIn("sello", plain)
        self.assertNotIn("intervalos_panel", plain)

    def test_stamp_text_is_escaped(self) -> None:
        runner, outcome, _ = self._mission_with_failing_api()
        evil = dict(self.STAMP, archivos_modificados=["<script>alert(1)</script>"])
        html_text = render_html(collect_mission(runner, mission_id=MISSION_ID, outcome=outcome, run_stamp=evil))
        self.assertNotIn("<script>alert(1)", html_text)


if __name__ == "__main__":
    unittest.main()
