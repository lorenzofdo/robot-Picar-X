"""Pruebas de extremo a extremo de la misión simulada: proceso real y HTTP real.

Cada caso arranca ``python -B -m robotica.mission_cli --simulado ...`` como subproceso,
habla con el panel por HTTP (token en ``X-Panel-Token``, latidos cada 250 ms) y espera
por condición (nunca con pausas fijas). Si una pieza deja de encajar (CLI, panel, bus,
misión, telemetría, incidencias, cliente de la API), alguna de estas pruebas falla.

Se omiten con ``E2E_SKIP=1``. Sin señales POSIX (Windows) el subproceso no se puede
cerrar de forma ordenada: allí no se comprueban la línea JSON final ni el resumen del
registro de telemetría (``GRACEFUL``).
"""

from __future__ import annotations

import http.client
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOKEN = "token-e2e-de-prueba-0123456789"
API_KEY = "sk-e2e-clave-secreta-987654"
# El móvil late cada 250 ms. En los ejecutores compartidos de CI (variable CI) el hilo del
# cliente puede retrasarse más de 0,5 s y provocar un LINK_LOST que no es del robot: allí se
# late cada 100 ms. El tiempo de corte del enlace (0,5 s) no cambia.
HEARTBEAT_S = 0.1 if os.environ.get("CI") else 0.25
CASE_TIMEOUT_S = 45.0  # tope duro por caso: pasado este tiempo se mata el subproceso
STARTUP_TIMEOUT_S = 20.0
GRACEFUL = os.name == "posix"  # SIGTERM = parada ordenada con línea final y resumen

LABELS_STATION = ["DESPLAZAMIENTO", "OBSTÁCULO", "INSPECCIÓN", "BAHÍA LIMPIA"]
REPORT = {"observacion": "Bahía sin residuos", "riesgo": "bajo", "recomendacion": "Ninguna"}

# Robot recto hacia una caja a 70 cm; para a ~25 cm de ella y la estación se da por alcanzada en 1 s.
STATION_ARGS = ["--duracion-s", "20", "--estacion-por-obstaculo", "1", "--sim-acelerar", "10",
                "--sim-caja-cm", "70"]
# Camino largo y libre (pared lejana) a ~7,5 cm/s: el robot sigue en marcha durante segundos.
LONG_RUN_ARGS = ["--duracion-s", "30", "--sim-caja-cm", "0", "--sim-pared-cm", "350"]


def free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


class PanelClient:
    """Cliente HTTP del panel con latidos en un hilo y registro de lo observado."""

    def __init__(self, port: int, token: str = TOKEN) -> None:
        self.port, self.token = port, token
        self.labels: list[str] = []  # etiquetas de fase distintas, en orden
        self.api_states: list[str] = []
        self.last_heartbeat_done: float | None = None
        self._beating = threading.Event()
        self._closed = threading.Event()
        self._thread = threading.Thread(target=self._beat_loop, daemon=True)

    def request(self, method: str, path: str, *, token: str | None = "", body: bytes | None = None,
                headers: dict | None = None) -> tuple[int, dict]:
        token = self.token if token == "" else token
        sent = dict(headers or {})
        if token is not None:
            sent["X-Panel-Token"] = token
        if method == "POST":
            sent.setdefault("Content-Length", str(len(body or b"")))
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=3)
        try:
            conn.request(method, path, body=body, headers=sent)
            response = conn.getresponse()
            raw = response.read()
            return response.status, (json.loads(raw) if raw else {})
        finally:
            conn.close()

    def state(self) -> dict:
        status, data = self.request("GET", "/api/estado")
        if status != 200:
            raise OSError(f"/api/estado devolvió {status}")
        label = data.get("phase_label")
        if label and (not self.labels or self.labels[-1] != label):
            self.labels.append(label)
        api = data.get("api_state")
        if api and (not self.api_states or self.api_states[-1] != api):
            self.api_states.append(api)
        return data

    def post_start(self, intent: str) -> tuple[int, dict]:
        return self.request("POST", "/api/inicio", body=json.dumps({"id": intent}).encode(),
                            headers={"Content-Type": "application/json"})

    def stop_request(self, token: str | None = "") -> tuple[int, dict]:
        return self.request("POST", "/api/parada", token=token, body=b"")

    def _beat_loop(self) -> None:
        while not self._closed.is_set():
            if self._beating.is_set():
                try:
                    status, _ = self.request("POST", "/api/latido", body=b"")
                    if status == 200:
                        self.last_heartbeat_done = time.monotonic()
                except OSError:
                    pass
            self._closed.wait(HEARTBEAT_S)

    def start_heartbeats(self) -> None:
        if not self._thread.is_alive():
            self._thread.start()
        self._beating.set()

    def stop_heartbeats(self) -> None:
        self._beating.clear()

    def close(self) -> None:
        self._closed.set()
        self._beating.clear()
        if self._thread.is_alive():
            self._thread.join(timeout=5)


class FakeApiServer:
    """Servidor local compatible con OpenAI; ``fail_first`` respuestas 503 antes de contestar bien."""

    def __init__(self, fail_first: int = 0) -> None:
        outer = self
        self.fail_first = fail_first
        self.requests: list[dict] = []
        self._lock = threading.Lock()

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                raw = self.rfile.read(int(self.headers.get("Content-Length", 0)))
                with outer._lock:
                    outer.requests.append({"path": self.path, "auth": self.headers.get("Authorization"),
                                           "size": len(raw)})
                    failing = len(outer.requests) <= outer.fail_first
                if failing:
                    payload, status = {"error": "servicio no disponible"}, 503
                else:
                    payload, status = {"choices": [{"message": {"content": json.dumps(REPORT)}}]}, 200
                data = json.dumps(payload).encode()
                try:
                    self.send_response(status)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                except OSError:
                    pass

        self._httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self._httpd.daemon_threads = True
        self.url = f"http://127.0.0.1:{self._httpd.server_address[1]}/v1"
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()
        self._thread.join(timeout=5)


@unittest.skipIf(os.environ.get("E2E_SKIP") == "1", "E2E_SKIP=1")
class MisionE2ETests(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory(prefix="e2e-mision-")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.proc: subprocess.Popen | None = None
        self.client: PanelClient | None = None
        self.addCleanup(self._cleanup)  # se ejecuta antes que tmp.cleanup (LIFO)
        self._watchdog: threading.Timer | None = None

    # ---- ciclo de vida del subproceso ------------------------------------
    def launch(self, extra: list[str], env_extra: dict | None = None) -> PanelClient:
        port = free_port()
        env = {k: v for k, v in os.environ.items() if not k.startswith("UAX_")}
        env.update({"UAX_PANEL_TOKEN": TOKEN, "PYTHONPATH": str(ROOT / "src"), "PYTHONUNBUFFERED": "1"})
        env.update(env_extra or {})
        self.paths = {name: self.tmp / name for name in ("run", "telemetria", "fotos")}
        self.paths["incidencias"] = self.tmp / "incidencias.jsonl"
        self.paths["registro_api"] = self.tmp / "informes_api.jsonl"
        command = [sys.executable, "-B", "-m", "robotica.mission_cli", "--simulado",
                   "--panel-host", "127.0.0.1", "--panel-puerto", str(port), "--sin-parada-teclado",
                   "--run-dir", str(self.paths["run"]), "--telemetria-dir", str(self.paths["telemetria"]),
                   "--fotos-dir", str(self.paths["fotos"]), "--incidencias", str(self.paths["incidencias"]),
                   "--registro-api", str(self.paths["registro_api"]), *extra]
        self.out_path, self.err_path = self.tmp / "stdout.txt", self.tmp / "stderr.txt"
        self._out, self._err = self.out_path.open("wb"), self.err_path.open("wb")
        self.proc = subprocess.Popen(command, cwd=self.tmp, env=env, stdin=subprocess.DEVNULL,
                                     stdout=self._out, stderr=self._err)
        self._watchdog = threading.Timer(CASE_TIMEOUT_S, self._kill)
        self._watchdog.daemon = True
        self._watchdog.start()
        self.client = PanelClient(port)
        self.wait_for(lambda s: True, "el panel responda", STARTUP_TIMEOUT_S)
        return self.client

    def _kill(self) -> None:
        proc = self.proc
        if proc is not None and proc.poll() is None:
            proc.kill()

    def _cleanup(self) -> None:
        if self._watchdog is not None:
            self._watchdog.cancel()
        if self.client is not None:
            self.client.close()
        self.finish()

    def finish(self, grace_s: float = 15.0) -> int | None:
        """terminate (SIGTERM: parada ordenada en POSIX) y, si no sale a tiempo, kill."""
        proc = self.proc
        if proc is None:
            return None
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=grace_s)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=10)
        for handle in (self._out, self._err):
            if not handle.closed:
                handle.close()
        self.proc = None
        return proc.returncode

    def output(self) -> tuple[str, str]:
        return (self.out_path.read_text(encoding="utf-8", errors="replace"),
                self.err_path.read_text(encoding="utf-8", errors="replace"))

    # ---- esperas por condición --------------------------------------------
    def wait_for(self, predicate, what: str, timeout: float = 15.0, poll_s: float = 0.04) -> dict:
        deadline = time.monotonic() + timeout
        last: dict = {}
        while time.monotonic() < deadline:
            if self.proc is not None and self.proc.poll() is not None:
                self.fail(f"el proceso terminó (código {self.proc.returncode}) esperando {what}\n"
                          + self._diagnostic(last))
            try:
                last = self.client.state()
            except (OSError, http.client.HTTPException, ValueError):
                time.sleep(poll_s)
                continue
            if predicate(last):
                return last
            time.sleep(poll_s)
        self.fail(f"tiempo agotado esperando {what}\n" + self._diagnostic(last))

    def _diagnostic(self, last: dict) -> str:
        keys = ("mission_phase", "phase_label", "stop_source", "stop_reason", "final_state", "api_state",
                "last_event", "panel_heartbeat_age_s")
        try:
            out, err = self.output()
        except OSError:
            out = err = ""
        return (f"último estado: { {k: last.get(k) for k in keys} }\nstderr (cola):\n{err[-1500:]}\n"
                f"stdout (cola):\n{out[-500:]}")

    def start_mission(self, client: PanelClient, intent: str = "e2e-inicio-1") -> None:
        client.start_heartbeats()
        self.wait_for(lambda s: s.get("panel_heartbeat_age_s") is not None, "el primer latido")
        status, reply = client.post_start(intent)
        self.assertEqual((status, reply.get("accepted")), (200, True), reply)
        self.wait_for(lambda s: s.get("last_event") != "NOT_STARTED" and s.get("elapsed_s") is not None,
                      "que la misión arranque")

    def final_line(self) -> dict:
        out, _ = self.output()
        lines = [line for line in out.splitlines() if line.strip().startswith("{")]
        self.assertTrue(lines, "no hay línea JSON final en stdout")
        return json.loads(lines[-1])

    # ---- casos ---------------------------------------------------------------
    def test_a_estacion_por_obstaculo_con_ia_ok(self) -> None:
        client = self.launch([*STATION_ARGS, "--sim-ia", "ok"])
        started = time.monotonic()
        client.start_heartbeats()
        self.wait_for(lambda s: s.get("panel_heartbeat_age_s") is not None, "el primer latido")
        status, reply = client.post_start("e2e-a-1")
        self.assertEqual((status, reply.get("accepted"), reply.get("reason")), (200, True, "START_QUEUED"))

        final = self.wait_for(lambda s: s.get("final_state") == "BAHIA_LIMPIA", "BAHIA_LIMPIA", 30)
        self.assertEqual(final["local_decision"], "OK")
        self.assertGreater(final["local_latency_ms"], 0)
        self.assertEqual(final["local_photos"], 3)
        self.assertEqual(final["phase_label"], "BAHÍA LIMPIA")
        self.assertEqual(final["mission_phase"], "SAFE_STOPPED")
        # Fases en orden (puede haber otras intercaladas, pero estas cuatro y en este orden).
        seen = iter(client.labels)
        self.assertTrue(all(label in seen for label in LABELS_STATION), f"fases vistas: {client.labels}")
        events = [item["event"] for item in final["events"]]
        for expected in ("START_ACCEPTED:e2e-a-1", "OBSTACLE_HOLD", "INSPECTING", "FINAL_STATE:BAHIA_LIMPIA"):
            self.assertIn(expected, events)
        self.assertLess(time.monotonic() - started, 30)

        # Telemetría: se escribe a >= 2 Hz y jamás contiene el token.
        time.sleep(0.6)  # deja al registrador añadir la muestra final tras la ronda
        self.finish()
        files = sorted(self.paths["telemetria"].glob("mision_*_r1.jsonl"))
        self.assertEqual(len(files), 1, list(self.paths["telemetria"].glob("*")))
        text = files[0].read_text(encoding="utf-8")
        self.assertNotIn(TOKEN, text)
        records = [json.loads(line) for line in text.splitlines() if line.strip()]
        samples = [r for r in records if "resumen" not in r]
        self.assertGreater(len(samples), 8)
        stamps = [datetime.fromisoformat(r["logged_at"]).timestamp() for r in samples]
        self.assertLess(max(b - a for a, b in zip(stamps, stamps[1:])) * 1000.0, 1000.0)
        self.assertTrue({"DESPLAZAMIENTO", "INSPECCIÓN"} <= {r.get("phase_label") for r in samples})
        if GRACEFUL:
            summary = records[-1].get("resumen")
            self.assertIsNotNone(summary, "falta el resumen final de la telemetría")
            self.assertLess(summary["intervalo_max_ms"], 1000.0)
            self.assertEqual(summary["ronda"], 1)
            line = self.final_line()
            self.assertEqual((line["tool"], line["outcome"]), ("mission", "ROUTE_COMPLETED"))
            self.assertEqual(line["final"]["final_state"], "BAHIA_LIMPIA")
        out, err = self.output()
        self.assertNotIn(TOKEN, out + err)

    def test_a2_patrulla_tres_bahias_y_vuelta_a_la_salida(self) -> None:
        client = self.launch(["--modo", "linea", "--duracion-s", "30", "--sim-ia", "alterna",
                              "--sim-acelerar", "2", "--sim-caja-cm", "0", "--servo-verificado",
                              "--patrulla", "3", "--patrulla-volver", "--patrulla-pausa-s", "1"])
        self.start_mission(client, "e2e-patrulla-1")
        final = self.wait_for(lambda s: (s.get("patrulla") or {}).get("estado") in ("COMPLETA", "INTERRUMPIDA"),
                              "fin de la patrulla", 40)
        patrol = final["patrulla"]
        self.assertEqual(patrol["estado"], "COMPLETA", self._diagnostic(final) + str(final.get("events", [])[-12:]))
        self.assertEqual([b["id"] for b in patrol["bahias"]], ["BAHIA-1", "BAHIA-2", "BAHIA-3"])
        self.assertEqual([b["decision"] for b in patrol["bahias"]], ["OK", "INCIDENCIA", "OK"])
        self.assertTrue(patrol["salida_alcanzada"])
        self.assertEqual(patrol["incidencias"], 1)
        self.wait_for(lambda s: s.get("final_state") == "INCIDENCIA_ABIERTA", "INCIDENCIA_ABIERTA", 10)

    def test_a3_hueco_delante_con_precipicio_parar_deja_safe_stopped(self) -> None:
        client = self.launch(["--modo", "linea", "--duracion-s", "30", "--sim-acelerar", "2", "--sim-caja-cm", "0",
                              "--servo-verificado", "--sim-hueco-cm", "40", "--precipicio-grises", "parar"])
        self.start_mission(client, "e2e-hueco-1")
        final = self.wait_for(lambda s: s.get("stop_reason") == "CLIFF_DETECTED", "CLIFF_DETECTED", 30)
        self.assertEqual((final["mission_phase"], final["stop_source"]), ("SAFE_STOPPED", "MISSION"))
        self.assertEqual(final["vigilancia"]["precipicio"], "STOP")
        self.assertNotEqual(final.get("final_state"), "BAHIA_LIMPIA")  # no llegó a la bahía ni inspeccionó

    def test_a4_patrulla_con_residuo_en_ruta_lo_registra_y_completa(self) -> None:
        client = self.launch(["--modo", "linea", "--duracion-s", "30", "--sim-acelerar", "2", "--sim-caja-cm", "0",
                              "--servo-verificado", "--patrulla", "2", "--patrulla-pausa-s", "1",
                              "--vigilancia-camara", "observar", "--sim-residuo-ruta-cm", "20"])
        self.start_mission(client, "e2e-residuo-ruta-1")
        final = self.wait_for(lambda s: (s.get("patrulla") or {}).get("estado") in ("COMPLETA", "INTERRUMPIDA"),
                              "fin de la patrulla", 40)
        self.assertEqual(final["patrulla"]["estado"], "COMPLETA", self._diagnostic(final))
        block = final["vigilancia"]
        self.assertEqual(block["modo"], "observar")
        self.assertEqual([r["categoria"] for r in block["residuos_en_ruta"]], ["plastico"])
        self.assertEqual(block["residuos_en_ruta"][0]["tramo"], "BAHIA-1")
        lines = [json.loads(line) for line in
                 self.paths["incidencias"].read_text(encoding="utf-8").splitlines() if line.strip()]
        en_ruta = [line for line in lines if line.get("reason") == "RESIDUE_EN_RUTA"]
        self.assertEqual(len(en_ruta), 1, lines)
        self.assertTrue(en_ruta[0]["station_id"].startswith("EN_RUTA:BAHIA-1"))

    def test_a4b_vigilancia_exigir_espera_la_primera_imagen_y_completa_la_patrulla(self) -> None:
        client = self.launch(["--modo", "linea", "--duracion-s", "30", "--sim-acelerar", "2", "--sim-caja-cm", "0",
                              "--servo-verificado", "--patrulla", "2", "--patrulla-pausa-s", "1",
                              "--vigilancia-camara", "exigir", "--vigilancia-arranque-s", "10"])
        self.start_mission(client, "e2e-exigir-1")
        final = self.wait_for(lambda s: (s.get("patrulla") or {}).get("estado") in ("COMPLETA", "INTERRUMPIDA"),
                              "fin de la patrulla", 40)
        self.assertEqual(final["patrulla"]["estado"], "COMPLETA", self._diagnostic(final))
        self.assertEqual(final["vigilancia"]["modo"], "exigir")
        self.assertNotEqual(final.get("stop_reason"), "FLOOR_WATCH_LOST")

    def test_a5_patrulla_con_odometria_bahia_2_mas_lejos_que_bahia_1(self) -> None:
        client = self.launch(["--modo", "linea", "--duracion-s", "30", "--sim-acelerar", "2", "--sim-caja-cm", "0",
                              "--servo-verificado", "--patrulla", "2", "--patrulla-pausa-s", "1", "--odometria"])
        self.start_mission(client, "e2e-odometria-1")
        final = self.wait_for(lambda s: (s.get("patrulla") or {}).get("estado") in ("COMPLETA", "INTERRUMPIDA"),
                              "fin de la patrulla", 40)
        self.assertEqual(final["patrulla"]["estado"], "COMPLETA", self._diagnostic(final))
        first, second = final["patrulla"]["bahias"]
        self.assertGreater(first["distancia_cm"], 10.0)
        self.assertGreater(second["distancia_cm"], first["distancia_cm"] + 10.0)
        self.assertEqual(final["odometria"]["fuente"], "estimada")
        self.assertGreaterEqual(final["odometria"]["distancia_cm"], second["distancia_cm"])

    def test_b_ia_incidencia_y_revisada(self) -> None:
        client = self.launch([*STATION_ARGS, "--sim-ia", "incidencia"])
        self.start_mission(client, "e2e-b-1")
        opened = self.wait_for(lambda s: s.get("final_state") == "INCIDENCIA_ABIERTA",
                               "INCIDENCIA_ABIERTA", 30)
        self.assertEqual(opened["local_decision"], "INCIDENCIA")
        self.assertTrue(opened["incident_logged"])
        self.assertTrue(opened["waiting_incident_ack"])
        deadline = time.monotonic() + 5
        status, reply = client.request("POST", "/api/revisada", body=b"")
        while status != 200 and time.monotonic() < deadline:
            time.sleep(0.1)
            status, reply = client.request("POST", "/api/revisada", body=b"")
        self.assertEqual((status, reply.get("accepted")), (200, True), reply)
        reviewed = self.wait_for(lambda s: s.get("final_state") == "INCIDENCIA_REVISADA",
                                 "INCIDENCIA_REVISADA", 10)
        self.assertFalse(reviewed["waiting_incident_ack"])
        self.assertIsNotNone(reviewed["incident_ack_at"])
        lines = [json.loads(line) for line in
                 self.paths["incidencias"].read_text(encoding="utf-8").splitlines() if line.strip()]
        self.assertEqual(len(lines), 1, lines)
        self.assertEqual(lines[0].get("station_id"), "BAHIA-1")
        # El panel también la lista (la caché de incidencias dura ~2 s).
        listed = self.wait_for_incident_listed(client)
        self.assertEqual(listed[0]["estacion"], "BAHIA-1")

    def test_b2_oscuridad_avisa_antes_e_incidencia_imagen_oscura(self) -> None:
        client = self.launch([*STATION_ARGS, "--sim-ia", "oscura"])
        warned = self.wait_for(lambda s: bool(s.get("light_warning")), "el aviso de poca luz", 10)
        self.assertIn("POCA LUZ", warned["light_warning"])
        self.assertIsNone(warned.get("final_state"))  # el aviso llega antes de inspeccionar
        self.start_mission(client, "e2e-b2-1")
        opened = self.wait_for(lambda s: s.get("final_state") == "INCIDENCIA_ABIERTA",
                               "INCIDENCIA_ABIERTA", 30)
        self.assertEqual((opened["local_decision"], opened["local_reason"]), ("INCIDENCIA", "IMAGEN_OSCURA"))
        lines = [json.loads(line) for line in
                 self.paths["incidencias"].read_text(encoding="utf-8").splitlines() if line.strip()]
        self.assertEqual([line.get("reason") for line in lines], ["IMAGEN_OSCURA"])

    def test_b3_rampa_confirmada_desde_el_panel(self) -> None:
        client = self.launch(["--duracion-s", "20", "--sim-caja-cm", "0", "--sim-pared-cm", "300",
                              "--sim-rampa-cm", "60", "--sim-acelerar", "4", "--rampa", "--rampa-max-s", "2"])
        self.start_mission(client, "e2e-b3-1")
        offered = self.wait_for(lambda s: s.get("ramp_offered") is True, "la oferta de rampa", 20)
        self.assertEqual(offered["phase_label"], "OBSTÁCULO")
        self.assertEqual((offered["ramp_speed"], offered["ramp_max_s"]), (0.4, 2.0))
        status, reply = client.request("POST", "/api/rampa", body=b"")
        self.assertEqual((status, reply.get("accepted")), (200, True), reply)
        self.wait_for(lambda s: s.get("motion_state") == "RAMP", "la subida", 5)
        climbed = self.wait_for(lambda s: s.get("motion_state") == "CRUISE"
                                and (s.get("distance_cm") or 0) > 100, "seguir tras la rampa", 10)
        events = [item["event"] for item in climbed["events"]]
        self.assertIn("RAMP_ACCEPTED", events)
        self.assertFalse(climbed["ramp_offered"])

    def test_b4_mapa_residuo_con_posicion(self) -> None:
        client = self.launch([*STATION_ARGS, "--sim-ia", "incidencia"])
        self.start_mission(client, "e2e-b4-1")
        opened = self.wait_for(lambda s: s.get("final_state") == "INCIDENCIA_ABIERTA", "INCIDENCIA_ABIERTA", 30)
        pose = opened["pose"]
        self.assertEqual(pose["source"], "simulacion")
        # Parado delante de la caja (a 70 cm): con la simulación acelerada, una máquina lenta
        # frena unos cm más tarde, así que solo se exige que esté en marcha y antes de la caja.
        self.assertGreater(pose["x_cm"], 20)
        self.assertLess(pose["x_cm"], 70)
        status, data = client.request("GET", "/api/mapa/incidencias")
        self.assertEqual(status, 200)
        item = data["incidencias"][0]
        self.assertEqual(item["posicion"]["fuente"], "simulacion")
        self.assertAlmostEqual(item["posicion"]["x_cm"], pose["x_cm"], delta=2)
        status, track = client.request("GET", "/api/mapa")
        self.assertEqual(track["pista"]["bahias"][0]["id"], "BAHIA-1")
        status, closed = client.request("POST", "/api/mapa/estado",
                                        body=json.dumps({"id": item["id"], "estado": "retirada"}).encode(),
                                        headers={"Content-Type": "application/json"})
        self.assertEqual((status, closed.get("reason")), (200, "RETIRADA"))

    def wait_for_incident_listed(self, client: PanelClient) -> list:
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            status, data = client.request("GET", "/api/incidencias")
            if status == 200 and data.get("incidencias"):
                return data["incidencias"]
            time.sleep(0.2)
        self.fail("/api/incidencias no listó la incidencia")

    def test_c_parada_durante_el_desplazamiento(self) -> None:
        client = self.launch(LONG_RUN_ARGS)
        self.start_mission(client, "e2e-c-1")
        moving = self.wait_for(lambda s: s.get("phase_label") == "DESPLAZAMIENTO"
                               and s.get("distance_cm") is not None, "desplazamiento con distancia")
        first = moving["distance_cm"]
        self.wait_for(lambda s: s.get("distance_cm") is not None and s["distance_cm"] <= first - 3.0,
                      "que la distancia al frente disminuya (el robot avanza)")
        status, reply = client.stop_request()
        self.assertEqual((status, reply.get("accepted"), reply.get("reason")), (200, True, "STOP_LATCHED"))
        stopped = self.wait_for(lambda s: s.get("stop_applied_ms") is not None, "stop_applied_ms")
        self.assertTrue(stopped["stop_latched"])
        self.assertEqual(stopped["stop_source"], "PANEL")
        self.assertEqual(stopped["mission_phase"], "SAFE_STOPPED")
        self.assertEqual(stopped["speed"], 0.0)
        self.assertLess(stopped["stop_applied_ms"], 1000.0)
        # Tras la parada el robot simulado no avanza: la última distancia no cambia.
        readings = set()
        observed_at = set()
        for _ in range(10):
            state = client.state()
            if state.get("distance_cm") is not None:
                readings.add(state["distance_cm"])
                observed_at.add(state["distance_observed_at"])
            self.assertEqual(state["speed"], 0.0)
            time.sleep(0.06)
        self.assertLessEqual(len(readings), 1, readings)
        self.assertLessEqual(len(observed_at), 1, observed_at)
        self.assertIsNone(client.state().get("final_state"))  # parada: no hubo inspección

    def test_d_perdida_de_enlace(self) -> None:
        client = self.launch(LONG_RUN_ARGS)
        self.start_mission(client, "e2e-d-1")
        self.wait_for(lambda s: s.get("phase_label") == "DESPLAZAMIENTO", "desplazamiento")
        client.stop_heartbeats()
        time.sleep(HEARTBEAT_S * 1.5)  # deja terminar un latido en vuelo antes de medir
        last_beat = client.last_heartbeat_done
        self.assertIsNotNone(last_beat)
        stopped = self.wait_for(lambda s: s.get("stop_latched"), "la parada por pérdida de enlace", 5)
        elapsed = time.monotonic() - last_beat
        print(f"\n[e2e] pérdida de enlace -> parada visible en /api/estado: {elapsed:.2f} s", file=sys.stderr)
        self.assertLessEqual(elapsed, 2.0)
        self.assertEqual(stopped["stop_source"], "LINK_LOST")
        self.assertIsNotNone(stopped["link_lost_age_s"])
        self.assertGreaterEqual(stopped["link_lost_age_s"], 0.45)  # latido caduca a 0,5 s (10-dic)
        self.assertLessEqual(stopped["link_lost_age_s"], 2.0)
        done = self.wait_for(lambda s: s.get("stop_applied_ms") is not None, "stop_applied_ms")
        self.assertEqual(done["mission_phase"], "SAFE_STOPPED")
        self.assertEqual(done["speed"], 0.0)

    def test_e1_api_externa_disponible(self) -> None:
        server = FakeApiServer()
        server.start()
        self.addCleanup(server.close)
        client = self.launch([*STATION_ARGS, "--api-externa"], self.api_env(server))
        self.start_mission(client, "e2e-e1-1")
        final = self.wait_for(lambda s: s.get("api_state") == "AVAILABLE", "api_state AVAILABLE", 30)
        self.assertEqual(final["final_state"], "BAHIA_LIMPIA")
        self.assertIsNotNone(final["api_report"]["latency_ms"])
        self.assertEqual(final["api_report"]["riesgo"], "bajo")
        # Una llamada por foto (3 por defecto), cada una con su foto.
        self.assertEqual(final["local_photos"], 3)
        self.assertEqual(len(server.requests), 3)
        for request in server.requests:
            self.assertEqual(request["auth"], f"Bearer {API_KEY}")
            self.assertGreater(request["size"], 1000)  # lleva la foto
        self.assertEqual([(r["photo_index"], r["state"], r["report"]["riesgo"]) for r in final["api_reports"]],
                         [(0, "AVAILABLE", "bajo"), (1, "AVAILABLE", "bajo"), (2, "AVAILABLE", "bajo")])
        mission_id = final["mission_id"]
        self.assertRegex(mission_id, r"^\d{8}-\d{6}$")
        self.assertNotIn(API_KEY, json.dumps(final))
        self.finish()
        out, err = self.output()
        self.assertNotIn(API_KEY, out + err)
        for path in self.paths["telemetria"].glob("*.jsonl"):
            self.assertNotIn(API_KEY, path.read_text(encoding="utf-8"))
        # El mission_id es el mismo stamp que los archivos de telemetría.
        self.assertTrue(list(self.paths["telemetria"].glob(f"mision_{mission_id}_r1.jsonl")))
        self.assertTrue(self.paths["registro_api"].exists())
        text = self.paths["registro_api"].read_text(encoding="utf-8")
        self.assertNotIn(API_KEY, text)
        lines = [json.loads(line) for line in text.splitlines() if line.strip()]
        self.assertEqual([(e["mission_id"], e["round"], e["photo_index"], e["attempt"]) for e in lines],
                         [(mission_id, 1, 0, 1), (mission_id, 1, 1, 1), (mission_id, 1, 2, 1)])
        for entry in lines:
            self.assertTrue(entry["photo_name"].endswith(".jpg"))
            self.assertNotIn("/", entry["photo_name"])
            self.assertNotIn("\\", entry["photo_name"])
            self.assertEqual(json.loads(entry["response_text"]), REPORT)
            self.assertTrue(entry["sent_at"])
        self.assertNotIn(self.tmp.name, text)  # ninguna ruta completa (el temporal es único)

    def test_e2_api_externa_reintenta_tras_503(self) -> None:
        server = FakeApiServer(fail_first=1)
        server.start()
        self.addCleanup(server.close)
        client = self.launch([*STATION_ARGS, "--api-externa", "--api-reintento-s", "5"], self.api_env(server))
        self.start_mission(client, "e2e-e2-1")
        retrying = self.wait_for(lambda s: s.get("api_state") == "RETRYING", "api_state RETRYING", 30)
        self.assertEqual(retrying["api_attempts"], 1)
        self.assertEqual(retrying["final_state"], "BAHIA_LIMPIA")  # la decisión local no depende de la API
        self.assertIn("HTTP_503", retrying["api_report"]["reason"])
        final = self.wait_for(lambda s: s.get("api_state") == "AVAILABLE", "api_state AVAILABLE", 20)
        # Foto 0: 503 y reintento; fotos 1 y 2: a la primera. api_attempts suma los intentos.
        self.assertEqual([r["attempts"] for r in final["api_reports"]], [2, 1, 1])
        self.assertEqual(final["api_attempts"], 4)
        self.assertEqual(client.api_states[-1], "AVAILABLE")
        self.assertIn("RETRYING", client.api_states)
        self.assertEqual(len(server.requests), 4)
        self.finish()
        lines = [json.loads(line) for line in
                 self.paths["registro_api"].read_text(encoding="utf-8").splitlines() if line.strip()]
        self.assertEqual([(e["photo_index"], e["attempt"], e["reason"]) for e in lines],
                         [(0, 1, "HTTP_503"), (0, 2, "OK"), (1, 1, "OK"), (2, 1, "OK")])

    def api_env(self, server: FakeApiServer) -> dict:
        return {"UAX_API_PROVIDER": "openai", "UAX_API_URL": server.url, "UAX_API_MODEL": "modelo-e2e",
                "UAX_API_KEY": API_KEY, "UAX_API_TIMEOUT_S": "10"}

    def test_f_parada_sin_token_sigue_funcionando(self) -> None:
        client = self.launch(LONG_RUN_ARGS)
        self.start_mission(client, "e2e-f-1")
        self.wait_for(lambda s: s.get("phase_label") == "DESPLAZAMIENTO", "desplazamiento")
        # Sin cabecera y con un token erróneo: la parada se aplica igualmente.
        status, reply = client.stop_request(token=None)
        self.assertEqual(status, 200)
        self.assertEqual(reply.get("reason"), "STOP_LATCHED_INVALID_TOKEN")
        stopped = self.wait_for(lambda s: s.get("stop_applied_ms") is not None, "la parada sin token")
        self.assertEqual(stopped["stop_source"], "PANEL")
        self.assertEqual(stopped["speed"], 0.0)
        self.assertEqual(stopped["mission_phase"], "SAFE_STOPPED")
        # Las demás rutas siguen exigiendo el token.
        self.assertEqual(client.request("GET", "/api/estado", token=None)[0], 403)
        self.assertEqual(client.request("POST", "/api/inicio", token="otro-token",
                                        body=b"{}", headers={"Content-Type": "application/json"})[0], 403)


if __name__ == "__main__":
    unittest.main()
