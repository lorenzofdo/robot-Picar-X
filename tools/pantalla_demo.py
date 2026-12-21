"""Pantalla local de solo lectura para mostrar la sesión del reto.

Autenticación: cabecera `Authorization: Bearer <token>` (preferida). El
parámetro `?token=` sigue aceptado por compatibilidad (el navegador no puede
poner cabeceras al abrir la página), pero queda en historial/logs.
Rutas: `/` (página) y `/api/estado` (datos); cualquier otra da 404.
"""
from __future__ import annotations

import argparse
import hmac
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit


MAX_INCIDENTS = 200
MAX_TAIL_BYTES = 256 * 1024  # tope de lectura por archivo jsonl
CSP = "default-src 'self'; base-uri 'none'; frame-ancestors 'none'; form-action 'none'; style-src 'self' 'unsafe-inline'"
PAGE = """<!doctype html><meta charset=utf-8><title>Demo H4</title><style>body{font:20px sans-serif;margin:2rem}pre{white-space:pre-wrap}</style><h1>Demo H4</h1><pre id=estado>Cargando…</pre><script>fetch('/api/estado'+location.search).then(r=>r.json()).then(x=>document.querySelector('#estado').textContent=JSON.stringify(x,null,2));</script>"""


def _read(path: Path) -> dict:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, json.JSONDecodeError): return {}


def _tail_lines(path: Path, *, max_bytes: int = MAX_TAIL_BYTES) -> list[str]:
    """Últimas líneas completas del archivo, leyendo como mucho max_bytes del final."""
    try:
        with path.open("rb") as handle:
            size = handle.seek(0, 2)
            start = max(0, size - max_bytes)
            handle.seek(start)
            raw = handle.read()
    except OSError:
        return []
    lines = raw.decode("utf-8", errors="replace").splitlines()
    if start > 0 and lines:
        lines = lines[1:]  # la primera puede estar cortada
    return [line for line in lines if line.strip()]


def _payload(data: Path) -> dict:
    state, map_data = _read(data / "robot_estado.json"), _read(data / "robot_mapa.json")
    incidents: list[dict] = []
    for name in ("incidencias.jsonl", "incidencias_app.jsonl"):
        for line in _tail_lines(data / name):
            incidents += _read_line(line)
    recent = incidents[-MAX_INCIDENTS:]
    return {"state": state, "map": map_data, "incidents": [_incident_public(item) for item in recent], "photos_enabled": False}


def _read_line(line: str) -> list[dict]:
    try:
        item = json.loads(line)
    except json.JSONDecodeError:
        return []
    return [item] if isinstance(item, dict) else []


def _incident_public(item: dict) -> dict:
    allowed = ("incident_id", "status", "category", "zone", "assignees", "created_at", "updated_at")
    return {key: item[key] for key in allowed if key in item}


def _token_ok(handler: BaseHTTPRequestHandler, token: str) -> bool:
    """Cabecera `Authorization: Bearer <token>` (preferida); `?token=` por compatibilidad."""
    header = handler.headers.get("Authorization", "")
    if header.startswith("Bearer "):
        return hmac.compare_digest(header[len("Bearer "):], token)
    query = parse_qs(urlsplit(handler.path).query)
    return hmac.compare_digest(query.get("token", [""])[0], token)


def make_server(data: Path, *, token: str, port: int = 8093) -> ThreadingHTTPServer:
    if not token or port in {8090, 8091}:
        raise ValueError("token o puerto no válido")

    class Handler(BaseHTTPRequestHandler):
        def _send(self, status: int, body: bytes = b"", content_type: str = "text/plain") -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Security-Policy", CSP)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if not _token_ok(self, token):
                self._send(401)
                return
            route = urlsplit(self.path).path
            if route == "/":
                self._send(200, PAGE.encode(), "text/html; charset=utf-8")
            elif route == "/api/estado":
                self._send(200, json.dumps(_payload(data), ensure_ascii=False).encode(), "application/json")
            else:
                self._send(404)

        def log_message(self, *_: object) -> None:
            pass

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--datos", type=Path, default=Path("datos")); parser.add_argument("--token", required=True); parser.add_argument("--puerto", type=int, default=8093)
    args = parser.parse_args(); server = make_server(args.datos, token=args.token, port=args.puerto)
    print(f"Pantalla demo local en 127.0.0.1:{server.server_port}")
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally: server.server_close()
    return 0


if __name__ == "__main__": raise SystemExit(main())
