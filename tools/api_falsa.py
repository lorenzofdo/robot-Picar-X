"""Servidor HTTP local para probar ``robotica.external_client`` sin proveedor externo.

No lee variables de entorno, no guarda imágenes ni credenciales y usa solo la
biblioteca estándar.  Las respuestas no representan una clasificación real.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import random
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any


MODES = ("siempre-residuo", "nunca", "aleatorio", "lento", "error500", "json-roto", "timeout")


def _report(mode: str, randomizer: random.Random) -> dict[str, object]:
    """Devuelve exclusivamente el contrato experimental H4; no usa la imagen."""
    residue = mode == "siempre-residuo" or (mode == "aleatorio" and randomizer.choice((False, True)))
    if residue:
        return {"es_residuo": True, "categoria": "residuo_prueba", "suelo_seguro": True,
                "motivo": "respuesta sintética de prueba", "confianza": 0.8}
    return {"es_residuo": False, "categoria": None, "suelo_seguro": True,
            "motivo": "respuesta sintética de prueba", "confianza": 0.8}


class _ApiHttpServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address: tuple[str, int], owner: "FakeApiServer"):
        self.owner = owner
        super().__init__(address, _handler_class())


def _handler_class():
    class Handler(BaseHTTPRequestHandler):
        server: _ApiHttpServer

        def log_message(self, _format: str, *_args: object) -> None:
            """Evita que las solicitudes de prueba contaminen la consola."""

        def do_POST(self) -> None:  # noqa: N802 - nombre requerido por BaseHTTPRequestHandler
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length)
            self.server.owner._record_request("POST", self.path, body)
            self.server.owner._reply(self, self.path)

        def do_GET(self) -> None:  # noqa: N802 - permite comprobar ``/models`` manualmente
            self.server.owner._record_request("GET", self.path, b"")
            if self.path.rstrip("/").endswith("/models"):
                self.server.owner._send_json(self, 200, {"data": [{"id": "api-falsa-model"}]})
            else:
                self.server.owner._send_json(self, 404, {"error": "ruta no soportada"})

    return Handler


class FakeApiServer:
    """Servidor en un hilo para pruebas y demostraciones locales.

    ``port=0`` solicita al sistema un puerto libre. ``requests`` conserva solo
    método, ruta, tamaño y SHA-256 del cuerpo recibido; nunca el cuerpo ni una
    imagen codificada. Si se indica ``log_path``, escribe los mismos metadatos
    como JSONL, sin crear directorios ni rutas por defecto.
    """

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 0,
        *,
        mode: str = "siempre-residuo",
        seed: int | None = None,
        delay_s: float = 1.0,
        timeout_delay_s: float = 15.0,
        log_path: str | Path | None = None,
    ) -> None:
        if mode not in MODES:
            raise ValueError(f"modo no válido: {mode}")
        if port < 0 or port > 65535:
            raise ValueError("port debe estar entre 0 y 65535")
        self.host = host
        self.mode = mode
        self.delay_s = delay_s
        self.timeout_delay_s = timeout_delay_s
        self.log_path = Path(log_path) if log_path is not None else None
        self.requests: list[dict[str, object]] = []
        self._lock = threading.Lock()
        self._random = random.Random(seed)
        self._server = _ApiHttpServer((host, port), self)
        self.port = self._server.server_address[1]
        self._thread: threading.Thread | None = None

    @property
    def base_url(self) -> str:
        return f"http://{self.host}:{self.port}/v1"

    def start(self) -> "FakeApiServer":
        if self._thread is None:
            self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._server.shutdown()
        self._server.server_close()
        if self._thread is not None:
            self._thread.join(timeout=1)
            self._thread = None

    def __enter__(self) -> "FakeApiServer":
        return self.start()

    def __exit__(self, *_args: object) -> None:
        self.close()

    def _record_request(self, method: str, path: str, body: bytes) -> None:
        entry: dict[str, object] = {
            "method": method,
            "path": path,
            "body_size_bytes": len(body),
            "body_sha256": hashlib.sha256(body).hexdigest(),
        }
        with self._lock:
            self.requests.append(entry)
            if self.log_path is not None:
                with self.log_path.open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps(entry, separators=(",", ":")) + "\n")

    def _reply(self, handler: BaseHTTPRequestHandler, path: str) -> None:
        normalized = path.split("?", 1)[0].rstrip("/")
        if normalized not in ("/v1/chat/completions", "/v1/messages"):
            self._send_json(handler, 404, {"error": "ruta no soportada"})
            return
        if self.mode == "timeout":
            time.sleep(self.timeout_delay_s)
        elif self.mode == "lento":
            time.sleep(self.delay_s)
        if self.mode == "error500":
            self._send_json(handler, 500, {"error": "fallo intencionado de API falsa"})
            return
        content = "{json-roto" if self.mode == "json-roto" else json.dumps(
            _report(self.mode, self._random), ensure_ascii=False, separators=(",", ":")
        )
        if normalized.endswith("/messages"):
            self._send_json(handler, 200, {"content": [{"type": "text", "text": content}]})
        else:
            self._send_json(handler, 200, {"choices": [{"message": {"content": content}, "finish_reason": "stop"}]})

    @staticmethod
    def _send_json(handler: BaseHTTPRequestHandler, status: int, payload: dict[str, Any]) -> None:
        raw = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        try:
            handler.send_response(status)
            handler.send_header("Content-Type", "application/json; charset=utf-8")
            handler.send_header("Content-Length", str(len(raw)))
            handler.end_headers()
            handler.wfile.write(raw)
        except OSError:
            # Un timeout del cliente es un resultado esperado del modo timeout.
            return


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="API HTTP falsa local para external_client")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=0, help="0 elige un puerto libre")
    parser.add_argument("--modo", choices=MODES, default="siempre-residuo")
    parser.add_argument("--semilla", type=int, default=None)
    parser.add_argument("--retardo-s", type=float, default=1.0, help="retardo de lento")
    parser.add_argument("--timeout-retardo-s", type=float, default=15.0, help="retardo de timeout")
    parser.add_argument("--registro", default=None, help="fichero JSONL opcional de metadatos seguros")
    args = parser.parse_args(argv)
    with FakeApiServer(args.host, args.port, mode=args.modo, seed=args.semilla, delay_s=args.retardo_s,
                       timeout_delay_s=args.timeout_retardo_s, log_path=args.registro) as server:
        print(json.dumps({"base_url": server.base_url, "modo": args.modo}, ensure_ascii=False))
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            return 0


if __name__ == "__main__":
    raise SystemExit(main())
