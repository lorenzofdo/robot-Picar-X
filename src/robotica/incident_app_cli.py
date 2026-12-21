"""Arranca la app web de incidencias: ``python -m robotica.incident_app_cli``.

Proceso aparte de la misión. No envía órdenes de motor. ``--demo`` crea datos de
ejemplo en una carpeta temporal para probar en el PC.
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import tempfile
from datetime import datetime, timedelta, timezone
from pathlib import Path

from robotica.app_store import AppStore
from robotica.app_users import OPERATOR, AppUsers
from robotica.incident_app import DEFAULT_PHOTO_DIRS, DEFAULT_PORT, IncidentAppServer
from robotica.incident_log import IncidentLog
from robotica.zones import ZoneMap, load_zones

DEMO_USERS = ("R1", "R2", OPERATOR)


_LOOPBACK_HOSTS = ("127.0.0.1", "localhost", "::1")
_EPILOG = (
    "SEGURIDAD: por defecto solo escucha en 127.0.0.1. Para que el personal entre desde la LAN pasa "
    "--host 0.0.0.0 (solo en una wifi privada WPA2: es HTTP y los tokens viajan en claro). "
    "FOTOS: la foto de cada incidencia se envía también a la API externa de apoyo (doubt_judge): "
    "en la zona no debe haber personas, y las notas no deben llevar datos personales. "
    "TOKENS: python -m robotica.app_users nuevo --usuario R1 [--dias N]; repetir 'nuevo' ROTA el "
    "token (el anterior deja de valer) y --dias lo hace caducar solo; 'borrar' lo revoca."
)


def lan_warning(host: str) -> str | None:
    """Aviso para stderr si ``host`` expone la app fuera de este equipo; None si es solo local."""
    if host in _LOOPBACK_HOSTS:
        return None
    return (f"AVISO: la app escucha en {host} (accesible desde la red). Úsala solo en una wifi privada "
            "WPA2: es HTTP y los tokens viajan en claro.")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m robotica.incident_app_cli",
                                     description="App web de incidencias para el personal de limpieza.",
                                     epilog=_EPILOG)
    parser.add_argument("--host", default="127.0.0.1",
                        help="dirección de escucha (por defecto 127.0.0.1; 0.0.0.0 abre la LAN, con aviso)")
    parser.add_argument("--puerto", type=int, default=DEFAULT_PORT)
    parser.add_argument("--incidencias", type=Path, default=Path("datos/incidencias.jsonl"))
    parser.add_argument("--app", type=Path, default=Path("datos/incidencias_app.jsonl"))
    parser.add_argument("--usuarios", type=Path, default=Path("datos/app_usuarios.json"))
    parser.add_argument("--zonas", type=Path, default=None, help="por defecto config/zonas.json o el ejemplo")
    parser.add_argument("--estado-robot", type=Path, default=Path("datos/robot_estado.json"))
    parser.add_argument("--fotos", type=Path, action="append", default=None,
                        help="carpeta extra de fotos permitida (se puede repetir); por defecto capturas/ y datos/")
    parser.add_argument("--demo", action="store_true", help="datos de ejemplo en una carpeta temporal")
    return parser


def synthetic_jpeg(width: int = 320, height: int = 240) -> bytes:
    """JPEG mínimo con estructura válida (no es una imagen real) para la demo."""
    def segment(marker: int, payload: bytes) -> bytes:
        return bytes([0xFF, marker]) + (len(payload) + 2).to_bytes(2, "big") + payload
    sof = segment(0xC0, bytes([8]) + height.to_bytes(2, "big") + width.to_bytes(2, "big")
                  + bytes([1, 1, 0x11, 0]))
    app0 = segment(0xE0, b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00")
    sos = segment(0xDA, bytes([1, 1, 0x00, 0, 63, 0]))
    return b"\xff\xd8" + app0 + sof + sos + b"\x80" * 2048 + b"\xff\xd9"


def create_demo(base: Path, zones: ZoneMap) -> dict[str, str]:
    """Crea incidencias, foto y usuarios de ejemplo en ``base``; devuelve usuario -> token."""
    photo = base / "foto_demo.jpg"
    photo.write_bytes(synthetic_jpeg())
    log = IncidentLog(base / "incidencias.jsonl")
    now = datetime.now(timezone.utc)
    samples = (
        ("plastico", 0.91, 50, 20, "CONJUNTA", None),
        ("vidrio", 0.62, 300, -80, "LOCAL", "DUDOSA"),
        ("metal", 0.88, 320, 90, "CONJUNTA", None),
    )
    for n, (category, conf, x, y, source, decision) in enumerate(samples):
        zone_id, assignees = zones.locate(x, y)
        result = log.record(
            decision="INCIDENCIA", confidence=conf, reason="WASTE", category=category, station_id="DEMO",
            now=now - timedelta(minutes=10 - n), photo=photo, location={"x_cm": x, "y_cm": y, "rumbo_deg": 0},
            api_report={"estado": "OK", "texto": f"Demo: parece {category} en el suelo.", "decision": decision},
            origin="demo", zone=zone_id, assignees=assignees, verdict_source=source)
        if not result.ok:
            raise ValueError(result.reason)
    (base / "robot_estado.json").write_text(json.dumps(
        {"x_cm": 150, "y_cm": -20, "rumbo_deg": 30, "estado": "BUSCANDO", "hora": now.isoformat()}),
        encoding="utf-8")
    users = AppUsers(base / "app_usuarios.json")
    return {name: users.create(name) for name in DEMO_USERS}


def _install_signals(app: IncidentAppServer) -> None:
    def handler(signum: int, _frame: object) -> None:
        print(f"Señal {signum}: cerrando la app de incidencias.", file=sys.stderr)
        app.request_shutdown()
    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), handler)


def _print_demo_urls(tokens: dict[str, str], port: int) -> None:
    if not sys.stdout.isatty():
        print("Demo creada; las URLs con clave solo se muestran en una terminal interactiva.")
        return
    for name, token in tokens.items():
        print(f"  {name}: http://127.0.0.1:{port}/?clave={token}")


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        zones = load_zones(args.zonas)
    except ValueError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    tmp = tempfile.TemporaryDirectory(prefix="incidencias_demo_") if args.demo else None
    try:
        return _run(args, zones, tmp)
    finally:
        if tmp is not None:
            tmp.cleanup()


def _run(args: argparse.Namespace, zones: ZoneMap, tmp: tempfile.TemporaryDirectory | None) -> int:
    tokens: dict[str, str] = {}
    if tmp is not None:
        base = Path(tmp.name)
        tokens = create_demo(base, zones)
        paths = (base / "incidencias.jsonl", base / "incidencias_app.jsonl", base / "app_usuarios.json",
                 base / "robot_estado.json")
        photo_dirs: list[Path] | None = [base]
    else:
        paths = (args.incidencias, args.app, args.usuarios, args.estado_robot)
        photo_dirs = None if args.fotos is None else [*DEFAULT_PHOTO_DIRS, *args.fotos]
    users = AppUsers(paths[2])
    if not users.list_users():
        print("No hay usuarios. Crea uno con: python -m robotica.app_users nuevo --usuario R1", file=sys.stderr)
    store = AppStore(incidents_path=paths[0], app_path=paths[1], zones=zones)
    try:
        app = IncidentAppServer(store, users, host=args.host, port=args.puerto, zones=zones,
                                robot_state_path=paths[3], photo_dirs=photo_dirs)
    except OSError as error:
        print(f"error: no se pudo abrir el puerto {args.puerto}: {error}", file=sys.stderr)
        return 2
    _install_signals(app)
    warning = lan_warning(args.host)
    if warning:
        print(warning, file=sys.stderr)
    print(f"App de incidencias en el puerto {app.address[1]} (Ctrl+C para parar).")
    if tokens:
        _print_demo_urls(tokens, app.address[1])
    try:
        app.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
