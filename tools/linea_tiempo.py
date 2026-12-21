#!/usr/bin/env python3
"""Línea de tiempo de un ensayo para localizar cada requisito en el vídeo.

Fuentes (formatos reales del código):
  * log del ensayo: líneas ``[HH:MM:SS.mmm] texto`` (mission_cli._log, hora UTC, a stderr) con los
    textos de MissionRunner._event: START_ACCEPTED:<id>, STATION_BY_OBSTACLE, STATION_REACHED,
    LOCAL_DECISION:<OK|INCIDENCIA>, SAFE_STOPPED:STOPPED:PANEL, SAFE_STOPPED:STOPPED:LINK_LOST.
  * ``events`` (``{"t": ISO, "event": texto}``) de un JSON, típicamente la instantánea del runner
    (snapshot). Ahí aparecen además OBSTACLE_HOLD, RESUMED y API:<estado>[:motivo], que NO van al log.
    ``resumen.json`` solo sirve si contiene ``events`` (en la versión actual no lo trae: avisa).

La hora del log y de ``t`` se pasa a UTC; ``--inicio-video`` debe darse en esa misma hora UTC.
Solo biblioteca estándar.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

RE_MARCA = re.compile(r"^\s*\[(\d{2}:\d{2}:\d{2}(?:\.\d{1,6})?)\]\s*(.*?)\s*$")
RE_HORA = re.compile(r"^(\d{2}):(\d{2}):(\d{2})(\.\d{1,6})?$")
DIA_S = 86400.0
DEDUP_S = 1.5
# (requisito, patrón sobre el texto del evento); el primero que casa gana.
REGLAS = (
    ("M1", re.compile(r"START_ACCEPTED")),
    ("M2/P2", re.compile(r"^OBSTACLE_HOLD$|^RESUMED$")),
    ("P3", re.compile(r"STATION_BY_OBSTACLE|STATION_REACHED")),
    ("M4", re.compile(r"LOCAL_DECISION:")),
    ("M5/API3", re.compile(r"^API:(AVAILABLE|PARTIAL|UNAVAILABLE|RETRYING)|API_NO_DISPONIBLE")),
    ("SEG2", re.compile(r"STOPPED:PANEL")),
    ("SEG3", re.compile(r"STOPPED:LINK_LOST")),
)
PREFIJO_SAFE = "SAFE_STOPPED:"


class ErrorLinea(ValueError):
    """Entrada no válida; el mensaje se muestra tal cual."""


def segundos_del_dia(texto: str) -> float:
    m = RE_HORA.match(texto.strip())
    if not m:
        raise ErrorLinea(f"Hora {texto!r} no válida: use HH:MM:SS[.mmm].")
    h, mi, s = int(m.group(1)), int(m.group(2)), int(m.group(3))
    if h > 23 or mi > 59 or s > 59:
        raise ErrorLinea(f"Hora {texto!r} fuera de rango.")
    return h * 3600 + mi * 60 + s + (float(m.group(4)) if m.group(4) else 0.0)


def _segundos_iso(texto: str) -> float | None:
    try:
        momento = datetime.fromisoformat(texto.strip().replace("Z", "+00:00"))
    except (ValueError, AttributeError):
        return None
    if momento.tzinfo is not None:
        momento = momento.astimezone(timezone.utc)
    return momento.hour * 3600 + momento.minute * 60 + momento.second + momento.microsecond / 1e6


def clasificar(texto: str) -> tuple[str, str] | None:
    """(requisito, evento normalizado) o None si el texto no interesa."""
    evento = texto[len(PREFIJO_SAFE):] if texto.startswith(PREFIJO_SAFE) else texto
    for requisito, patron in REGLAS:
        if patron.search(evento):
            return requisito, evento
    return None


def leer_log(ruta: Path) -> list[tuple[float, str]]:
    try:
        lineas = ruta.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError as exc:
        raise ErrorLinea(f"No se pudo leer el log {ruta}: {exc}") from exc
    salida = []
    for linea in lineas:
        m = RE_MARCA.match(linea)
        if m:
            salida.append((segundos_del_dia(m.group(1)), m.group(2)))
    return salida


def leer_eventos(ruta: Path) -> tuple[list[tuple[float, str]], list[str]]:
    try:
        datos = json.loads(ruta.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as exc:
        raise ErrorLinea(f"No se pudo leer el JSON {ruta}: {exc}") from exc
    crudos = _buscar_events(datos)
    salida = []
    for e in crudos:
        t = _segundos_iso(str(e.get("t", ""))) if isinstance(e, dict) else None
        if t is not None:
            salida.append((t, str(e.get("event", ""))))
    avisos = [] if salida else [f"{ruta} no tiene events[].t utilizables: solo se usa el log."]
    return salida, avisos


def _buscar_events(datos: Any) -> list[Any]:
    if isinstance(datos, dict):
        for clave in (datos, datos.get("snapshot"), datos.get("summary")):
            if isinstance(clave, dict) and isinstance(clave.get("events"), list):
                return clave["events"]
    return []


def construir_filas(fuentes: Sequence[tuple[float, str]]) -> list[tuple[float, str, str]]:
    """Filas (segundos, requisito, evento) ordenadas, sin duplicar log y snapshot."""
    candidatas = []
    for segundos, texto in fuentes:
        clase = clasificar(texto)
        if clase:
            candidatas.append((segundos, clase[0], clase[1]))
    candidatas.sort(key=lambda f: f[0])
    filas: list[tuple[float, str, str]] = []
    for fila in candidatas:
        if any(p[2] == fila[2] and abs(p[0] - fila[0]) <= DEDUP_S for p in filas[-4:]):
            continue
        filas.append(fila)
    return filas


def formatear_hora(segundos: float) -> str:
    entero = int(segundos)
    ms = int(round((segundos - entero) * 1000))
    if ms == 1000:
        entero, ms = entero + 1, 0
    return f"{entero // 3600 % 24:02d}:{entero // 60 % 60:02d}:{entero % 60:02d}.{ms:03d}"


def tiempo_video(segundos: float, inicio: float) -> str:
    delta = segundos - inicio
    if delta < -DIA_S / 2:
        delta += DIA_S
    if delta < 0:
        return "antes del vídeo"
    total = int(delta)
    return f"{total // 60:02d}:{total % 60:02d}"


def generar_markdown(filas: Sequence[tuple[float, str, str]], inicio: float) -> str:
    lineas = ["# Línea de tiempo del ensayo", "", "| requisito | evento | hora | mm:ss del vídeo |", "|---|---|---|---|"]
    for segundos, requisito, evento in filas:
        lineas.append(f"| {requisito} | {evento.replace('|', '/')} | {formatear_hora(segundos)} "
                      f"| {tiempo_video(segundos, inicio)} |")
    if not filas:
        lineas.append("| - | sin eventos reconocidos | - | - |")
    return "\n".join(lineas) + "\n"


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Línea de tiempo de un ensayo a partir del log y el snapshot.")
    parser.add_argument("--log", required=True, help="datos/ensayos/ensayo_N_*.log")
    parser.add_argument("--resumen", default=None, help="JSON con events[].t (snapshot; resumen.json si lo trae)")
    parser.add_argument("--inicio-video", required=True, dest="inicio_video",
                        help="hora UTC a la que empieza el vídeo, HH:MM:SS[.mmm]")
    parser.add_argument("--salida", required=True, help="archivo .md de salida")
    args = parser.parse_args(argv)
    try:
        inicio = segundos_del_dia(args.inicio_video)
        fuentes = leer_log(Path(args.log))
        if args.resumen:
            eventos, avisos = leer_eventos(Path(args.resumen))
            fuentes += eventos
            for aviso in avisos:
                print(f"AVISO: {aviso}", file=sys.stderr)
        texto = generar_markdown(construir_filas(fuentes), inicio)
        Path(args.salida).write_text(texto, encoding="utf-8", newline="\n")
    except ErrorLinea as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"Error: no se pudo escribir {args.salida}: {exc}", file=sys.stderr)
        return 2
    print(f"Línea de tiempo escrita en {args.salida}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
