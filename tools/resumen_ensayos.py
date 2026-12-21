#!/usr/bin/env python3
"""Registro de ensayos de misión (sin tocar hardware).

Subcomandos:
  anotar   lee las líneas JSON de la misión de un log y añade una fila por ronda a datos/ensayos.csv
  tabla    Markdown con todas las filas y un resumen, listo para docs/pruebas.md

Solo biblioteca estándar. CSV en utf-8-sig (BOM solo al crear), siempre en append, con
protección de fórmulas igual que tools/mediciones.py.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mediciones  # noqa: E402

RAIZ_REPO = Path(__file__).resolve().parents[1]
ARCHIVO_DEFECTO = RAIZ_REPO / "datos" / "ensayos.csv"
CABECERA = (
    "fecha_hora_utc", "ensayo", "ronda", "tipo", "persona", "commit", "outcome", "last_event",
    "elapsed_s", "stop_source", "stop_reason", "local_decision", "local_category",
    "local_confidence", "local_latency_ms", "local_photos", "api_state", "api_latency_ms",
    "api_reason", "api_riesgo", "station_hold_s", "log", "notas",
)
OUTCOME_SIN_RESUMEN = "SIN_RESUMEN"
EXITOS = ("ROUTE_COMPLETED", "MISSION_COMPLETE")
TIPOS = ("banco", "suelo", "linea")  # linea: intentos del reto (H4)
MAX_LINEA_LOG = 1_000_000
MARCAS_MISION = ('{"tool": "mission"', '{"tool":"mission"')


class ErrorEnsayo(ValueError):
    """Entrada no válida; el mensaje se muestra tal cual."""


def leer_rondas(ruta: Path) -> list[dict[str, Any]]:
    """Líneas JSON de la misión (tool == mission) de un log; ignora el resto del texto."""
    try:
        texto = ruta.read_text(encoding="utf-8", errors="replace")
    except OSError as exc:
        raise ErrorEnsayo(f"No se pudo leer el log {ruta}: {exc}") from exc
    rondas: list[dict[str, Any]] = []
    for linea in texto.splitlines():
        if len(linea) > MAX_LINEA_LOG:
            continue
        posiciones = [i for i in (linea.find(m) for m in MARCAS_MISION) if i >= 0]
        if not posiciones:
            continue
        try:
            dato = json.loads(linea[min(posiciones):].strip())
        except ValueError:
            continue
        if isinstance(dato, dict) and dato.get("tool") == "mission":
            rondas.append(dato)
    return rondas


def _texto(valor: Any) -> str:
    if valor is None:
        return ""
    if isinstance(valor, float):
        return mediciones.formatear_numero(valor) if math.isfinite(valor) else ""
    return str(valor).replace("\r", " ").replace("\n", " ")


def _dict(valor: Any) -> Mapping[str, Any]:
    return valor if isinstance(valor, dict) else {}


def fila_de_ronda(dato: Mapping[str, Any], base: Mapping[str, str], ronda_defecto: int) -> dict[str, str]:
    final = _dict(dato.get("final"))
    api = _dict(final.get("api_report"))
    ronda = dato.get("ronda")
    fila = {
        **base,
        "ronda": _texto(ronda if isinstance(ronda, int) else ronda_defecto),
        "outcome": _texto(dato.get("outcome")) or OUTCOME_SIN_RESUMEN,
        "last_event": _texto(final.get("last_event")),
        "elapsed_s": _texto(final.get("elapsed_s")),
        "stop_source": _texto(final.get("stop_source")),
        "stop_reason": _texto(final.get("stop_reason")),
        "local_decision": _texto(final.get("local_decision")),
        "local_category": _texto(final.get("local_category")),
        "local_confidence": _texto(final.get("local_confidence")),
        "local_latency_ms": _texto(final.get("local_latency_ms")),
        "local_photos": _texto(final.get("local_photos")),
        "api_state": _texto(final.get("api_state")),
        "api_latency_ms": _texto(api.get("latency_ms")),
        "api_reason": _texto(api.get("reason")),
        "api_riesgo": _texto(api.get("riesgo")),
        "station_hold_s": _texto(final.get("station_hold_s")),
    }
    return fila


def anotar(archivo: Path, log: Path, ensayo: str, tipo: str, persona: str, notas: str,
           *, commit: str | None = None, ahora: datetime | None = None) -> int:
    """Añade una fila por ronda del log (o una SIN_RESUMEN). Devuelve cuántas filas."""
    if tipo not in TIPOS:
        raise ErrorEnsayo(f"tipo debe ser uno de: {', '.join(TIPOS)}.")
    try:
        persona_ok = mediciones.validar_texto("persona", persona, obligatorio=True, maximo=mediciones.MAX_NOMBRE)
        notas_ok = mediciones.validar_texto("notas", notas, obligatorio=False, maximo=mediciones.MAX_TEXTO)
        ensayo_ok = mediciones.validar_texto("ensayo", ensayo, obligatorio=True, maximo=mediciones.MAX_NOMBRE)
    except mediciones.ErrorMedicion as exc:
        raise ErrorEnsayo(str(exc)) from exc
    commit_ok = commit if commit is not None else mediciones.obtener_commit()
    marca = (ahora or datetime.now(timezone.utc)).strftime("%Y-%m-%dT%H:%M:%SZ")
    base = {
        "fecha_hora_utc": marca, "ensayo": ensayo_ok, "tipo": tipo, "persona": persona_ok,
        "commit": commit_ok, "log": str(log), "notas": notas_ok,
    }
    if not log.is_file():
        raise ErrorEnsayo(f"No existe el log {log}.")
    rondas = leer_rondas(log)
    if not rondas:
        print(f"AVISO: la misión no dejó resumen (SIN_RESUMEN): revisa el log {log}", file=sys.stderr)
    filas = [fila_de_ronda(d, base, i) for i, d in enumerate(rondas, 1)] or [
        fila_de_ronda({"outcome": OUTCOME_SIN_RESUMEN}, base, 1)
    ]
    _escribir(archivo, filas)
    return len(filas)


def _comprobar_cabecera(archivo: Path) -> None:
    """Si el CSV ya tiene contenido, su cabecera debe ser CABECERA (si no, no se escribe nada)."""
    try:
        with archivo.open("r", newline="", encoding="utf-8-sig") as fh:
            actual = tuple(next(csv.reader(fh), ()))
    except (OSError, UnicodeDecodeError, csv.Error) as exc:
        raise ErrorEnsayo(f"No se pudo leer {archivo}: {exc}") from exc
    if actual != CABECERA:
        raise ErrorEnsayo(
            f"{archivo} tiene una cabecera distinta de la esperada; no se añade nada. "
            "Mueve o renombra el archivo antiguo y vuelve a anotar.")


def _escribir(archivo: Path, filas: Sequence[Mapping[str, str]]) -> None:
    try:
        archivo.parent.mkdir(parents=True, exist_ok=True)
        nuevo = not archivo.exists() or archivo.stat().st_size == 0
        if not nuevo:
            _comprobar_cabecera(archivo)
        reparar = mediciones._falta_salto_final(archivo)
        with archivo.open("a", newline="", encoding="utf-8-sig" if nuevo else "utf-8") as fh:
            if reparar:
                fh.write("\n")
            escritor = csv.writer(fh, lineterminator="\n")
            if nuevo:
                escritor.writerow(CABECERA)
            for fila in filas:
                escritor.writerow([mediciones.proteger_celda(fila.get(c, "")) for c in CABECERA])
    except OSError as exc:
        raise ErrorEnsayo(f"No se pudo escribir en {archivo}: {exc}") from exc


def leer_filas(archivo: Path) -> list[dict[str, str]]:
    if not archivo.is_file():
        raise ErrorEnsayo(f"No existe el archivo {archivo}.")
    try:
        with archivo.open("r", newline="", encoding="utf-8-sig") as fh:
            lector = csv.DictReader(fh)
            if tuple(lector.fieldnames or ()) != CABECERA:
                raise ErrorEnsayo(f"{archivo} no tiene la cabecera esperada.")
            return [{k: (v or "") for k, v in f.items() if k is not None} for f in lector]
    except (OSError, UnicodeDecodeError, csv.Error) as exc:
        raise ErrorEnsayo(f"No se pudo leer {archivo}: {exc}") from exc


def _numeros(filas: Sequence[Mapping[str, str]], campo: str) -> list[float]:
    salida = []
    for f in filas:
        try:
            v = float(f.get(campo, ""))
        except ValueError:
            continue
        if math.isfinite(v):
            salida.append(v)
    return salida


def _estadistica(valores: Sequence[float]) -> str:
    if not valores:
        return "sin datos"
    f = mediciones.formatear_numero
    return f"media {f(sum(valores) / len(valores))} / mín {f(min(valores))} / máx {f(max(valores))} (n={len(valores)})"


def _celda_md(texto: str) -> str:
    return mediciones.desproteger_celda(texto).replace("|", "/")


def tabla_markdown(filas: Sequence[Mapping[str, str]]) -> str:
    columnas = ("ensayo", "ronda", "tipo", "persona", "outcome", "elapsed_s", "stop_source",
                "local_decision", "local_category", "local_latency_ms", "api_state",
                "api_latency_ms", "api_riesgo", "station_hold_s")
    lineas = ["| " + " | ".join(columnas) + " |", "|" + "---|" * len(columnas)]
    for f in filas:
        lineas.append("| " + " | ".join(_celda_md(f.get(c, "")) or "-" for c in columnas) + " |")
    ensayos = {(f.get("ensayo", ""), f.get("fecha_hora_utc", "")) for f in filas}
    exitos = sum(1 for f in filas if f["outcome"] in EXITOS)
    resumen = [
        "",
        f"- Ensayos: {len(ensayos)} ({len(filas)} rondas)",
        f"- Éxitos (ROUTE_COMPLETED/MISSION_COMPLETE): {exitos} de {len(filas)}",
        f"- Duración elapsed_s: {_estadistica(_numeros(filas, 'elapsed_s'))}",
        f"- Latencia IA local (ms): {_estadistica(_numeros(filas, 'local_latency_ms'))}",
        f"- Latencia API (ms): {_estadistica(_numeros(filas, 'api_latency_ms'))}",
    ]
    return "\n".join(lineas + resumen)


def construir_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Registro y tabla de ensayos de misión.")
    sub = parser.add_subparsers(dest="comando", required=True)
    p = sub.add_parser("anotar", help="añade una fila por ronda del log")
    p.add_argument("--log", required=True)
    p.add_argument("--ensayo", required=True)
    p.add_argument("--tipo", required=True, choices=TIPOS)
    p.add_argument("--persona", required=True)
    p.add_argument("--notas", default="")
    p.add_argument("--commit", default=None)
    p.add_argument("--archivo", default=str(ARCHIVO_DEFECTO))
    t = sub.add_parser("tabla", help="Markdown con todas las filas y resumen")
    t.add_argument("--archivo", default=str(ARCHIVO_DEFECTO))
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = construir_parser().parse_args(argv)
    try:
        if args.comando == "anotar":
            n = anotar(Path(args.archivo), Path(args.log), args.ensayo, args.tipo, args.persona,
                       args.notas, commit=args.commit)
            print(f"Anotadas {n} fila(s) del ensayo {args.ensayo} en {args.archivo}.")
            return 0
        filas = leer_filas(Path(args.archivo))
        if not filas:
            raise ErrorEnsayo("El archivo no tiene filas.")
        print(tabla_markdown(filas))
        return 0
    except ErrorEnsayo as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
