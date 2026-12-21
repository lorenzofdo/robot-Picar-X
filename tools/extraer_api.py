#!/usr/bin/env python3
"""Extrae las últimas llamadas a la API externa de datos/informes_api.jsonl a Markdown.

Formato de entrada: JSON Lines de ``ApiReportLog`` (src/robotica/external_client.py): una línea por
intento con logged_at, sent_at, model, provider, latency_ms, distance_cm, state, reason, report
(observacion, riesgo, recomendacion) y mission_id. Los textos pasan por ``mission_report._scrub_text``
(quita claves tipo sk-/Bearer y rutas del sistema). No modifica el registro.

Uso: python tools/extraer_api.py --registro datos/informes_api.jsonl [--mision ID] [--n 2] --salida X.md
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import Any, Mapping, Sequence

RAIZ_REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ_REPO / "src"))
MAX_TEXTO = 2000
N_DEFECTO = 2

try:
    from robotica.mission_report import _scrub_text
except ImportError:  # pragma: no cover - solo si faltan dependencias del paquete
    _PATRON_CLAVE = re.compile(r"(?i)(bearer\s+|x-api-key\W+|sk-)[A-Za-z0-9._\-]{6,}")

    def _scrub_text(value: object, secrets: Sequence[str] = (), *, max_chars: int = 4000) -> str:
        texto = "" if value is None else str(value)
        return _PATRON_CLAVE.sub(lambda m: m.group(1) + "***", texto)[:max_chars]


class ErrorExtraccion(ValueError):
    """Entrada no válida; el mensaje se muestra tal cual."""


def leer_registro(ruta: Path) -> tuple[list[dict[str, Any]], list[str]]:
    """Entradas válidas (objetos JSON) y avisos por líneas corruptas."""
    if not ruta.is_file():
        raise ErrorExtraccion(f"No existe el registro {ruta}.")
    entradas: list[dict[str, Any]] = []
    avisos: list[str] = []
    try:
        lineas = ruta.read_text(encoding="utf-8-sig").splitlines()
    except (OSError, UnicodeDecodeError) as exc:
        raise ErrorExtraccion(f"No se pudo leer {ruta}: {exc}") from exc
    for numero, linea in enumerate(lineas, 1):
        if not linea.strip():
            continue
        try:
            dato = json.loads(linea)
        except json.JSONDecodeError:
            dato = None
        if isinstance(dato, dict):
            entradas.append(dato)
        else:
            avisos.append(f"línea {numero} de {ruta} no es un objeto JSON: se salta.")
    return entradas, avisos


def seleccionar(entradas: Sequence[dict[str, Any]], mision: str | None, n: int, *,
                evidencia_h4: bool = False) -> list[dict[str, Any]]:
    if n < 1:
        raise ErrorExtraccion("--n debe ser al menos 1.")
    elegidas = [e for e in entradas if mision is None or e.get("mission_id") == mision]
    if evidencia_h4:
        if not mision:
            raise ErrorExtraccion("--evidencia-h4 requiere --mision ID para no mezclar sesiones.")
        fotos = {}
        for e in reversed(elegidas):
            sha = str(e.get("image_sha256", "")).lower()
            report = e.get("report")
            distance = e.get("distance_cm")
            if (e.get("state") == "AVAILABLE" and e.get("reason") == "OK"
                    and type(distance) in (float, int) and math.isfinite(distance) and distance > 0
                    and all(isinstance(e.get(k), str) and e[k].strip()
                            for k in ("sent_at", "model", "prompt", "distance_observed_at"))
                    and type(e.get("latency_ms")) in (float, int)
                    and math.isfinite(e["latency_ms"]) and e["latency_ms"] >= 0
                    and re.fullmatch("[0-9a-f]{64}", sha) and isinstance(report, dict)
                    and all(isinstance(report.get(k), str) and report[k].strip()
                            for k in ("observacion", "riesgo", "recomendacion"))):
                fotos.setdefault(sha, e)
        if len(fotos) < n:
            raise ErrorExtraccion(f"Solo hay {len(fotos)} respuestas completas con fotos distintas de {n}.")
        elegidas = list(reversed(fotos.values()))
    if not elegidas:
        raise ErrorExtraccion("No hay llamadas a la API" + (f" de la misión {mision!r}." if mision else "."))
    return elegidas[-n:]


def _texto(valor: object) -> str:
    limpio = _scrub_text(valor, (), max_chars=MAX_TEXTO).replace("|", "/")
    return " ".join(limpio.split()) or "-"


def formatear_entrada(posicion: int, entrada: Mapping[str, Any]) -> list[str]:
    informe = entrada.get("report") if isinstance(entrada.get("report"), Mapping) else {}
    estado = f"{entrada.get('state', '-')}" + (f" ({entrada['reason']})" if entrada.get("reason") else "")
    campos = (
        ("logged_at", entrada.get("logged_at")), ("sent_at", entrada.get("sent_at")),
        ("modelo", entrada.get("model")), ("proveedor", entrada.get("provider")),
        ("foto", entrada.get("photo_name")), ("SHA-256", entrada.get("image_sha256")),
        ("ronda", entrada.get("round")), ("intento API", entrada.get("attempt")),
        ("latencia (ms)", entrada.get("latency_ms")), ("distancia del prompt (cm)", entrada.get("distance_cm")),
        ("instante de la medida", entrada.get("distance_observed_at")), ("texto enviado", entrada.get("prompt")),
        ("estado", estado), ("observacion", informe.get("observacion")),
        ("riesgo", informe.get("riesgo")), ("recomendacion", informe.get("recomendacion")),
    )
    cabecera = f"### Llamada {posicion} (misión {_texto(entrada.get('mission_id'))})"
    return [cabecera, ""] + [f"- {nombre}: {_texto(valor)}" for nombre, valor in campos] + [""]


def generar_markdown(entradas: Sequence[Mapping[str, Any]]) -> str:
    salida = ["# Informes de la API externa", ""]
    for posicion, entrada in enumerate(entradas, 1):
        salida += formatear_entrada(posicion, entrada)
    return "\n".join(salida).rstrip() + "\n"


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Extrae llamadas de informes_api.jsonl a Markdown.")
    parser.add_argument("--registro", required=True, help="p. ej. datos/informes_api.jsonl")
    parser.add_argument("--mision", default=None, help="filtra por mission_id")
    parser.add_argument("--evidencia-h4", action="store_true", help="solo respuestas completas de fotos distintas")
    parser.add_argument("--n", type=int, default=N_DEFECTO, help=f"últimas N llamadas (por defecto {N_DEFECTO})")
    parser.add_argument("--salida", required=True, help="archivo .md de salida")
    args = parser.parse_args(argv)
    try:
        entradas, avisos = leer_registro(Path(args.registro))
        for aviso in avisos:
            print(f"AVISO: {aviso}", file=sys.stderr)
        texto = generar_markdown(seleccionar(entradas, args.mision, args.n, evidencia_h4=args.evidencia_h4))
        Path(args.salida).write_text(texto, encoding="utf-8", newline="\n")
    except ErrorExtraccion as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"Error: no se pudo escribir {args.salida}: {exc}", file=sys.stderr)
        return 2
    print(f"Extracción escrita en {args.salida}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
