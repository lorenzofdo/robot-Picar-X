#!/usr/bin/env python3
"""Compara los ensayos de H3 (tipo suelo/banco) con los intentos del reto de H4 (tipo linea).

Lee datos/ensayos.csv (o varios CSV con --archivo repetido) y genera Markdown con un resumen
por grupo (n, éxitos, tiempos, decisiones locales, latencias, motivos de parada, fallos) y una
tabla por intento. Tolera CSV vacíos, inexistentes o con columnas antiguas (avisa por stderr).
Solo biblioteca estándar; no modifica ningún CSV.

``--solo reales`` deja fuera las filas que no son ensayos de la misión del reto con el robot:
- simuladas: ``notas`` con ``[SIMULADO]`` (las marca ``scripts/ensayo_mision.sh --simulado``);
- patrullas: nombre que empieza por ``pat``, ``notas`` que dicen «patrulla» o log cuya línea
  JSON de la misión trae la clave ``patrulla`` (``--patrulla N``). El log se busca respecto a la
  raíz del repo del CSV (``datos/ensayos.csv`` -> ``..``), a la carpeta del CSV y al directorio actual;
  si no se puede leer, la fila se conserva y se avisa.
"""

from __future__ import annotations

import argparse
import csv
import math
import re
import sys
from collections import Counter
from pathlib import Path
from typing import Mapping, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mediciones  # noqa: E402
import resumen_ensayos  # noqa: E402

RAIZ_REPO = Path(__file__).resolve().parents[1]
ARCHIVO_DEFECTO = RAIZ_REPO / "datos" / "ensayos.csv"
EXITOS = ("ROUTE_COMPLETED", "MISSION_COMPLETE")
GRUPOS = (("H3 (suelo/banco)", ("suelo", "banco")), ("H4 (línea, reto)", ("linea",)))
COLUMNAS_MINIMAS = ("ensayo", "tipo", "outcome")
MARCA_SIMULADO = "[SIMULADO]"
FILTROS = ("reales",)
# "intervenciones" no es columna del CSV: se deriva de notas (ver extraer_intervenciones).
COLUMNAS_TABLA = ("ensayo", "ronda", "tipo", "outcome", "elapsed_s", "stop_reason", "local_decision",
                  "local_category", "local_confidence", "local_latency_ms", "api_state", "api_latency_ms",
                  "intervenciones", "notas")
COLUMNA_DERIVADA = "intervenciones"
# Contrato: en notas el texto es exactamente `intervenciones=N` (N entero), separado de otros textos
# por `;` o espacio (p. ej. "intervenciones=2; bateria baja"). Si falta o no cumple, la celda queda vacía.
RE_INTERVENCIONES = re.compile(r"(?:^|[;\s])intervenciones=(\d+)(?=$|[;\s])")
MEDICION_PARADA = "distancia_parada"


def leer_filas(archivo: Path) -> tuple[list[dict[str, str]], list[str]]:
    """Filas del CSV y avisos. Nunca lanza por un CSV ausente, vacío o con columnas antiguas."""
    if not archivo.is_file():
        return [], [f"No existe {archivo}: se omite."]
    try:
        with archivo.open("r", newline="", encoding="utf-8-sig") as fh:
            lector = csv.DictReader(fh)
            campos = tuple(lector.fieldnames or ())
            filas = [{k: (v or "") for k, v in f.items() if k is not None} for f in lector]
    except (OSError, UnicodeDecodeError, csv.Error) as exc:
        return [], [f"No se pudo leer {archivo}: {exc}"]
    if not campos:
        return [], [f"{archivo} está vacío: se omite."]
    avisos = []
    faltan = [c for c in COLUMNAS_MINIMAS if c not in campos]
    if faltan:
        return [], [f"{archivo} no tiene las columnas {', '.join(faltan)}: se omite."]
    ausentes = [c for c in COLUMNAS_TABLA if c != COLUMNA_DERIVADA and c not in campos]
    if ausentes:
        avisos.append(f"{archivo} no tiene las columnas {', '.join(ausentes)} (¿CSV antiguo?): salen vacías.")
    if not filas:
        avisos.append(f"{archivo} no tiene filas.")
    return filas, avisos


def es_simulada(fila: Mapping[str, str]) -> bool:
    return MARCA_SIMULADO in fila.get("notas", "")


def _ruta_log(fila: Mapping[str, str], csv: Path) -> Path | None:
    texto = fila.get("log", "").strip()
    if not texto:
        return None
    log = Path(texto)
    candidatas = [log] if log.is_absolute() else [
        csv.parent.parent / log, csv.parent / log, RAIZ_REPO / log, Path.cwd() / log]
    return next((c for c in candidatas if c.is_file()), None)


def es_patrulla(fila: Mapping[str, str], csv: Path) -> bool | None:
    """True/False; None si solo el log podía decirlo y no se pudo leer."""
    if fila.get("ensayo", "").lower().startswith("pat") or "patrulla" in fila.get("notas", "").lower():
        return True
    log = _ruta_log(fila, csv)
    if log is None:
        return None
    try:
        rondas = resumen_ensayos.leer_rondas(log)
    except resumen_ensayos.ErrorEnsayo:
        return None
    return any("patrulla" in r for r in rondas)


def filtrar_reales(filas: Sequence[Mapping[str, str]], csv: Path) -> tuple[list[dict[str, str]], list[str]]:
    """Quita simuladas y patrullas; devuelve las filas que quedan y los avisos del filtro."""
    quedan: list[dict[str, str]] = []
    simuladas = patrullas = sin_log = 0
    for fila in filas:
        if es_simulada(fila):
            simuladas += 1
            continue
        patrulla = es_patrulla(fila, csv)
        if patrulla:
            patrullas += 1
            continue
        if patrulla is None:
            sin_log += 1
        quedan.append(dict(fila))
    avisos = [f"Filtro --solo reales: excluidas {simuladas} simuladas y {patrullas} de patrulla ({csv})."]
    if sin_log:
        avisos.append(f"{sin_log} fila(s) sin log legible en {csv}: no se sabe si eran patrulla; se conservan.")
    return quedan, avisos


def extraer_intervenciones(notas: str) -> str:
    """N de `intervenciones=N` en notas (primera aparición) o cadena vacía."""
    encontrado = RE_INTERVENCIONES.search(mediciones.desproteger_celda(notas or ""))
    return encontrado.group(1) if encontrado else ""


def _valor_tabla(fila: Mapping[str, str], columna: str) -> str:
    if columna == COLUMNA_DERIVADA:
        return extraer_intervenciones(fila.get("notas", ""))
    return fila.get(columna, "")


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
    fmt = mediciones.formatear_numero
    return f"media {fmt(sum(valores) / len(valores))} / mín {fmt(min(valores))} / máx {fmt(max(valores))} (n={len(valores)})"


def _cuenta(filas: Sequence[Mapping[str, str]], campo: str, *, solo_fallos: bool = False) -> str:
    cuenta = Counter(
        f.get(campo, "") for f in filas
        if f.get(campo, "") and not (solo_fallos and f.get("outcome", "") in EXITOS))
    if not cuenta:
        return "ninguno"
    return ", ".join(f"{k}: {n}" for k, n in sorted(cuenta.items(), key=lambda kv: (-kv[1], kv[0])))


def _celda(texto: str) -> str:
    return mediciones.desproteger_celda(texto).replace("|", "/").replace("\n", " ") or "-"


def resumen_grupo(titulo: str, filas: Sequence[Mapping[str, str]]) -> list[str]:
    lineas = [f"### {titulo}", ""]
    if not filas:
        return lineas + ["Sin datos.", ""]
    exitos = sum(1 for f in filas if f.get("outcome", "") in EXITOS)
    ensayos = {(f.get("ensayo", ""), f.get("fecha_hora_utc", "")) for f in filas}
    return lineas + [
        f"- Ensayos: {len(ensayos)} ({len(filas)} rondas, n={len(filas)})",
        f"- Éxitos (ROUTE_COMPLETED/MISSION_COMPLETE): {exitos} de {len(filas)}",
        f"- Tiempo elapsed_s: {_estadistica(_numeros(filas, 'elapsed_s'))}",
        f"- Decisiones locales: {_cuenta(filas, 'local_decision')}",
        f"- Latencia IA local (ms): {_estadistica(_numeros(filas, 'local_latency_ms'))}",
        f"- Latencia API (ms): {_estadistica(_numeros(filas, 'api_latency_ms'))}",
        f"- Motivos de parada: {_cuenta(filas, 'stop_reason')}",
        f"- Fallos (outcome): {_cuenta(filas, 'outcome', solo_fallos=True)}",
        "",
    ]


def tabla_intentos(filas: Sequence[Mapping[str, str]]) -> list[str]:
    lineas = ["| " + " | ".join(COLUMNAS_TABLA) + " |", "|" + "---|" * len(COLUMNAS_TABLA)]
    for f in filas:
        lineas.append("| " + " | ".join(_celda(_valor_tabla(f, c)) for c in COLUMNAS_TABLA) + " |")
    return lineas + [""]


def resumen_parada(filas_med: Sequence[Mapping[str, str]]) -> list[str]:
    """Media y mínimo de distancia_parada (cm) de un CSV de mediciones."""
    valores = _numeros([f for f in filas_med
                        if f.get("ensayo") == MEDICION_PARADA and f.get("unidad") == "cm"], "valor")
    titulo = f"{MEDICION_PARADA} (cm)"
    if not valores:
        return ["## Mediciones", "", f"- {titulo}: sin datos", ""]
    fmt = mediciones.formatear_numero
    return ["## Mediciones", "",
            f"- {titulo}: media {fmt(sum(valores) / len(valores))} / mín {fmt(min(valores))} (n={len(valores)})", ""]


def generar_markdown(filas: Sequence[Mapping[str, str]],
                     filas_med: Sequence[Mapping[str, str]] | None = None, *,
                     solo: str | None = None) -> tuple[str, list[str]]:
    conocidos = {t for _, tipos in GRUPOS for t in tipos}
    avisos = []
    ignoradas = sum(1 for f in filas if f.get("tipo", "") not in conocidos)
    if ignoradas:
        avisos.append(f"{ignoradas} fila(s) con tipo desconocido (no suelo/banco/linea): ignoradas.")
    salida = ["# Comparación de ensayos: H3 frente a H4", ""]
    if solo == "reales":
        salida += ["Solo ensayos reales: sin filas `[SIMULADO]` ni patrullas (`--solo reales`).", ""]
    salida += ["## Resumen por grupo", ""]
    for titulo, tipos in GRUPOS:
        salida += resumen_grupo(titulo, [f for f in filas if f.get("tipo", "") in tipos])
    for titulo, tipos in GRUPOS:
        salida += [f"## Detalle por intento: {titulo}", ""]
        sel = [f for f in filas if f.get("tipo", "") in tipos]
        salida += tabla_intentos(sel) if sel else ["Sin datos.", ""]
    if filas_med is not None:
        salida += resumen_parada(filas_med)
    return "\n".join(salida).rstrip() + "\n", avisos


def _leer_mediciones(ruta: str | None) -> list[dict[str, str]] | None:
    if not ruta:
        return None
    try:
        return mediciones.leer_filas(Path(ruta))
    except mediciones.ErrorMedicion as exc:
        print(f"AVISO: {exc}", file=sys.stderr)
        return []


def _lista_ensayos(texto: str) -> tuple[str, ...]:
    partes = tuple(p.strip() for p in texto.split(","))
    if not partes or any(not re.fullmatch(r"[A-Za-z0-9_-]+", p) for p in partes):
        raise argparse.ArgumentTypeError(f"{texto!r} no es una lista válida (use 1,2)")
    return partes


def filtrar_ensayos(filas: Sequence[dict[str, str]], ensayos: Sequence[str] | None = None,
                    prefijo: str | None = None) -> list[dict[str, str]]:
    """Filas cuyo nombre de ensayo está en `ensayos` y/o empieza por `prefijo`."""
    return [f for f in filas
            if (ensayos is None or f.get("ensayo", "") in ensayos)
            and (not prefijo or f.get("ensayo", "").startswith(prefijo))]


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Compara ensayos H3 (suelo/banco) con intentos H4 (línea).")
    parser.add_argument("--archivo", action="append", default=None,
                        help="CSV de ensayos (repetible; por defecto datos/ensayos.csv)")
    parser.add_argument("--mediciones", default=None,
                        help="CSV de mediciones.py: añade media y mínimo de distancia_parada")
    parser.add_argument("--ensayos", default=None, type=_lista_ensayos,
                        help="solo esos ensayos (nombre del ensayo, separados por comas: intento1,intento2)")
    parser.add_argument("--prefijo", default=None, help="solo ensayos cuyo nombre empieza por TEXTO")
    parser.add_argument("--salida", default=None, help="escribe el Markdown en este archivo")
    parser.add_argument("--solo", choices=FILTROS, default=None,
                        help="reales: excluye las filas [SIMULADO] y las de patrulla (--patrulla N)")
    args = parser.parse_args(argv)
    filas: list[dict[str, str]] = []
    for ruta in args.archivo or [str(ARCHIVO_DEFECTO)]:
        nuevas, avisos = leer_filas(Path(ruta))
        if args.solo == "reales" and nuevas:
            nuevas, avisos_filtro = filtrar_reales(nuevas, Path(ruta))
            avisos += avisos_filtro
        filas += nuevas
        for aviso in avisos:
            print(f"AVISO: {aviso}", file=sys.stderr)
    filas = filtrar_ensayos(filas, args.ensayos, args.prefijo)
    filas_med = _leer_mediciones(args.mediciones)
    texto, avisos = generar_markdown(filas, filas_med, solo=args.solo)
    for aviso in avisos:
        print(f"AVISO: {aviso}", file=sys.stderr)
    if args.salida:
        try:
            Path(args.salida).write_text(texto, encoding="utf-8", newline="\n")
        except OSError as exc:
            print(f"Error: no se pudo escribir {args.salida}: {exc}", file=sys.stderr)
            return 2
        print(f"Comparación escrita en {args.salida}.")
    else:
        sys.stdout.write(texto)
    return 0


if __name__ == "__main__":
    sys.exit(main())
