#!/usr/bin/env python3
"""Registro manual de mediciones de los ensayos con el robot (sin tocar hardware).

Subcomandos:
  nuevo     abre una tanda y pide repeticiones de forma interactiva
  anotar    añade una fila sin interacción
  resumen   n, media, mínimo, máximo (o recuento) por ensayo, con avisos
  markdown  tabla lista para pegar en docs/pruebas.md

Solo biblioteca estándar. Los CSV se abren siempre en modo append.
Un archivo nuevo se crea con BOM (utf-8-sig) para que Excel muestre bien las tildes;
al leer se acepta con o sin BOM. El número de repetición es max(previas)+1 por ensayo
y unidad: si dos personas anotan a la vez en el mismo CSV puede repetirse (no hay bloqueo).
"""

from __future__ import annotations

import argparse
import csv
import math
import re
import subprocess
import sys
from dataclasses import dataclass
from datetime import date, datetime, timezone
from pathlib import Path
from typing import Mapping, Sequence

CABECERA = (
    "fecha_hora_utc",
    "ensayo",
    "repeticion",
    "valor",
    "unidad",
    "persona",
    "commit",
    "bateria_v",
    "video",
    "notas",
)
MAX_NOMBRE = 60
MAX_TEXTO = 300
MAX_BATERIA_V = 30.0
PREFIJOS_PELIGROSOS = ("=", "+", "-", "@")
UNIDAD_SINO = "SI/NO"
UNIDAD_LOHI = "lo/hi"
UNIDAD_PASA = "PASA/NO PASA"
RAIZ_REPO = Path(__file__).resolve().parents[1]
GIT_TIMEOUT_S = 5
RE_COMMIT = re.compile(r"^[0-9a-fA-F]{4,40}$")


@dataclass(frozen=True)
class Ensayo:
    tipo: str  # "num", "sino", "lohi" o "pasa"
    unidades: tuple[str, ...]
    rangos: Mapping[str, tuple[float, float]]
    objetivos: Mapping[str, tuple[str, float | str]]  # unidad -> (operador, valor)
    repeticiones: int
    ayuda: str


ENSAYOS: Mapping[str, Ensayo] = {
    "latencia_tecla": Ensayo("num", ("ms",), {"ms": (0, 60000)}, {}, 5, "Latencia de la tecla de parada"),
    "latencia_parada_movil": Ensayo("num", ("ms",), {"ms": (0, 60000)}, {}, 5, "Latencia de la PARADA desde el movil"),
    "latencia_boton_usr": Ensayo("num", ("ms",), {"ms": (0, 60000)}, {}, 5, "Latencia del boton USR de la HAT"),
    "perdida_enlace": Ensayo(
        "num", ("ms",), {"ms": (0, 600000)}, {"ms": ("<=", 1000)}, 5,
        "Ms desde que se CORTA el enlace del panel hasta que los motores paran (objetivo <=1000 ms: el latido caduca a 0,5 s)"
    ),
    "b1_python_muerto": Ensayo(
        "sino", (UNIDAD_SINO,), {}, {}, 5,
        "B1 Python muerto: SI = los motores se paran (lo esperado es NO: por eso existe el supervisor)"
    ),
    "b2_reset_mcu": Ensayo(
        "sino", (UNIDAD_SINO,), {}, {UNIDAD_SINO: ("=", "SI")}, 5, "B2 reset del MCU: SI = los motores se paran"
    ),
    "b3_reset_mantenido": Ensayo(
        "sino", (UNIDAD_SINO,), {}, {UNIDAD_SINO: ("=", "SI")}, 5, "B3 reset mantenido: SI = siguen parados"
    ),
    "distancia_frenado": Ensayo(
        "num", ("cm",), {"cm": (-500, 500)}, {"cm": (">=", 10)}, 10,
        "Margen de frenado en cm SOBRE EL UMBRAL de parada, no la distancia a la caja "
        "(>=10; negativo = frena por debajo del umbral). La distancia real a la caja es distancia_parada",
    ),
    "distancia_parada": Ensayo(
        "num", ("cm",), {"cm": (0, 500)}, {"cm": (">=", 10)}, 10,
        "Distancia en cm del robot YA PARADO a la caja, medida con regla (objetivo >=10)",
    ),
    "altura_camara": Ensayo(
        "num", ("cm",), {"cm": (0, 100)}, {}, 3, "Altura de la camara sobre el suelo en cm (0-100)"
    ),
    "reanudacion": Ensayo("num", ("s",), {"s": (0, 600)}, {}, 5, "Tiempo de reanudacion al retirar el bloque"),
    "linea_perdida": Ensayo(
        "num", ("cm", "ms"), {"cm": (0, 1000), "ms": (0, 60000)}, {"ms": ("<=", 500)}, 5,
        "Linea perdida: cm recorridos y ms hasta bloqueo (<=500 ms)",
    ),
    **{
        f"l{n}": Ensayo(
            "pasa", (UNIDAD_PASA,), {}, {UNIDAD_PASA: ("=", "PASA")}, 1,
            f"Banco de linea L{n}: PASA o NO PASA",
        )
        for n in range(1, 9)
    },
    "polaridad_usr": Ensayo("lohi", (UNIDAD_LOHI,), {}, {}, 5, "Polaridad del boton USR (lo/hi)"),
    "oscuridad": Ensayo(
        "sino", (UNIDAD_SINO,), {}, {UNIDAD_SINO: ("=", "SI")}, 3,
        "Oscuridad: SI = el panel avisa POCA LUZ y la decision es INCIDENCIA IMAGEN_OSCURA",
    ),
    "rampa_potencia": Ensayo(
        "num", ("pct",), {"pct": (30, 50)}, {}, 3, "Menor potencia (40/45/50 %) con la que el robot sube la rampa"
    ),
    "rampa_subida": Ensayo("num", ("s",), {"s": (0, 10)}, {}, 3, "Segundos que tarda en subir la rampa entera"),
}


class ErrorMedicion(ValueError):
    """Entrada no válida; el mensaje se muestra tal cual al usuario."""


# --------------------------------------------------------------------------- validación

def validar_texto(nombre: str, texto: str | None, *, obligatorio: bool, maximo: int) -> str:
    limpio = (texto or "").strip()
    if not limpio:
        if obligatorio:
            raise ErrorMedicion(f"{nombre} no puede estar vacío.")
        return ""
    if len(limpio) > maximo:
        raise ErrorMedicion(f"{nombre} supera {maximo} caracteres.")
    if any(ord(c) < 32 or ord(c) == 127 for c in limpio):
        raise ErrorMedicion(f"{nombre} contiene caracteres de control.")
    return limpio


def validar_ensayo(nombre: str) -> Ensayo:
    ensayo = ENSAYOS.get(nombre)
    if ensayo is None:
        raise ErrorMedicion(f"Ensayo desconocido: {nombre!r}. Válidos: {', '.join(ENSAYOS)}.")
    return ensayo


def formatear_numero(valor: float) -> str:
    texto = f"{valor:.3f}".rstrip("0").rstrip(".")
    return "0" if texto in ("", "-0") else texto


def validar_valor(ensayo: Ensayo, unidad: str, texto: str) -> str:
    """Devuelve el valor normalizado para el CSV."""
    texto = (texto or "").strip()
    if ensayo.tipo == "sino":
        normal = texto.upper().replace("Í", "I")
        if normal not in ("SI", "NO"):
            raise ErrorMedicion(f"Valor {texto!r} no válido: use SI o NO.")
        return normal
    if ensayo.tipo == "pasa":
        normal = " ".join(texto.upper().replace("_", " ").split())
        if normal not in ("PASA", "NO PASA"):
            raise ErrorMedicion(f"Valor {texto!r} no válido: use PASA o NO PASA.")
        return normal
    if ensayo.tipo == "lohi":
        if texto.lower() not in ("lo", "hi"):
            raise ErrorMedicion(f"Valor {texto!r} no válido: use lo o hi.")
        return texto.lower()
    try:
        numero = float(texto.replace(",", "."))
    except ValueError:
        raise ErrorMedicion(f"Valor {texto!r} no es un número.") from None
    if not math.isfinite(numero):
        raise ErrorMedicion("El valor debe ser un número finito.")
    minimo, maximo = ensayo.rangos[unidad]
    if not minimo <= numero <= maximo:
        raise ErrorMedicion(f"Valor {texto} fuera de rango para {unidad}: {minimo:g} a {maximo:g}.")
    return formatear_numero(numero)


def resolver_unidad(ensayo: Ensayo, unidad: str | None) -> str:
    if not unidad:
        return ensayo.unidades[0]
    if unidad not in ensayo.unidades:
        raise ErrorMedicion(f"Unidad {unidad!r} no válida para este ensayo: use {' o '.join(ensayo.unidades)}.")
    return unidad


def validar_bateria(texto: str | None) -> str:
    if texto is None or str(texto).strip() == "":
        return ""
    try:
        voltios = float(str(texto).strip().replace(",", "."))
    except ValueError:
        raise ErrorMedicion(f"bateria_v {texto!r} no es un número.") from None
    if not math.isfinite(voltios) or not 0 < voltios <= MAX_BATERIA_V:
        raise ErrorMedicion(f"bateria_v debe estar entre 0 y {MAX_BATERIA_V:g} V.")
    return formatear_numero(voltios)


def validar_commit(texto: str | None) -> str:
    limpio = (texto or "").strip()
    if limpio and not RE_COMMIT.match(limpio):
        raise ErrorMedicion("commit debe ser un SHA hexadecimal de 4 a 40 caracteres.")
    return limpio


def obtener_commit() -> str:
    """SHA corto de HEAD del repo del robot, o cadena vacía si no se puede."""
    try:
        res = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=RAIZ_REPO, capture_output=True, text=True, timeout=GIT_TIMEOUT_S, check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return ""
    sha = res.stdout.strip()
    return sha if res.returncode == 0 and RE_COMMIT.match(sha) else ""


# --------------------------------------------------------------------------- CSV

def proteger_celda(texto: str) -> str:
    """Evita la inyección de fórmulas en hojas de cálculo."""
    return "'" + texto if texto.startswith(PREFIJOS_PELIGROSOS) else texto


def desproteger_celda(texto: str) -> str:
    if texto.startswith("'") and texto[1:].startswith(PREFIJOS_PELIGROSOS):
        return texto[1:]
    return texto


def archivo_por_defecto() -> Path:
    return Path(f"mediciones_{date.today():%Y-%m-%d}.csv")


def leer_filas(ruta: Path) -> list[dict[str, str]]:
    if ruta.is_dir():
        raise ErrorMedicion(f"{ruta} es un directorio.")
    if not ruta.exists():
        raise ErrorMedicion(f"No existe el archivo {ruta}.")
    try:
        with ruta.open("r", newline="", encoding="utf-8-sig") as fh:
            lector = csv.DictReader(fh)
            campos = tuple(lector.fieldnames or ())
            if len(campos) == 1 and ";" in campos[0]:
                raise ErrorMedicion(
                    f"{ruta} parece guardado con separador ';' desde Excel: vuelve a exportar con comas."
                )
            if campos != CABECERA:
                raise ErrorMedicion(f"{ruta} no tiene la cabecera esperada: {','.join(CABECERA)}.")
            return [{k: (v or "") for k, v in fila.items() if k is not None} for fila in lector]
    except (OSError, UnicodeDecodeError, csv.Error) as exc:
        raise ErrorMedicion(f"No se pudo leer {ruta}: {exc}") from exc


def _filas_si_existe(ruta: Path) -> list[dict[str, str]]:
    if ruta.is_dir():
        raise ErrorMedicion(f"{ruta} es un directorio.")
    if not ruta.exists() or ruta.stat().st_size == 0:
        return []
    return leer_filas(ruta)


def _falta_salto_final(ruta: Path) -> bool:
    if not ruta.exists() or ruta.stat().st_size == 0:
        return False
    with ruta.open("rb") as fh:
        fh.seek(-1, 2)
        return fh.read(1) not in (b"\n", b"\r")


def registrar(
    ruta: Path, ensayo_nombre: str, persona: str, valor: str, unidad: str | None = None,
    *, commit: str = "", bateria_v: str | None = None, video: str | None = None,
    notas: str | None = None, ahora: datetime | None = None,
) -> int:
    """Valida y añade una fila. Devuelve el número de repetición asignado."""
    ensayo = validar_ensayo(ensayo_nombre)
    unidad_ok = resolver_unidad(ensayo, unidad)
    valor_ok = validar_valor(ensayo, unidad_ok, valor)
    persona_ok = validar_texto("persona", persona, obligatorio=True, maximo=MAX_NOMBRE)
    video_ok = validar_texto("video", video, obligatorio=False, maximo=MAX_NOMBRE * 3)
    notas_ok = validar_texto("notas", notas, obligatorio=False, maximo=MAX_TEXTO)
    commit_ok = validar_commit(commit)
    bateria_ok = validar_bateria(bateria_v)

    previas = _filas_si_existe(ruta)
    # max(previas)+1 (no el recuento): tolera filas borradas a mano. Dos personas anotando a la vez
    # pueden obtener el mismo número; se documenta y no se bloquea.
    repeticion = 1 + max(
        (int(f["repeticion"]) for f in previas
         if f["ensayo"] == ensayo_nombre and f["unidad"] == unidad_ok and f["repeticion"].strip().isdigit()),
        default=0,
    )
    marca = (ahora or datetime.now(timezone.utc)).strftime("%Y-%m-%dT%H:%M:%SZ")
    fila = [
        marca, ensayo_nombre, str(repeticion), valor_ok, unidad_ok,
        proteger_celda(persona_ok), commit_ok, bateria_ok, proteger_celda(video_ok), proteger_celda(notas_ok),
    ]
    try:
        archivo_nuevo = not ruta.exists() or ruta.stat().st_size == 0
        reparar = _falta_salto_final(ruta)
        # BOM solo al crear; en append no se vuelve a escribir.
        with ruta.open("a", newline="", encoding="utf-8-sig" if archivo_nuevo else "utf-8") as fh:
            if reparar:
                fh.write("\n")
            escritor = csv.writer(fh, lineterminator="\n")
            if archivo_nuevo:
                escritor.writerow(CABECERA)
            escritor.writerow(fila)
    except OSError as exc:
        raise ErrorMedicion(f"No se pudo escribir en {ruta}: {exc}") from exc
    return repeticion


# --------------------------------------------------------------------------- resumen

@dataclass(frozen=True)
class Resumen:
    ensayo: str
    unidad: str
    n: int
    media: float | None
    minimo: float | None
    maximo: float | None
    recuento: Mapping[str, int]
    objetivo: str
    incumple: bool
    recomendadas: int | None
    invalidos: int = 0


def _objetivo_texto(ensayo: Ensayo | None, unidad: str) -> tuple[str, tuple[str, float | str] | None]:
    obj = ensayo.objetivos.get(unidad) if ensayo else None
    if obj is None:
        return "", None
    return f"{obj[0]}{obj[1]} {'' if obj[0] == '=' else unidad}".strip(), obj


def resumir(filas: Sequence[Mapping[str, str]]) -> list[Resumen]:
    grupos: dict[tuple[str, str], list[str]] = {}
    for fila in filas:
        grupos.setdefault((fila["ensayo"], fila["unidad"]), []).append(fila["valor"])
    salida: list[Resumen] = []
    for (nombre, unidad), valores in grupos.items():
        ensayo = ENSAYOS.get(nombre)
        texto_obj, obj = _objetivo_texto(ensayo, unidad)
        recomendadas = ensayo.repeticiones if ensayo else None
        if ensayo is not None and ensayo.tipo == "num" or (ensayo is None and _son_numeros(valores)):
            nums = [float(v) for v in valores if _es_numero(v)]
            invalidos = len(valores) - len(nums)
            incumple = bool(obj and nums and (
                (obj[0] == "<=" and max(nums) > float(obj[1])) or (obj[0] == ">=" and min(nums) < float(obj[1]))
            ))
            salida.append(Resumen(
                nombre, unidad, len(nums), (sum(nums) / len(nums)) if nums else None,
                min(nums) if nums else None, max(nums) if nums else None, {}, texto_obj, incumple, recomendadas,
                invalidos,
            ))
        else:
            recuento: dict[str, int] = {}
            for v in valores:
                recuento[v] = recuento.get(v, 0) + 1
            incumple = bool(obj and any(v != obj[1] for v in valores))
            salida.append(Resumen(nombre, unidad, len(valores), None, None, None, recuento, texto_obj, incumple, recomendadas))
    return salida


def _es_numero(texto: str) -> bool:
    try:
        return math.isfinite(float(texto))
    except ValueError:
        return False


def _son_numeros(valores: Sequence[str]) -> bool:
    return all(_es_numero(v) for v in valores)


def _aviso_invalidos(r: Resumen) -> str:
    return f"{r.invalidos} valores no válidos" if r.invalidos else ""


def _resultado_texto(r: Resumen) -> str:
    if r.recuento:
        return ", ".join(f"{k}={v}" for k, v in sorted(r.recuento.items()))
    if r.media is None:
        return "sin datos numéricos"
    return f"media={formatear_numero(r.media)} min={formatear_numero(r.minimo or 0)} max={formatear_numero(r.maximo or 0)}"


def formatear_resumen(resumenes: Sequence[Resumen]) -> str:
    lineas: list[str] = []
    for r in resumenes:
        linea = f"{r.ensayo} [{r.unidad}]: n={r.n} {_resultado_texto(r)}"
        if r.objetivo:
            linea += f" | objetivo {r.objetivo}"
        if r.incumple:
            linea += " | OBJETIVO NO CUMPLIDO"
        if r.invalidos:
            linea += f" | AVISO: {_aviso_invalidos(r)} | REVISAR"
        if r.recomendadas and r.n < r.recomendadas:
            linea += f" | AVISO: n={r.n} < {r.recomendadas} repeticiones recomendadas"
        lineas.append(linea)
    return "\n".join(lineas)


def _sufijo_aviso(r: Resumen) -> str:
    return f" ({_aviso_invalidos(r)})" if r.invalidos else ""


def formatear_markdown(filas: Sequence[Mapping[str, str]]) -> str:
    resumenes = resumir(filas)
    cabecera = ["| Ensayo | Unidad | n | Resultado | Objetivo | Estado |", "|---|---|---|---|---|---|"]
    cuerpo = []
    for r in resumenes:
        if r.invalidos:
            estado = "REVISAR"
        else:
            estado = "NO CUMPLIDO" if r.incumple else ("cumplido" if r.objetivo else "-")
        if r.recomendadas and r.n < r.recomendadas:
            estado += f" (n<{r.recomendadas})"
        cuerpo.append(
            f"| {r.ensayo} | {r.unidad} | {r.n} | {_resultado_texto(r)}{_sufijo_aviso(r)} | {r.objetivo or '-'} | {estado} |"
        )
    fechas = sorted(f["fecha_hora_utc"][:10] for f in filas if f["fecha_hora_utc"])
    personas = sorted({desproteger_celda(f["persona"]) for f in filas if f["persona"]})
    if not fechas:
        cuando = "Medido en fecha desconocida"
    elif fechas[0] == fechas[-1]:
        cuando = f"Medido el {fechas[0]}"
    else:
        cuando = f"Medido del {fechas[0]} al {fechas[-1]}"
    nota = f"{cuando} por {', '.join(personas) or 'persona desconocida'}."
    return "\n".join(cabecera + cuerpo + ["", nota])


# --------------------------------------------------------------------------- CLI

def _comando_anotar(args: argparse.Namespace) -> int:
    commit = args.commit if args.commit is not None else obtener_commit()
    rep = registrar(
        Path(args.archivo), args.ensayo, args.persona, args.valor, args.unidad,
        commit=commit, bateria_v=args.bateria_v, video=args.video, notas=args.notas,
    )
    print(f"Anotado {args.ensayo} repetición {rep} en {args.archivo}.")
    return 0


def _comando_nuevo(args: argparse.Namespace) -> int:
    ensayo = validar_ensayo(args.ensayo)
    validar_texto("persona", args.persona, obligatorio=True, maximo=MAX_NOMBRE)
    commit = args.commit if args.commit is not None else obtener_commit()
    validar_commit(commit)
    validar_bateria(args.bateria_v)
    validar_texto("notas", args.notas, obligatorio=False, maximo=MAX_TEXTO)
    print(f"{args.ensayo}: {ensayo.ayuda}. Una línea vacía termina.")
    total = 0
    while True:
        valores: list[tuple[str, str]] = []
        for unidad in ensayo.unidades:
            texto = _pedir_valor(ensayo, unidad, args.ensayo)
            if texto is None:
                break
            valores.append((unidad, texto))
        if len(valores) < len(ensayo.unidades):
            break
        for unidad, texto in valores:
            registrar(
                Path(args.archivo), args.ensayo, args.persona, texto, unidad,
                commit=commit, bateria_v=args.bateria_v, notas=args.notas,
            )
        total += 1
    print(f"{total} repetición(es) guardadas en {args.archivo}.")
    return 0


def _pedir_valor(ensayo: Ensayo, unidad: str, nombre: str) -> str | None:
    while True:
        try:
            texto = input(f"{nombre} valor ({unidad}): ").strip()
        except EOFError:
            return None
        if not texto:
            return None
        try:
            validar_valor(ensayo, unidad, texto)
        except ErrorMedicion as exc:
            print(f"Error: {exc}", file=sys.stderr)
            continue
        return texto


def _comando_resumen(args: argparse.Namespace) -> int:
    filas = leer_filas(Path(args.archivo))
    print(formatear_resumen(resumir(filas)) if filas else "Sin mediciones.")
    return 0


def _comando_markdown(args: argparse.Namespace) -> int:
    filas = leer_filas(Path(args.archivo))
    if not filas:
        raise ErrorMedicion("El archivo no tiene mediciones.")
    print(formatear_markdown(filas))
    return 0


def construir_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Registro manual de mediciones de ensayos del robot.",
        epilog="La repetición es max(previas)+1 por ensayo y unidad; si dos personas anotan a la vez "
        "en el mismo CSV puede repetirse (sin bloqueo): usa un archivo por persona.",
    )
    sub = parser.add_subparsers(dest="comando", required=True)
    defecto = str(archivo_por_defecto())
    for nombre, ayuda, func in (
        ("nuevo", "pide repeticiones de forma interactiva", _comando_nuevo),
        ("anotar", "añade una fila sin interacción", _comando_anotar),
    ):
        p = sub.add_parser(nombre, help=ayuda)
        p.add_argument("--ensayo", required=True, help="tipo: " + ", ".join(ENSAYOS))
        p.add_argument("--persona", required=True)
        p.add_argument("--commit", default=None, help="SHA; por defecto git rev-parse --short HEAD")
        p.add_argument("--bateria-v", dest="bateria_v", default=None)
        p.add_argument("--notas", default=None)
        p.add_argument("--archivo", default=defecto, help=f"CSV (por defecto {defecto})")
        if nombre == "anotar":
            p.add_argument("--valor", required=True)
            p.add_argument("--unidad", default=None)
            p.add_argument("--video", default=None)
        p.set_defaults(func=func)
    for nombre, func in (("resumen", _comando_resumen), ("markdown", _comando_markdown)):
        p = sub.add_parser(nombre)
        p.add_argument("--archivo", default=defecto)
        p.set_defaults(func=func)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = construir_parser().parse_args(argv)
    try:
        return args.func(args)
    except ErrorMedicion as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
