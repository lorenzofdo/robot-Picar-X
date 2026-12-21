"""Captura guiada de fotos propias del suelo del aula con referencia humana (H3-02).

Por cada foto pide etiqueta (ok/inc), grupo (zona u objeto), objeto, iluminación y distancia,
hace la foto con la misma cámara que ``robotica.dataset_capture`` (importada, inyectable),
la guarda como ``<ok|inc>_<grupo>_<AAAAMMDDTHHMMSS>_<nn>.jpg`` y añade la fila a
``referencia_humana.csv`` (el formato que lee ``tools/validar_modelo_escenas.py``).

NO ejecuta el modelo: la etiqueta humana se decide antes de ver su salida.
Un grupo no puede estar a la vez en ``entrenamiento`` y ``validacion``: el CSV del otro
conjunto se busca en ``<salida>/../<otro conjunto>/referencia_humana.csv``.
Usa alias, nunca nombres reales. No fotografíes personas ni caras.
"""
from __future__ import annotations

import argparse
import csv
import os
import shutil
import sys
import time
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Callable, Sequence

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from robotica.dataset_capture import (  # noqa: E402
    DEFAULT_RESOLUTION, PEOPLE_WARNING, CaptureError, capture_jpeg, validate_group)
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES  # noqa: E402

CSV_NAME = "referencia_humana.csv"
COLUMNS = ("id", "archivo", "etiqueta_humana", "objeto", "iluminacion", "distancia_cm", "autor_alias",
           "opinion_api", "clase")
WASTE_ONLY = tuple(c for c in WASTE_CLASSES if c != CLEAN_CLASS)
CONJUNTOS = ("entrenamiento", "validacion")
ILUMINACIONES = ("normal", "penumbra", "contraluz")
DISTANCIAS = (20, 30, 40)
PREFIJO = {"ok": "OK", "inc": "INCIDENCIA"}
NO_OBJECT = "ninguno"
MIN_SHARE_NON_NORMAL = 0.25
# conjunto -> (min fotos OK, min zonas OK, min fotos INC, min objetos INC)
PROTOCOLO = {"entrenamiento": (40, 4, 60, 5), "validacion": (20, 3, 20, 5)}
ALIAS_PATTERN = "[a-z0-9_-]{1,32}"


def other_set(conjunto: str) -> str:
    return CONJUNTOS[1 - CONJUNTOS.index(conjunto)]


def read_rows(csv_path: Path) -> list[dict]:
    path = Path(csv_path)
    if not path.is_file():
        return []
    with path.open(newline="", encoding="utf-8-sig") as handle:
        return list(csv.DictReader(handle))


def group_of_row(row: dict) -> str:
    """Grupo = segundo campo del nombre `<ok|inc>_<grupo>_<fecha>_<nn>.jpg`."""
    parts = (row.get("archivo") or "").split("_")
    return parts[1] if len(parts) >= 4 else ""


def append_row(csv_path: Path, row: Sequence) -> None:
    """Añade una fila (cabecera si el fichero es nuevo) y fuerza flush+fsync."""
    path = Path(csv_path)
    new = not path.is_file() or path.stat().st_size == 0
    with path.open("a", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        if new:
            writer.writerow(COLUMNS)
        writer.writerow(row)
        handle.flush()
        os.fsync(handle.fileno())


def next_id(rows: Sequence[dict]) -> int:
    ids = [int(r["id"]) for r in rows if str(r.get("id", "")).strip().isdigit()]
    return max(ids, default=0) + 1


def next_name(folder: Path, prefix: str, group: str, moment: datetime) -> str:
    stamp = moment.strftime("%Y%m%dT%H%M%S")
    base = f"{prefix}_{group}_{stamp}_"
    taken = sum(1 for p in Path(folder).glob(f"{base}*.jpg"))
    return f"{base}{taken + 1:02d}.jpg"


def groups_of(rows: Sequence[dict]) -> set[str]:
    return {g for g in (group_of_row(r) for r in rows) if g}


def check_group_free(group: str, conjunto: str, folder: Path) -> None:
    other = other_set(conjunto)
    used = groups_of(read_rows(Path(folder).parent / other / CSV_NAME))
    if group in used:
        raise ValueError(f"el grupo {group!r} ya se usó en {other}; no puede compartirse entre conjuntos")


# ---------------------------------------------------------------- resumen
def _bucket(rows: Sequence[dict]) -> dict:
    ok = [r for r in rows if r["etiqueta_humana"] == "OK"]
    inc = [r for r in rows if r["etiqueta_humana"] == "INCIDENCIA"]
    return {
        "total": len(rows), "ok": len(ok), "inc": len(inc),
        "grupos_ok": Counter(group_of_row(r) for r in ok),
        "grupos_inc": Counter(group_of_row(r) for r in inc),
        "objetos_inc": Counter(r["objeto"].strip().lower() for r in inc),
        "iluminacion": Counter(r["iluminacion"] for r in rows),
        "distancia": Counter(str(r["distancia_cm"]) for r in rows),
    }


def missing_for_protocol(rows: Sequence[dict], conjunto: str) -> list[str]:
    min_ok, min_zonas, min_inc, min_obj = PROTOCOLO[conjunto]
    b = _bucket(rows)
    out: list[str] = []
    if b["ok"] < min_ok:
        out.append(f"faltan {min_ok - b['ok']} OK de {conjunto}")
    if len([g for g in b["grupos_ok"] if g]) < min_zonas:
        out.append(f"solo {len(b['grupos_ok'])} zonas OK, se piden >={min_zonas}")
    if b["inc"] < min_inc:
        out.append(f"faltan {min_inc - b['inc']} INC de {conjunto}")
    if len(b["objetos_inc"]) < min_obj:
        out.append(f"solo {len(b['objetos_inc'])} objetos INC, se piden >={min_obj}")
    total = b["total"]
    if total:
        for cond in ("penumbra", "contraluz"):
            if b["iluminacion"][cond] < MIN_SHARE_NON_NORMAL * total:
                out.append(f"iluminacion {cond}: {b['iluminacion'][cond]} de {total} (se piden >=25 %)")
        for dist in DISTANCIAS:
            if b["distancia"][str(dist)] == 0:
                out.append(f"ninguna foto a {dist} cm")
    else:
        out.append("sin fotos")
    return out


def _fmt(counter: Counter) -> str:
    return ", ".join(f"{k}={v}" for k, v in sorted(counter.items())) or "-"


def summary_text(folder: Path, conjunto: str) -> str:
    folder = Path(folder)
    sets = {conjunto: read_rows(folder / CSV_NAME),
            other_set(conjunto): read_rows(folder.parent / other_set(conjunto) / CSV_NAME)}
    lines: list[str] = []
    for name in CONJUNTOS:
        rows = sets[name]
        b = _bucket(rows)
        lines += [f"== {name}: {b['total']} fotos (OK {b['ok']}, INC {b['inc']}) ==",
                  f"  grupos OK: {_fmt(b['grupos_ok'])}", f"  grupos INC: {_fmt(b['grupos_inc'])}",
                  f"  objetos INC: {_fmt(b['objetos_inc'])}", f"  iluminacion: {_fmt(b['iluminacion'])}",
                  f"  distancia_cm: {_fmt(b['distancia'])}"]
        gaps = missing_for_protocol(rows, name)
        lines.append("  protocolo: " + ("COMPLETO" if not gaps else "; ".join(gaps)))
    shared = groups_of(sets["entrenamiento"]) & groups_of(sets["validacion"])
    if shared:
        lines.append("ERROR: grupos compartidos entre conjuntos: " + ", ".join(sorted(shared)))
    return "\n".join(lines)


# ---------------------------------------------------------------- bucle
def _ask(prompt: str, parse: Callable[[str], object], input_fn, out) -> object:
    while True:
        text = input_fn(prompt).strip().lower()
        if text in ("q", "fin"):
            raise EOFError
        try:
            return parse(text)
        except ValueError as error:
            out(f"  {error}")


def _choice(options: Sequence[str]) -> Callable[[str], str]:
    def parse(text: str) -> str:
        if text not in options:
            raise ValueError("usa una de: " + "/".join(options))
        return text
    return parse


def _distance(text: str) -> int:
    if text not in {str(d) for d in DISTANCIAS}:
        raise ValueError("usa una de: " + "/".join(map(str, DISTANCIAS)))
    return int(text)


def _clase(text: str) -> str:
    if text not in WASTE_ONLY:
        raise ValueError("clase no valida; usa una de: " + "/".join(WASTE_ONLY))
    return text


def _object(text: str) -> str:
    if not text or len(text) > 60 or "," in text or '"' in text:
        raise ValueError("objeto obligatorio en INC (sin comas ni comillas, max 60 caracteres)")
    return text


def capture_one(folder: Path, conjunto: str, author: str, *, capturer, input_fn, out, now, resolution) -> Path:
    """Una ronda: pregunta, captura, guarda y anota. Devuelve la ruta de la foto."""
    label = _ask("Etiqueta humana (ok/inc, q para salir): ", _choice(tuple(PREFIJO)), input_fn, out)
    group = _ask("Grupo (zona u objeto, [a-z0-9-]): ", validate_group, input_fn, out)
    check_group_free(group, conjunto, folder)  # ValueError -> la llamada repite
    if label == "ok":
        obj, clase = NO_OBJECT, CLEAN_CLASS
    else:
        obj = _ask("Objeto (obligatorio): ", _object, input_fn, out)
        clase = _ask(f"Clase ({'/'.join(WASTE_ONLY)}): ", _clase, input_fn, out)
    light = _ask("Iluminacion (normal/penumbra/contraluz): ", _choice(ILUMINACIONES), input_fn, out)
    dist = _ask("Distancia cm (20/30/40): ", _distance, input_fn, out)
    folder.mkdir(parents=True, exist_ok=True)
    csv_path = folder / CSV_NAME
    rows = read_rows(csv_path)
    name = next_name(folder, label, group, now())
    target = folder / name
    capturer(target, *resolution)
    append_row(csv_path, (next_id(rows), name, PREFIJO[label], obj, light, dist, author, "", clase))
    out(f"  guardada {name} (etiqueta {PREFIJO[label]}); modelo NO ejecutado.")
    return target


def run_session(folder: Path, conjunto: str, author: str, *, capturer, input_fn, out, now, resolution) -> int:
    count = 0
    out(PEOPLE_WARNING)
    out("Etiqueta primero, modelo despues. Robot DETENIDO. 'q' en cualquier pregunta termina.")
    while True:
        try:
            capture_one(folder, conjunto, author, capturer=capturer, input_fn=input_fn, out=out, now=now,
                        resolution=resolution)
            count += 1
        except (EOFError, KeyboardInterrupt):
            break
        except ValueError as error:
            out(f"  {error}")
        except CaptureError as error:
            out(f"  FALLO de captura (no se anota la fila): {error}")
    out(f"{count} fotos en esta sesion.")
    out(summary_text(folder, conjunto))
    return 0


def export_dataset(folder: Path, dest: Path, out: Callable[[str], None]) -> int:
    """COPIA las fotos a dest/<clase>/<clase>_<grupo>_<resto>.jpg (formato de train_mobilenet); sin sobrescribir."""
    copied: Counter = Counter()
    skipped = 0
    for row in read_rows(Path(folder) / CSV_NAME):
        parts = row["archivo"].split("_", 2)
        clase = (row.get("clase") or "").strip() or (CLEAN_CLASS if row["etiqueta_humana"] == "OK" else "")
        source = Path(folder) / row["archivo"]
        if clase not in WASTE_CLASSES or len(parts) != 3 or not source.is_file():
            out(f"  omitida (sin clase valida o sin foto): {row['archivo']}")
            skipped += 1
            continue
        target = Path(dest) / clase / f"{clase}_{parts[1]}_{parts[2]}"
        target.parent.mkdir(parents=True, exist_ok=True)
        try:
            with source.open("rb") as src, target.open("xb") as dst:
                shutil.copyfileobj(src, dst)
        except FileExistsError:
            skipped += 1
            continue
        copied[clase] += 1
    for clase, n in sorted(copied.items()):
        out(f"  {clase}: {n}")
    out(f"copiadas: {sum(copied.values())}; omitidas: {skipped}")
    return 0


def _export_command(args, out: Callable[[str], None]) -> int:
    if args.conjunto != "entrenamiento":
        out("Error: solo se exporta 'entrenamiento'; validacion no debe contaminar el reentrenamiento.")
        return 2
    gaps = missing_for_protocol(read_rows(args.salida / CSV_NAME), args.conjunto)
    if gaps and not args.forzar:
        out("Error: protocolo de entrenamiento incompleto; no se exporta (usa --forzar bajo tu responsabilidad):")
        for gap in gaps:
            out(f"  - {gap}")
        return 2
    if gaps:
        out("AVISO: --forzar con el protocolo incompleto; el modelo resultante NO cumple el protocolo del H3: "
            + "; ".join(gaps))
    return export_dataset(args.salida, args.exportar_dataset, out)


def verify_folder(folder: Path, conjunto: str, out: Callable[[str], None]) -> int:
    """Cada fila tiene su foto y ningun grupo esta a la vez en entrenamiento y validacion."""
    folder = Path(folder)
    rows = read_rows(folder / CSV_NAME)
    problems = [f"foto ausente: {r['archivo']}" for r in rows if not (folder / r["archivo"]).is_file()]
    if not rows:
        problems.append(f"sin filas en {folder / CSV_NAME}")
    other = read_rows(folder.parent / other_set(conjunto) / CSV_NAME)
    shared = groups_of(rows) & groups_of(other)
    if shared:
        problems.append("grupos compartidos con " + other_set(conjunto) + ": " + ", ".join(sorted(shared)))
    for problem in problems:
        out(f"  ERROR: {problem}")
    out(f"verificacion {conjunto}: {'CORRECTA' if not problems else 'CON ERRORES'} ({len(rows)} filas)")
    return 1 if problems else 0


def _alias(text: str) -> str:
    import re
    if not re.fullmatch(ALIAS_PATTERN, text.strip().lower()):
        raise argparse.ArgumentTypeError("el alias debe cumplir [a-z0-9_-]{1,32} (sin nombres reales)")
    return text.strip().lower()


def main(argv: Sequence[str] | None = None, *, capturer=capture_jpeg, input_fn: Callable[[str], str] = input,
         out: Callable[[str], None] = print, now: Callable[[], datetime] = datetime.now) -> int:
    p = argparse.ArgumentParser(description="Captura guiada de escenas con referencia humana.")
    p.add_argument("--conjunto", choices=CONJUNTOS, required=True)
    p.add_argument("--salida", type=Path, required=True,
                   help="carpeta del conjunto (el otro conjunto se busca en ../<otro>)")
    p.add_argument("--autor", type=_alias, help="alias del autor (no nombres reales)")
    p.add_argument("--resumen", action="store_true", help="cuenta lo capturado y lo que falta; no captura")
    p.add_argument("--exportar-dataset", type=Path, metavar="DIR",
                   help="copia las fotos de ENTRENAMIENTO a DIR/<clase>/ para train_mobilenet.py")
    p.add_argument("--forzar", action="store_true",
                   help="exporta aunque el protocolo de entrenamiento este incompleto (con aviso)")
    p.add_argument("--verificar", action="store_true",
                   help="comprueba que cada fila tiene su foto y que no hay grupos compartidos; no captura")
    args = p.parse_args(argv)
    if args.exportar_dataset:
        return _export_command(args, out)
    if args.verificar:
        return verify_folder(args.salida, args.conjunto, out)
    if args.resumen:
        out(summary_text(args.salida, args.conjunto))
        return 0
    if not args.autor:
        out("Error: --autor es obligatorio (alias).")
        return 2
    try:
        return run_session(args.salida, args.conjunto, args.autor, capturer=capturer, input_fn=input_fn,
                           out=out, now=now, resolution=DEFAULT_RESOLUTION)
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
