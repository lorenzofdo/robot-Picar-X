"""Prepara el dataset v2 (base + fotos propias) y lanza el reentrenamiento.

SE EJECUTA EN EL PORTÁTIL: en la Pi no hay TensorFlow ni hace falta. Es lo que llama
``scripts/reentrenar_modelo.sh``.

    python tools/preparar_dataset_v2.py --base dataset --propias validacion_real/entrenamiento \\
        --salida modelos/v2

Crea ``--salida`` NUEVA (si existe, se niega; nunca sobrescribe) con:
  dataset/        base + fotos propias exportadas (capturar_escenas --exportar-dataset)
  manifest.json   recuento por clase y grupo, SHA-256 de cada foto y hash del conjunto
  modelo/         salida de ``train_mobilenet.py --semilla 42 --int8``

Aborta (código 2) y no deja nada si: el protocolo de entrenamiento está incompleto, alguna
foto o grupo de ``validacion`` aparece en el dataset, falta ``sin_residuo`` o alguna clase
tiene menos de 2 grupos. ``--propias`` es la carpeta de capturas de entrenamiento
(con ``referencia_humana.csv``); ``--validacion`` por defecto es ``../validacion``.
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
import shutil
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Sequence

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
for _path in (ROOT / "src", TOOLS):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import capturar_escenas as capt  # noqa: E402
import dataset_split as ds  # noqa: E402
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES  # noqa: E402

TRAIN_SCRIPT = TOOLS / "train_mobilenet.py"
SEED = 42
MIN_GROUPS_PER_CLASS = 2
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
LAPTOP_BANNER = ("Este paso se ejecuta en el PORTÁTIL: en la Pi no hay TensorFlow. "
                 "Las fotos se capturan en la Pi; el reentrenamiento, aquí.")


def train_flags(script: Path = TRAIN_SCRIPT) -> set[str]:
    """Flags reales del argparse de train_mobilenet.py (se lee el código, no se importa TensorFlow)."""
    flags: set[str] = set()
    for node in ast.walk(ast.parse(Path(script).read_text(encoding="utf-8"))):
        if isinstance(node, ast.Call) and getattr(node.func, "attr", "") == "add_argument":
            flags.update(a.value for a in node.args
                         if isinstance(a, ast.Constant) and str(a.value).startswith("--"))
    return flags


def build_train_command(dataset: Path, model_out: Path, epochs: int | None, fine_epochs: int | None) -> list[str]:
    command = [sys.executable, str(TRAIN_SCRIPT), "--dataset", str(dataset), "--salida", str(model_out),
               "--semilla", str(SEED), "--int8"]
    if epochs is not None:
        command += ["--epocas", str(epochs)]
    if fine_epochs is not None:
        command += ["--epocas-afinado", str(fine_epochs)]
    return command


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def list_dataset(dataset: Path) -> dict[str, list[Path]]:
    found = {}
    for clase in WASTE_CLASSES:
        folder = Path(dataset) / clase
        files = sorted(p for p in folder.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES) if folder.is_dir() else []
        if files:
            found[clase] = files
    return found


def group_name(clase: str, file_name: str) -> str:
    """Grupo sin el prefijo de clase (el mismo nombre que usa el CSV de capturas)."""
    return ds.group_of(clase, file_name).split(":", 1)[-1]


def check_dataset(dataset: Path, validacion: Path) -> list[str]:
    """Problemas que impiden entrenar (lista vacía = el dataset es válido)."""
    found = list_dataset(dataset)
    problems = []
    if CLEAN_CLASS not in found:
        problems.append(f"falta la clase {CLEAN_CLASS}: sin ella el modelo nunca podría dar OK")
    for clase, files in found.items():
        groups = {group_name(clase, f.name) for f in files}
        if len(groups) < MIN_GROUPS_PER_CLASS:
            problems.append(f"la clase {clase} tiene {len(groups)} grupo(s); se piden >= {MIN_GROUPS_PER_CLASS}")
    return problems + check_validation_isolated(found, validacion)


def check_validation_isolated(found: dict[str, list[Path]], validacion: Path) -> list[str]:
    rows = capt.read_rows(Path(validacion) / capt.CSV_NAME)
    if not rows:
        return [f"no hay referencia_humana.csv con filas en {validacion}: no se puede garantizar la validación"]
    problems, val_hashes = [], {}
    for row in rows:
        photo = Path(validacion) / row["archivo"]
        if not photo.is_file():
            problems.append(f"falta la foto de validación {row['archivo']} en {validacion}")
        else:
            val_hashes[sha256_file(photo)] = row["archivo"]
    trained_groups = {group_name(c, f.name) for c, files in found.items() for f in files}
    for clase, files in found.items():
        for f in files:
            name = val_hashes.get(sha256_file(f))
            if name:
                problems.append(f"la foto de validación {name} está en el dataset ({clase}/{f.name})")
    shared = capt.groups_of(rows) & trained_groups
    if shared:
        problems.append("grupos de validación presentes en el dataset: " + ", ".join(sorted(shared)))
    return problems


def copy_base(base: Path, dataset: Path) -> set[str]:
    """Copia las clases del proyecto de la base (sin sobrescribir). Devuelve las rutas copiadas."""
    copied = set()
    for clase, files in list_dataset(base).items():
        (dataset / clase).mkdir(parents=True, exist_ok=True)
        for source in files:
            with source.open("rb") as src, (dataset / clase / source.name).open("xb") as dst:
                shutil.copyfileobj(src, dst)
            copied.add(f"{clase}/{source.name}")
    return copied


def build_manifest(dataset: Path, base_files: set[str], args) -> dict:
    classes, entries = {}, []
    for clase, files in list_dataset(dataset).items():
        groups: dict[str, int] = {}
        for f in files:
            key = ds.group_of(clase, f.name)
            groups[key] = groups.get(key, 0) + 1
            route = f"{clase}/{f.name}"
            entries.append({"ruta": route, "sha256": sha256_file(f), "clase": clase, "grupo": key,
                            "origen": "base" if route in base_files else "propias"})
        classes[clase] = {"fotos": len(files), "grupos": dict(sorted(groups.items()))}
    lines = sorted(f"{e['ruta']}:{e['sha256']}" for e in entries)
    return {"fecha_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"), "semilla": SEED,
            "base": str(args.base), "propias": str(args.propias), "clases": classes, "archivos": entries,
            "sha256_conjunto": hashlib.sha256("\n".join(lines).encode()).hexdigest()}


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=LAPTOP_BANNER)
    p.add_argument("--base", type=Path, required=True, help="dataset base (carpetas <clase>/)")
    p.add_argument("--propias", type=Path, required=True,
                   help="carpeta de capturas de entrenamiento (con referencia_humana.csv)")
    p.add_argument("--salida", type=Path, required=True, help="carpeta NUEVA de la versión (no se sobrescribe)")
    p.add_argument("--validacion", type=Path, help="carpeta de validación (por defecto ../validacion de --propias)")
    p.add_argument("--epocas", type=int)
    p.add_argument("--epocas-afinado", type=int)
    p.add_argument("--sin-entrenar", action="store_true", help="solo prepara dataset y manifest")
    return p


def _tensorflow_available() -> bool:
    import importlib.util
    return importlib.util.find_spec("tensorflow") is not None


def _run(command: Sequence[str]) -> int:
    return subprocess.run(list(command), check=False).returncode


def _preflight(args, validacion: Path, flags: set[str], has_tensorflow: Callable[[], bool],
               out: Callable[[str], None]) -> bool:
    for path, what in ((args.base, "--base"), (args.propias, "--propias")):
        if not Path(path).is_dir():
            out(f"Error: {what} no es una carpeta: {path}")
            return False
    if args.salida.exists():
        out(f"Error: {args.salida} ya existe; usa una carpeta nueva (no se sobrescribe nada).")
        return False
    unknown = sorted({"--dataset", "--salida", "--semilla", "--int8"} - flags)
    if unknown:
        out("Error: train_mobilenet.py ya no admite " + ", ".join(unknown) + "; revisa su argparse.")
        return False
    gaps = capt.missing_for_protocol(capt.read_rows(args.propias / capt.CSV_NAME), "entrenamiento")
    if gaps:
        out("Error: protocolo de entrenamiento incompleto (missing_for_protocol):")
        for gap in gaps:
            out(f"  - {gap}")
        return False
    missing = [r["archivo"] for r in capt.read_rows(args.propias / capt.CSV_NAME)
               if not (args.propias / r["archivo"]).is_file()]
    if missing:
        out("Error: filas del CSV sin foto: " + ", ".join(missing))
        return False
    if not args.sin_entrenar and not has_tensorflow():
        out("Error: no hay TensorFlow en este equipo. El reentrenamiento se hace en el PORTÁTIL "
            "(pip install -r tools/requirements-train.txt); en la Pi no hay TensorFlow.")
        return False
    return True


def _next_steps(salida: Path) -> list[str]:
    return ["Siguiente (D2, en la Pi, con las fotos de validación): copia modelo/ y manifest.json a la Pi y elige umbral:",
            f"  scp -r {salida / 'modelo'} {salida / 'manifest.json'} <usuario>@<ip-de-la-pi>:robot/candidato_v2/",
            "  python3 tools/elegir_umbral.py --referencia validacion_real/validacion/referencia_humana.csv "
            "--imagenes validacion_real/validacion --modelo-dir candidato_v2/modelo",
            "Después (D3, en la Pi): sh scripts/instalar_modelo.sh candidato_v2/modelo"]


def main(argv: Sequence[str] | None = None, *, out: Callable[[str], None] = print,
         runner: Callable[[Sequence[str]], int] = _run,
         has_tensorflow: Callable[[], bool] = _tensorflow_available) -> int:
    args = _build_parser().parse_args(argv)
    out(LAPTOP_BANNER)
    validacion = args.validacion or Path(args.propias).resolve().parent / "validacion"
    if not _preflight(args, validacion, train_flags(), has_tensorflow, out):
        return 2
    dataset = args.salida / "dataset"
    args.salida.mkdir(parents=True)
    base_files = copy_base(args.base, dataset)
    capt.export_dataset(args.propias, dataset, lambda _line: None)
    problems = check_dataset(dataset, validacion)
    if problems:
        shutil.rmtree(args.salida)  # carpeta creada por esta ejecución: no queda nada a medias
        out("Error: el dataset no es válido; no se entrena y no se deja nada creado:")
        for problem in problems:
            out(f"  - {problem}")
        return 2
    manifest = build_manifest(dataset, base_files, args)
    (args.salida / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
                                               encoding="utf-8")
    out(f"Dataset: {sum(c['fotos'] for c in manifest['clases'].values())} fotos; conjunto "
        f"SHA-256 {manifest['sha256_conjunto']}")
    if args.sin_entrenar:
        out("--sin-entrenar: dataset y manifest listos, no se entrena.")
        return 0
    code = runner(build_train_command(dataset, args.salida / "modelo", args.epocas, args.epocas_afinado))
    if code == 0:
        for line in _next_steps(args.salida):
            out(line)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
