"""Funciones puras (sin TensorFlow) para dividir el dataset por grupo y calcular métricas.

Grupo de una foto propia: ``<clase>_<grupo>_<AAAAMMDDTHHMMSS>_<n>.jpg`` (el
nombre de la clase puede llevar guiones bajos, así que se quita el prefijo
``<clase>_`` conocido). Cada ``realwaste_*`` es su propio grupo: RealWaste no da
IDs de objeto, así que sus fotos de un mismo objeto podrían caer en train y test.

Convención de ZONAS (dataset v2, ``scripts/capture_dataset.sh --grupo``):

- ``zNN``       zona NN sin objeto (p. ej. ``sin_residuo`` en ``z03``);
- ``zNN-oMM``   objeto MM fotografiado en la zona NN (p. ej. ``metal`` ``z03-o12``).

Todas las fotos de una zona (de CUALQUIER clase) forman un único grupo ``zNN``:
la zona entera va a train, a val o a test. Así el modelo no puede aprender el
fondo de una zona en train y "reconocerlo" en test. Los nombres antiguos (sin
zona: ``suelo-01``, ``botella1``...) siguen agrupándose por clase como antes y
dan exactamente la misma división que antes. Si alguna clase se queda sin fotos
en val o en test, ``split_by_group`` lanza ValueError (faltan zonas o grupos).
"""

from __future__ import annotations

import random
import re
from pathlib import Path
from typing import Mapping, Sequence

REALWASTE_PREFIX = "realwaste_"
SPLIT_NAMES = ("train", "val", "test")
ZONE_PATTERN = re.compile(r"(z\d+)(?:-o\d+)?")


def zone_of(group: str) -> str | None:
    """``z03`` o ``z03-o12`` -> ``z03``; None si el grupo no sigue la convención de zonas."""
    match = ZONE_PATTERN.fullmatch(str(group).strip().lower())
    return match.group(1) if match else None


def group_of(class_name: str, file_name: str) -> str:
    """Grupo de una foto: zona ``zNN`` (común a todas las clases), ID de objeto/escena
    por clase (nombres antiguos) o el propio archivo si es de RealWaste."""
    stem = Path(file_name).stem
    if stem.startswith(REALWASTE_PREFIX):
        return stem
    prefix = f"{class_name}_"
    rest = stem[len(prefix):] if stem.startswith(prefix) else stem
    group = rest.split("_", 1)[0]
    zone = zone_of(group) if group else None
    if zone is not None:
        return zone
    return f"{class_name}:{group}" if group else stem


def _is_zone_key(key: str) -> bool:
    return zone_of(key) == key


def split_by_group(files: Mapping[str, Sequence[Path]], classes: Sequence[str], seed: int,
                   val: float, test: float, *, strict: bool = True) -> dict[str, list[tuple[Path, int]]]:
    """División estratificada por clase y por grupo, reproducible por semilla.

    Devuelve {split: [(ruta, índice_clase)]}. Ningún grupo aparece en dos conjuntos;
    una zona ``zNN`` va entera (con todas sus clases) al mismo conjunto. Con
    ``strict`` (por defecto) lanza ValueError si alguna clase con fotos queda sin
    muestras en train, val o test; ``strict=False`` solo para inspeccionar.
    """
    rng = random.Random(seed)
    splits: dict[str, list[tuple[Path, int]]] = {name: [] for name in SPLIT_NAMES}
    zones: dict[str, dict[int, list[Path]]] = {}
    for index, name in enumerate(classes):
        groups: dict[str, list[Path]] = {}
        for path in files.get(name, ()):
            key = group_of(name, Path(path).name)
            if _is_zone_key(key):
                zones.setdefault(key, {}).setdefault(index, []).append(Path(path))
            else:
                groups.setdefault(key, []).append(Path(path))
        # nombres antiguos: mismo algoritmo (y mismo uso de la semilla) que antes de las zonas
        keys = sorted(groups)
        rng.shuffle(keys)
        size = sum(len(paths) for paths in groups.values())
        targets = {"test": test * size, "val": val * size}
        counts = {"test": 0, "val": 0}
        for position, key in enumerate(keys):
            # el primer grupo va siempre a train: ninguna clase se queda sin entrenamiento
            destination = "train" if position == 0 else _pick_split(counts, targets)
            counts[destination] = counts.get(destination, 0) + len(groups[key])
            splits[destination] += [(p, index) for p in sorted(groups[key])]
    if zones:
        _split_zones(zones, rng, val, test, splits)
    for items in splits.values():
        rng.shuffle(items)
    if strict:
        check_split_coverage(splits, classes, present={i for i, n in enumerate(classes) if files.get(n)})
    return splits


def _split_zones(zones: Mapping[str, Mapping[int, Sequence[Path]]], rng: random.Random, val: float,
                 test: float, splits: dict[str, list[tuple[Path, int]]]) -> None:
    """Reparte zonas enteras: primero aseguran train, luego test y val por clase, el resto a train."""
    totals: dict[int, int] = {}
    for by_class in zones.values():
        for index, paths in by_class.items():
            totals[index] = totals.get(index, 0) + len(paths)
    targets = {"test": {i: test * n for i, n in totals.items()}, "val": {i: val * n for i, n in totals.items()}}
    counts = {name: {i: 0 for i in totals} for name in SPLIT_NAMES}
    keys = sorted(zones)
    rng.shuffle(keys)
    for key in keys:
        by_class = zones[key]
        destination = _pick_zone_split(by_class, counts, targets)
        for index, paths in sorted(by_class.items()):
            counts[destination][index] += len(paths)
            splits[destination] += [(p, index) for p in sorted(paths)]


def _pick_zone_split(by_class: Mapping[int, Sequence[Path]], counts: Mapping[str, Mapping[int, int]],
                     targets: Mapping[str, Mapping[int, float]]) -> str:
    if any(counts["train"][i] == 0 for i in by_class):
        return "train"  # ninguna clase se queda sin entrenamiento
    for name in ("test", "val"):
        if any(counts[name][i] == 0 and targets[name][i] > 0 for i in by_class):
            return name
        before = sum(abs(targets[name][i] - counts[name][i]) for i in by_class)
        after = sum(abs(targets[name][i] - counts[name][i] - len(paths)) for i, paths in by_class.items())
        if after < before:
            return name
    return "train"


def check_split_coverage(splits: Mapping[str, Sequence[tuple[Path, int]]], classes: Sequence[str],
                         present: set[int] | None = None) -> None:
    """Falla (ValueError) si alguna clase presente no tiene muestras en train, val o test."""
    present = set(range(len(classes))) if present is None else present
    seen = {name: {index for _, index in splits.get(name, ())} for name in SPLIT_NAMES}
    problems = []
    for index in sorted(present):
        missing = [name for name in SPLIT_NAMES if index not in seen[name]]
        if missing:
            problems.append(f"{classes[index]}: sin {', '.join(missing)}")
    if problems:
        raise ValueError("división train/val/test incompleta (" + "; ".join(problems) + "). Captura más "
                         "zonas/grupos (zNN, zNN-oMM) para esas clases o ajusta --val/--test.")


def _pick_split(counts: Mapping[str, int], targets: Mapping[str, float]) -> str:
    """Asigna el siguiente grupo al conjunto más lejos de su objetivo (test, val, resto train)."""
    for name in ("test", "val"):
        if counts[name] < targets[name]:
            return name
    return "train"


def count_by_class(items: Sequence[tuple[Path, int]], classes: Sequence[str]) -> dict[str, int]:
    counts = {name: 0 for name in classes}
    for _, index in items:
        counts[classes[index]] += 1
    return counts


def class_weights(train_counts: Mapping[str, int], classes: Sequence[str]) -> dict[int, float]:
    """Pesos inversamente proporcionales a la frecuencia (media 1 sobre las clases con datos)."""
    present = [name for name in classes if train_counts.get(name, 0) > 0]
    total = sum(train_counts[name] for name in present)
    return {i: total / (len(present) * train_counts[name])
            for i, name in enumerate(classes) if name in present}


def confusion_matrix(truth: Sequence[int], predicted: Sequence[int], size: int) -> list[list[int]]:
    matrix = [[0] * size for _ in range(size)]
    for real, guess in zip(truth, predicted):
        matrix[real][guess] += 1
    return matrix


def metrics_from_matrix(matrix: Sequence[Sequence[int]], classes: Sequence[str]) -> dict:
    """Exactitud, precisión/recall/F1 por clase y F1 macro (clases con soporte en test)."""
    total = sum(sum(row) for row in matrix)
    accuracy = sum(matrix[i][i] for i in range(len(classes))) / total if total else 0.0
    per_class = {}
    f1_values = []
    for i, name in enumerate(classes):
        tp = matrix[i][i]
        fp = sum(row[i] for row in matrix) - tp
        fn = sum(matrix[i]) - tp
        precision = tp / (tp + fp) if tp + fp else 0.0
        recall = tp / (tp + fn) if tp + fn else 0.0
        f1 = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
        per_class[name] = {"precision": precision, "recall": recall, "f1": f1, "soporte": sum(matrix[i])}
        if sum(matrix[i]):
            f1_values.append(f1)
    return {"exactitud": accuracy, "por_clase": per_class,
            "f1_macro": sum(f1_values) / len(f1_values) if f1_values else 0.0}


def residue_recall(matrix: Sequence[Sequence[int]], classes: Sequence[str],
                   clean_class: str = "sin_residuo") -> float | None:
    """Recall de "hay residuo" (cualquier material) frente a sin_residuo; None si no hay clase limpia.

    Un residuo cuenta como detectado si el modelo predice cualquier clase distinta de sin_residuo.
    """
    if clean_class not in classes:
        return None
    clean = list(classes).index(clean_class)
    real = sum(sum(row) for i, row in enumerate(matrix) if i != clean)
    if not real:
        return None
    caught = sum(v for i, row in enumerate(matrix) if i != clean for j, v in enumerate(row) if j != clean)
    return caught / real
