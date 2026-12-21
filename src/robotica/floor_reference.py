"""Referencia de suelo limpio: OK/INCIDENCIA comparando la foto con fotos de la bahía limpia.

El modelo MobileNet v1 se entrenó con fotos de residuos de Internet y confunde el suelo del
aula con residuos (el suelo limpio da INCIDENCIA, H3). Este módulo no necesita entrenamiento:
antes del intento se hacen ~20 fotos de la bahía LIMPIA con el robot parado sobre la marca
(moviéndolo un poco entre fotos, como cambia en cada parada real) y se guardan sus
estadísticas. En la inspección, cada foto se divide en una rejilla de parches y cada parche
se compara con el mismo parche de la referencia (color, brillo, contraste y textura). Un
objeto que no estaba (lata, papel, botella, mano) cambia varios parches y la foto se aparta
de la referencia → INCIDENCIA. Si todos los parches se parecen → suelo como la referencia.

Lado seguro: el umbral sale de la propia referencia (la peor foto limpia dejada fuera,
por un margen), una referencia con pocas fotos o rota no se usa, y cualquier fallo al
leer la foto da INCIDENCIA. Solo depende de Pillow y numpy (los mismos que el modelo).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence

FORMAT_VERSION = 1
SIZE = (256, 192)  # ancho x alto de trabajo (4:3, como la cámara)
GRID = (8, 6)  # columnas x filas de parches (32x32 px)
FEATURES = ("brillo", "rojo_verde", "amarillo_azul", "contraste", "textura")
# Desviación mínima por rasgo (escala 0-255): evita que un parche muy estable en la
# referencia (desviación ~0) convierta en "anomalía" cualquier ruido de la cámara.
MIN_STD = (6.0, 4.0, 4.0, 3.0, 2.0)
MIN_IMAGES = 8
DEFAULT_MARGIN = 1.5
MIN_THRESHOLD = 3.0
# Límite provisional por debajo del menor positivo observado (4,28; docs/MODELO_V2.md).
# Si la dispersión pide más, repetir la captura en lugar de ocultar el problema.
MAX_THRESHOLD = 4.0
WASTE_VETO_CONFIDENCE = 0.90
TOP_K = 2  # la puntuación de la foto es el k-ésimo peor parche (un parche suelto no basta)
REFERENCE_FILE = "referencia.json"


class FloorReferenceError(RuntimeError):
    """La referencia no existe, está rota o no tiene fotos suficientes."""


@dataclass(frozen=True)
class FloorScore:
    score: float  # k-ésimo peor parche, en desviaciones (0 = idéntico a la referencia)
    threshold: float
    worst_patch: tuple[int, int]  # (columna, fila) del peor parche
    patches_over: int  # parches por encima del umbral

    @property
    def clean(self) -> bool:
        return MIN_THRESHOLD <= self.threshold <= MAX_THRESHOLD and 0 <= self.score <= self.threshold

    def to_dict(self) -> dict[str, Any]:
        return {"puntuacion": round(self.score, 3), "umbral": round(self.threshold, 3),
                "limpio": self.clean, "peor_parche": list(self.worst_patch),
                "parches_fuera": self.patches_over}


@dataclass(frozen=True)
class FloorReference:
    mean: tuple[tuple[float, ...], ...]  # [parche][rasgo]
    std: tuple[tuple[float, ...], ...]
    threshold: float
    n_images: int
    loo_scores: tuple[float, ...] = ()
    margin: float = DEFAULT_MARGIN

    def to_dict(self) -> dict[str, Any]:
        return {"formato": FORMAT_VERSION, "tamano": list(SIZE), "rejilla": list(GRID),
                "rasgos": list(FEATURES), "fotos": self.n_images, "umbral": self.threshold,
                "margen": self.margin, "puntuaciones_dejando_una_fuera": list(self.loo_scores),
                "media": [list(row) for row in self.mean], "desviacion": [list(row) for row in self.std]}


def _np():
    import numpy  # noqa: PLC0415 - perezoso: solo en la Pi o en pruebas con numpy

    return numpy


def patch_features(image: Any) -> Any:
    """Rasgos por parche de una foto (ruta o imagen Pillow): array (parches, rasgos)."""
    np = _np()
    from PIL import Image  # noqa: PLC0415

    if not isinstance(image, Image.Image):
        with Image.open(image) as opened:
            image = opened.convert("RGB").resize(SIZE, Image.BILINEAR)
    else:
        image = image.convert("RGB").resize(SIZE, Image.BILINEAR)
    rgb = np.asarray(image, dtype=np.float32)
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    lum = (r + g + b) / 3.0
    rg = r - g
    yb = (r + g) / 2.0 - b
    grad = np.zeros_like(lum)
    grad[:, 1:] += np.abs(np.diff(lum, axis=1))
    grad[1:, :] += np.abs(np.diff(lum, axis=0))
    cols, rows = GRID
    ph, pw = SIZE[1] // rows, SIZE[0] // cols
    out = np.empty((cols * rows, len(FEATURES)), dtype=np.float64)
    k = 0
    for row in range(rows):
        for col in range(cols):
            sl = (slice(row * ph, (row + 1) * ph), slice(col * pw, (col + 1) * pw))
            patch = lum[sl]
            out[k] = (patch.mean(), rg[sl].mean(), yb[sl].mean(), patch.std(), grad[sl].mean())
            k += 1
    return out


def _stats(stack: Any) -> tuple[Any, Any]:
    np = _np()
    mean = stack.mean(axis=0)
    std = np.maximum(stack.std(axis=0), np.asarray(MIN_STD))
    return mean, std


def _score(features: Any, mean: Any, std: Any, threshold: float) -> FloorScore:
    np = _np()
    z = (features - mean) / std
    per_patch = np.sqrt((z * z).mean(axis=1))
    order = np.argsort(per_patch)[::-1]
    k = min(TOP_K, len(order)) - 1
    worst = int(order[0])
    cols = GRID[0]
    return FloorScore(float(per_patch[order[k]]), float(threshold), (worst % cols, worst // cols),
                      int((per_patch > threshold).sum()))


def build_reference(images: Sequence[Any], *, margin: float = DEFAULT_MARGIN) -> FloorReference:
    """Referencia a partir de fotos de la bahía LIMPIA (rutas o imágenes Pillow).

    El umbral es la peor puntuación de cada foto contra la referencia hecha con las demás
    (dejando una fuera), multiplicada por ``margin``, y nunca menor que ``MIN_THRESHOLD``.
    """
    if not (isinstance(margin, (int, float)) and math.isfinite(margin) and margin >= 1.0):
        raise ValueError("margin debe ser un número >= 1")
    if len(images) < MIN_IMAGES:
        raise FloorReferenceError(f"hacen falta al menos {MIN_IMAGES} fotos de suelo limpio (hay {len(images)})")
    np = _np()
    stack = np.stack([patch_features(image) for image in images])
    loo: list[float] = []
    for i in range(len(stack)):
        rest = np.delete(stack, i, axis=0)
        mean, std = _stats(rest)
        loo.append(_score(stack[i], mean, std, math.inf).score)
    threshold = max(MIN_THRESHOLD, max(loo) * float(margin))
    if not math.isfinite(threshold) or threshold > MAX_THRESHOLD:
        raise FloorReferenceError(
            f"umbral {threshold:.2f} superior a {MAX_THRESHOLD}: revisa luz, posición y objetos "
            "y repite las fotos de la bahía limpia")
    mean, std = _stats(stack)
    return FloorReference(tuple(tuple(float(v) for v in row) for row in mean),
                          tuple(tuple(float(v) for v in row) for row in std),
                          float(threshold), len(stack), tuple(round(s, 3) for s in loo), float(margin))


def score_image(reference: FloorReference, image: Any) -> FloorScore:
    """Puntuación de una foto contra la referencia. Lanza si la foto no se puede leer."""
    np = _np()
    return _score(patch_features(image), np.asarray(reference.mean), np.asarray(reference.std),
                  reference.threshold)


def save_reference(reference: FloorReference, directory: str | Path) -> Path:
    target = Path(directory) / REFERENCE_FILE
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(reference.to_dict(), ensure_ascii=False, indent=1), encoding="utf-8")
    tmp.replace(target)
    return target


def load_reference(path: str | Path) -> FloorReference:
    """Carga ``referencia.json`` (o la carpeta que lo contiene). Lanza FloorReferenceError si no vale."""
    source = Path(path)
    if source.is_dir():
        source = source / REFERENCE_FILE
    try:
        data = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise FloorReferenceError(f"no se puede leer la referencia de suelo {source}: {error}") from error
    try:
        if not isinstance(data, dict) or data.get("formato") != FORMAT_VERSION or list(data.get("tamano")) != list(SIZE) \
                or list(data.get("rejilla")) != list(GRID) or list(data.get("rasgos")) != list(FEATURES):
            raise FloorReferenceError("referencia de suelo de otro formato: vuelve a capturarla")
        patches = GRID[0] * GRID[1]
        mean = tuple(tuple(float(v) for v in row) for row in data["media"])
        std = tuple(tuple(float(v) for v in row) for row in data["desviacion"])
        threshold = float(data["umbral"])
        n_images = data["fotos"]
        margin = float(data.get("margen", DEFAULT_MARGIN))
        loo = tuple(float(v) for v in data.get("puntuaciones_dejando_una_fuera", ()))
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        raise FloorReferenceError(f"referencia de suelo rota: {error}") from error
    if len(mean) != patches or len(std) != patches or any(len(r) != len(FEATURES) for r in mean + std):
        raise FloorReferenceError("referencia de suelo rota: tamaño de la rejilla incorrecto")
    values = [v for row in mean + std for v in row] + [threshold]
    if not all(math.isfinite(v) for v in values) or any(v <= 0 for row in std for v in row):
        raise FloorReferenceError("referencia de suelo rota: valores no válidos")
    if type(n_images) is not int or n_images < MIN_IMAGES or not MIN_THRESHOLD <= threshold <= MAX_THRESHOLD:
        raise FloorReferenceError(f"se necesitan {MIN_IMAGES} fotos o más y umbral entre "
                                  f"{MIN_THRESHOLD} y {MAX_THRESHOLD}. Repite la captura")
    if not math.isfinite(margin) or margin < 1 or (loo and len(loo) != n_images) or any(
            not math.isfinite(v) or v < 0 for v in loo):
        raise FloorReferenceError("margen o puntuaciones de referencia no válidos")
    return FloorReference(mean, std, threshold, n_images, loo, margin)


def image_paths(directory: str | Path) -> list[Path]:
    """Fotos .jpg/.jpeg/.png de una carpeta, ordenadas."""
    folder = Path(directory)
    return sorted(p for p in folder.iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png") and p.is_file())


def describe(reference: FloorReference) -> str:
    loo = ", ".join(f"{s:.2f}" for s in reference.loo_scores) or "-"
    return (f"Referencia de suelo: {reference.n_images} fotos, umbral {reference.threshold:.2f} "
            f"(peor foto limpia dejada fuera {max(reference.loo_scores, default=0):.2f} × margen "
            f"{reference.margin:g}). Puntuaciones dejando una fuera: {loo}")


def _cli(argv: Iterable[str] | None = None) -> int:
    import argparse  # noqa: PLC0415

    p = argparse.ArgumentParser(prog="floor_reference", description=__doc__.split("\n\n")[0])
    sub = p.add_subparsers(dest="orden", required=True)
    b = sub.add_parser("crear", help="crea referencia.json a partir de fotos de la bahía limpia")
    b.add_argument("--fotos", required=True, help="carpeta con las fotos de suelo limpio")
    b.add_argument("--salida", required=True, help="carpeta donde guardar referencia.json")
    b.add_argument("--margen", type=float, default=DEFAULT_MARGIN)
    s = sub.add_parser("puntuar", help="puntúa fotos contra una referencia (no decide la misión)")
    s.add_argument("--referencia", required=True)
    s.add_argument("fotos", nargs="+")
    args = p.parse_args(list(argv) if argv is not None else None)
    try:
        if args.orden == "crear":
            paths = image_paths(args.fotos)
            reference = build_reference(paths, margin=args.margen)
            target = save_reference(reference, args.salida)
            print(describe(reference))
            print(f"Guardada en {target}")
            return 0
        reference = load_reference(args.referencia)
        worst = 0
        for photo in args.fotos:
            result = score_image(reference, photo)
            verdict = "LIMPIO (como la referencia)" if result.clean else "DISTINTO → INCIDENCIA"
            print(f"{photo}: {result.score:.2f} / umbral {result.threshold:.2f} → {verdict}"
                  f" (parches fuera: {result.patches_over})")
            worst = max(worst, 0 if result.clean else 1)
        return 0
    except FloorReferenceError as error:
        print(f"Error: {error}")
        return 2


if __name__ == "__main__":
    raise SystemExit(_cli())
