"""Copy-paste augmentation para el clasificador de residuos.

Recorta el objeto de cada foto (fondo uniforme, p. ej. RealWaste sobre hormigón)
y lo pega sobre fondos variados; genera además la clase ``sin_residuo`` con los
mismos fondos sin objeto, para que el fondo no distinga clases.

    python tools/paste_augment.py --dataset datos/dataset --fondos datos/fondos \\
        --salida datos/dataset_paste --por-imagen 2 --procesos 4 \\
        --cache-mascaras datos/mascaras --mosaico datos/mosaico.jpg

Segmentadores: ``umbral`` (propio, solo numpy+Pillow), ``rembg`` (red U2-Net,
pip install rembg onnxruntime; AVISO: la primera vez descarga los pesos
u2net.onnx, ~176 MB, a ~/.rembg/models/u2net/ (U2NET_HOME lo cambia); rembg es MIT y los pesos U2-Net, de Qin et al.,
Apache-2.0) o ``auto`` (rembg si está; si rechaza una máscara, prueba umbral).

Nombres de salida ``<clase>_<grupo>_paste<k>.jpg``: el grupo identifica al
objeto de origen (compatible con tools/dataset_split.py: todas las composiciones
de un objeto, o todos los recortes de un mismo fondo, caen en el mismo conjunto).
"""

from __future__ import annotations

import argparse
import csv
import json
import random
import shutil
import sys
import time
from collections import OrderedDict
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import paste_augment_core as core  # noqa: E402

if core.HAS_IMAGING:
    from PIL import Image, ImageDraw
    import numpy as np

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
ATTRIBUTION_FILENAME = "ATTRIBUTION.txt"
JPEG_QUALITY = 92
BACKGROUND_CACHE_SIZE = 6
MAX_BACKGROUND_SIDE = 1600
MOSAIC_ROWS, MOSAIC_COLS, MOSAIC_TILE = 4, 6, 256

_CFG: dict = {}
_BG_CACHE: "OrderedDict[str, Image.Image]" = OrderedDict()
_REMBG_SESSION = None


def list_images(folder: Path) -> list[Path]:
    return sorted(p for p in folder.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES)


def rembg_available() -> bool:
    try:
        import rembg  # noqa: F401
        return True
    except ImportError:
        return False


# ---------------------------------------------------------------- segmentación

def segment_rembg(image):
    global _REMBG_SESSION
    from rembg import new_session, remove
    if _REMBG_SESSION is None:
        # Limitar hilos por proceso: con varios procesos, ONNX Runtime usa por
        # defecto todos los núcleos en cada uno y se estorban entre sí.
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = int(_CFG.get("hilos_rembg", 2))
        options.inter_op_num_threads = 1
        _REMBG_SESSION = new_session(_CFG.get("modelo_rembg", "u2net"), sess_opts=options)
    alpha = remove(image.convert("RGB"), session=_REMBG_SESSION, only_mask=True)
    return core.mask_from_alpha(np.asarray(alpha.convert("L")))


def _cached_mask(class_name: str, path: Path, method: str, image):
    """Máscara bool para (imagen, método), usando la caché en disco si hay."""
    cache_dir = _CFG.get("cache")
    cache_file = Path(cache_dir) / class_name / f"{path.stem}.{method}.png" if cache_dir else None
    if cache_file is not None and cache_file.is_file():
        with Image.open(cache_file) as cached:
            if cached.size == image.size:
                return np.asarray(cached.convert("L")) > 127
    mask = segment_rembg(image) if method == "rembg" else core.segment_threshold(image)
    if cache_file is not None:
        cache_file.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray((mask * 255).astype(np.uint8), "L").save(cache_file)
    return mask


def get_mask(class_name: str, path: Path, image):
    """(máscara válida o None, método usado, motivo de rechazo o None)."""
    method = _CFG["segmentador"]
    order = ["rembg", "umbral"] if method == "auto" else [method]
    reason = "sin_segmentador"
    for candidate in order:
        mask = _cached_mask(class_name, path, candidate, image)
        reason = core.validate_mask(mask)
        if reason is None:
            return mask, candidate, None
    return None, order[-1], reason


# ---------------------------------------------------------------- tareas

def _init_worker(cfg: dict) -> None:
    global _CFG
    _CFG = cfg


def load_background(path: str):
    if path in _BG_CACHE:
        _BG_CACHE.move_to_end(path)
        return _BG_CACHE[path]
    with Image.open(path) as handle:
        image = handle.convert("RGB")
    if max(image.size) > MAX_BACKGROUND_SIDE:
        image.thumbnail((MAX_BACKGROUND_SIDE, MAX_BACKGROUND_SIDE), Image.LANCZOS)
    _BG_CACHE[path] = image
    while len(_BG_CACHE) > BACKGROUND_CACHE_SIZE:
        _BG_CACHE.popitem(last=False)
    return image


def _save(image, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    image.save(destination, "JPEG", quality=JPEG_QUALITY)


def process_object(task: tuple[str, str]) -> dict:
    """Segmenta un objeto y genera sus composiciones."""
    class_name, path_text = task
    path = Path(path_text)
    started = time.time()
    result = {"clase": class_name, "origen": path.name, "generadas": [], "rechazo": None, "metodo": None}
    try:
        with Image.open(path) as handle:
            image = handle.convert("RGB")
        mask, method, reason = get_mask(class_name, path, image)
        result["metodo"] = method
        if mask is None:
            result["rechazo"] = reason
            return result
        obj, alpha = core.crop_to_mask(image, mask)
        group = core.object_group(class_name, path.stem)
        rng = random.Random(f"{_CFG['semilla']}:{class_name}:{path.name}")
        for k in range(1, _CFG["por_imagen"] + 1):
            background = core.vary_background(load_background(rng.choice(_CFG["fondos"])), _CFG["tam"], rng)
            params = core.sample_paste_params(rng, with_shadow=_CFG["sombra"])
            name = core.paste_file_name(class_name, group, k)
            _save(core.compose(obj, alpha, background, params), Path(_CFG["salida"]) / class_name / name)
            result["generadas"].append({"archivo": f"{class_name}/{name}", "clase": class_name,
                                        "grupo": group, "origen": path.name})
    except Exception as error:  # una imagen corrupta no debe abortar 4.000 más
        result["rechazo"] = f"error:{type(error).__name__}"
        result["detalle"] = str(error)
    result["segundos"] = time.time() - started
    return result


def process_clean(task: tuple[str, int]) -> dict:
    """Genera una imagen sin_residuo a partir de un fondo."""
    path_text, k = task
    path = Path(path_text)
    rng = random.Random(f"{_CFG['semilla']}:{core.CLEAN_CLASS}:{path.name}:{k}")
    group = core.background_group(path.stem)
    name = core.paste_file_name(core.CLEAN_CLASS, group, k)
    result = {"clase": core.CLEAN_CLASS, "origen": path.name, "generadas": [], "rechazo": None, "metodo": None}
    try:
        _save(core.vary_background(load_background(path_text), _CFG["tam"], rng),
              Path(_CFG["salida"]) / core.CLEAN_CLASS / name)
        result["generadas"].append({"archivo": f"{core.CLEAN_CLASS}/{name}", "clase": core.CLEAN_CLASS,
                                    "grupo": group, "origen": path.name})
    except Exception as error:
        result["rechazo"] = f"error:{type(error).__name__}"
        result["detalle"] = str(error)
    return result


def _dispatch(task):
    return process_object(task[1]) if task[0] == "obj" else process_clean(task[1])


# ---------------------------------------------------------------- procedencia y mosaico

def write_attribution(dataset: Path, backgrounds_dir: Path, output: Path) -> list[str]:
    """Copia ATTRIBUTION.txt del dataset y añade la procedencia de los fondos. Devuelve avisos."""
    warnings: list[str] = []
    parts: list[str] = []
    source = dataset / ATTRIBUTION_FILENAME
    if source.is_file():
        parts.append(source.read_text(encoding="utf-8").rstrip())
    else:
        warnings.append(f"AVISO: no hay {source}; la atribución del dataset de origen no se copia.")
    parts.append("Las imágenes *_paste*.jpg son composiciones: el objeto recortado de la foto de origen se pega "
                 "sobre fondos distintos (copy-paste augmentation, tools/paste_augment.py). La clase sin_residuo "
                 "son recortes de esos fondos sin objeto.")
    licences = [p for p in sorted(backgrounds_dir.iterdir())
                if p.is_file() and p.suffix.lower() in {".txt", ".md", ""}
                and (p.stem.upper().startswith(("ATTRIBUTION", "LICENSE", "LICENCE", "CREDITS")))]
    if licences:
        for licence in licences:
            parts.append(f"Procedencia de los fondos ({licence.name}):\n" + licence.read_text(encoding="utf-8", errors="replace").rstrip())
    else:
        warnings.append(f"AVISO: {backgrounds_dir} no tiene ATTRIBUTION.txt ni LICENSE: se desconoce la "
                        "licencia de los fondos; documéntala antes de publicar el dataset.")
        parts.append("Procedencia de los fondos: NO DOCUMENTADA (falta ATTRIBUTION.txt/LICENSE en la carpeta de fondos).")
    (output / ATTRIBUTION_FILENAME).write_text("\n\n".join(parts) + "\n", encoding="utf-8")
    return warnings


def _tile(image, label: str):
    tile = image.convert("RGB").resize((MOSAIC_TILE, MOSAIC_TILE), Image.LANCZOS)
    draw = ImageDraw.Draw(tile)
    draw.rectangle((0, 0, 8 * len(label) + 6, 14), fill=(0, 0, 0))
    draw.text((3, 1), label, fill=(255, 255, 255))
    return tile


def _grid(tiles) -> "Image.Image":
    sheet = Image.new("RGB", (MOSAIC_COLS * MOSAIC_TILE, MOSAIC_ROWS * MOSAIC_TILE), (40, 40, 40))
    for index, tile in enumerate(tiles[:MOSAIC_ROWS * MOSAIC_COLS]):
        sheet.paste(tile, ((index % MOSAIC_COLS) * MOSAIC_TILE, (index // MOSAIC_COLS) * MOSAIC_TILE))
    return sheet


def pick_for_mosaic(rows: list[dict], count: int, rng: random.Random) -> list[dict]:
    """Reparte las muestras entre clases (turno rotatorio)."""
    by_class: dict[str, list[dict]] = {}
    for row in rows:
        by_class.setdefault(row["clase"], []).append(row)
    for items in by_class.values():
        rng.shuffle(items)
    picked: list[dict] = []
    while len(picked) < count and any(by_class.values()):
        for name in sorted(by_class):
            if by_class[name] and len(picked) < count:
                picked.append(by_class[name].pop())
    return picked


def write_mosaics(rows: list[dict], output: Path, dataset: Path, target: Path, rng: random.Random) -> None:
    """Mosaico de composiciones y, al lado (_recortes), los objetos sobre magenta para ver halos."""
    chosen = pick_for_mosaic(rows, MOSAIC_ROWS * MOSAIC_COLS, rng)
    target.parent.mkdir(parents=True, exist_ok=True)
    _grid([_tile(Image.open(output / row["archivo"]), row["clase"]) for row in chosen]).save(target, quality=92)
    cut_tiles = []
    for row in [r for r in chosen if r["clase"] != core.CLEAN_CLASS]:
        source = dataset / row["clase"] / row["origen"]
        with Image.open(source) as handle:
            image = handle.convert("RGB")
        mask, _, _ = get_mask(row["clase"], source, image)
        if mask is None:
            cut_tiles.append(_tile(Image.new("RGB", (64, 64), (200, 0, 0)), "rechazada"))
            continue
        magenta = Image.new("RGB", image.size, (255, 0, 255))
        magenta.paste(image, (0, 0), Image.fromarray((mask * 255).astype(np.uint8), "L"))
        cut_tiles.append(_tile(magenta, row["clase"]))
    if cut_tiles:
        _grid(cut_tiles).save(target.with_name(target.stem + "_recortes.jpg"), quality=92)


# ---------------------------------------------------------------- orquestación

def build_tasks(dataset: Path, backgrounds: list[Path], args, rng: random.Random):
    tasks, per_class = [], {}
    for folder in sorted(p for p in dataset.iterdir() if p.is_dir() and p.name != core.CLEAN_CLASS):
        images = list_images(folder)
        if args.max_por_clase is not None and len(images) > args.max_por_clase:
            images = sorted(rng.sample(images, args.max_por_clase))
        if images:
            per_class[folder.name] = len(images)
            tasks += [("obj", (folder.name, str(p))) for p in images]
    clean_count = args.sin_residuo
    if clean_count is None:
        clean_count = round(sum(per_class.values()) / len(per_class)) if per_class else 0
    order = list(backgrounds)
    rng.shuffle(order)
    tasks += [("fondo", (str(order[i % len(order)]), i // len(order) + 1)) for i in range(clean_count)]
    return tasks, per_class, clean_count


def run(args) -> int:
    if not core.HAS_IMAGING:
        print("ERROR: hacen falta numpy y Pillow (usa el venv de entrenamiento).")
        return 2
    dataset, backgrounds_dir, output = args.dataset, args.fondos, args.salida
    for folder in (dataset, backgrounds_dir):
        if not folder.is_dir():
            print(f"ERROR: no existe la carpeta {folder}")
            return 2
    if output.resolve() == dataset.resolve():
        print("ERROR: --salida no puede ser el propio dataset")
        return 2
    backgrounds = list_images(backgrounds_dir)
    if not backgrounds:
        print(f"ERROR: no hay JPG/PNG en {backgrounds_dir}")
        return 2
    method = args.segmentador
    if method == "rembg" and not rembg_available():
        print("ERROR: rembg no está instalado (pip install rembg onnxruntime); usa --segmentador umbral.")
        return 2
    if method == "auto":
        method = "auto" if rembg_available() else "umbral"
    if method in ("rembg", "auto"):
        print("AVISO: rembg descarga los pesos U2-Net (~176 MB) a ~/.rembg/models/u2net la primera vez (MIT / Apache-2.0).")
    print(f"Segmentador: {method}")

    rng = random.Random(args.semilla)
    tasks, per_class, clean_count = build_tasks(dataset, backgrounds, args, rng)
    if not tasks:
        print("ERROR: el dataset no tiene imágenes.")
        return 2
    cfg = {"fondos": [str(p) for p in backgrounds], "salida": str(output), "tam": args.tam,
           "por_imagen": args.por_imagen, "semilla": args.semilla, "segmentador": method,
           "cache": str(args.cache_mascaras) if args.cache_mascaras else None,
           "sombra": not args.sin_sombra, "modelo_rembg": args.modelo_rembg,
           "hilos_rembg": args.hilos_rembg}
    output.mkdir(parents=True, exist_ok=True)

    started = time.time()
    results = []
    if args.procesos > 1:
        with Pool(args.procesos, initializer=_init_worker, initargs=(cfg,)) as pool:
            iterator = pool.imap_unordered(_dispatch, tasks, chunksize=4)
            for done, item in enumerate(iterator, 1):
                results.append(item)
                if done % 100 == 0:
                    print(f"  {done}/{len(tasks)} ({time.time() - started:.0f} s)", flush=True)
    else:
        _init_worker(cfg)
        for done, task in enumerate(tasks, 1):
            results.append(_dispatch(task))
            if done % 100 == 0:
                print(f"  {done}/{len(tasks)} ({time.time() - started:.0f} s)", flush=True)

    report = summarize(results, per_class, clean_count, time.time() - started)
    rows = sorted((row for item in results for row in item["generadas"]), key=lambda r: r["archivo"])
    with (output / "manifest.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=["archivo", "clase", "grupo", "origen"])
        writer.writeheader()
        writer.writerows(rows)
    warnings = write_attribution(dataset, backgrounds_dir, output)
    (output / "informe_paste.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print_report(report, warnings)
    if args.mosaico and rows:
        _init_worker(cfg)  # el proceso principal también segmenta (caché) para el mosaico de recortes
        write_mosaics(rows, output, dataset, args.mosaico, random.Random(args.semilla))
        print(f"Mosaico: {args.mosaico} (y {args.mosaico.with_name(args.mosaico.stem + '_recortes.jpg')})")
    return 0


def summarize(results: list[dict], per_class: dict, clean_count: int, seconds: float) -> dict:
    classes: dict[str, dict] = {}
    for item in results:
        if item["clase"] == core.CLEAN_CLASS:
            entry = classes.setdefault(core.CLEAN_CLASS, {"objetos": 0, "rechazadas": {}, "generadas": 0})
            entry["generadas"] += len(item["generadas"])
            continue
        entry = classes.setdefault(item["clase"], {"objetos": 0, "rechazadas": {}, "generadas": 0, "metodos": {}})
        entry["objetos"] += 1
        entry["generadas"] += len(item["generadas"])
        if item["rechazo"]:
            entry["rechazadas"][item["rechazo"]] = entry["rechazadas"].get(item["rechazo"], 0) + 1
        elif item["metodo"]:
            entry["metodos"][item["metodo"]] = entry["metodos"].get(item["metodo"], 0) + 1
    return {"segundos": round(seconds, 1), "objetos": sum(per_class.values()),
            "sin_residuo_pedidas": clean_count, "por_clase": classes}


def print_report(report: dict, warnings: list[str]) -> None:
    print("\n=== Informe ===")
    for name, entry in sorted(report["por_clase"].items()):
        rejected = sum(entry["rechazadas"].values())
        if name == core.CLEAN_CLASS:
            print(f"{name}: generadas {entry['generadas']}")
        else:
            share = 100 * rejected / entry["objetos"] if entry["objetos"] else 0
            print(f"{name}: objetos {entry['objetos']}, rechazadas {rejected} ({share:.1f} %) "
                  f"{entry['rechazadas'] or ''}, generadas {entry['generadas']}, métodos {entry.get('metodos', {})}")
    total_rejected = sum(sum(e["rechazadas"].values()) for e in report["por_clase"].values())
    total = sum(e["generadas"] for e in report["por_clase"].values())
    print(f"Total: objetos {report['objetos']}, rechazadas {total_rejected}, imágenes generadas {total}, "
          f"tiempo {report['segundos']} s")
    for warning in warnings:
        print(warning)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dataset", type=Path, required=True, help="carpeta con una subcarpeta por clase")
    parser.add_argument("--fondos", type=Path, required=True, help="carpeta con JPG/PNG de fondos")
    parser.add_argument("--salida", type=Path, required=True, help="dataset nuevo (misma estructura)")
    parser.add_argument("--por-imagen", type=int, default=2, help="composiciones por objeto (2)")
    parser.add_argument("--sin-residuo", type=int, default=None,
                        help="imágenes sin_residuo a generar (por defecto, la media por clase)")
    parser.add_argument("--semilla", type=int, default=0)
    parser.add_argument("--max-por-clase", type=int, default=None, help="máximo de objetos por clase (pruebas)")
    parser.add_argument("--mosaico", type=Path, default=None, help="guarda un mosaico 4x6 JPG para revisión visual")
    parser.add_argument("--segmentador", choices=("rembg", "umbral", "auto"), default="auto")
    parser.add_argument("--modelo-rembg", default="u2net", help="modelo de rembg (u2net, u2netp, silueta...)")
    parser.add_argument("--hilos-rembg", type=int, default=2,
                        help="hilos de ONNX Runtime por proceso (2; con --procesos N usa ~N*hilos núcleos)")
    parser.add_argument("--cache-mascaras", type=Path, default=None, help="carpeta donde guardar las máscaras")
    parser.add_argument("--tam", type=int, default=384, help="lado de las imágenes generadas (384)")
    parser.add_argument("--procesos", type=int, default=1)
    parser.add_argument("--sin-sombra", action="store_true", help="no añadir sombra bajo el objeto")
    args = parser.parse_args(argv)
    for name in ("por_imagen", "tam", "procesos"):
        if getattr(args, name) < 1:
            parser.error(f"--{name.replace('_', '-')} debe ser >= 1")
    if args.sin_residuo is not None and args.sin_residuo < 0:
        parser.error("--sin-residuo debe ser >= 0")
    if args.max_por_clase is not None and args.max_por_clase < 1:
        parser.error("--max-por-clase debe ser >= 1")
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
