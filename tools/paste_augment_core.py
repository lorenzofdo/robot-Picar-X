"""Lógica pura de la "copy-paste augmentation" (sin CLI ni TensorFlow).

Recorta el objeto de una foto de residuo (fondo uniforme) y lo pega sobre otros
fondos, para que el fondo no sirva al modelo para distinguir clases.

Las funciones de nombres y de geometría (``paste_file_name``, ``scaled_size``,
``placement``, ``brightness_gain``, ``validate_mask_stats``) solo usan la
biblioteca estándar. El resto necesita numpy y Pillow (``HAS_IMAGING``).
Nada de aquí toca el tono del objeto: solo se le aplica una ganancia de brillo
pequeña y uniforme en RGB; el color del fondo sí se varía.
"""

from __future__ import annotations

import random
import re
from dataclasses import dataclass
from typing import Optional

try:
    import numpy as np
    from PIL import Image, ImageFilter

    HAS_IMAGING = True
except ImportError:  # la suite normal puede correr sin ellas
    np = Image = ImageFilter = None  # type: ignore[assignment]
    HAS_IMAGING = False

REALWASTE_PREFIX = "realwaste_"
CLEAN_CLASS = "sin_residuo"

WORK_SIDE = 256            # lado máximo al segmentar (la máscara se reescala después)
MIN_AREA_FRACTION = 0.03
MAX_AREA_FRACTION = 0.85
MAX_BORDER_FRACTION = 0.15  # fracción del perímetro de la imagen cubierta por el objeto
SHADOW_L_WEIGHT = 0.5      # peso de oscurecer frente a aclarar/cambiar de color
MIN_THRESHOLD = 9.0         # distancia Lab mínima objeto-fondo


# ---------------------------------------------------------------- nombres

def safe_token(text: str) -> str:
    """Minúsculas; todo lo que no sea [a-z0-9.-] pasa a '-' (sin '_': separa campos)."""
    return re.sub(r"[^a-z0-9.\-]+", "-", text.lower()).strip("-") or "x"


def object_group(class_name: str, source_stem: str) -> str:
    """Grupo del objeto de origen, sin guiones bajos (formato de tools/dataset_split.py)."""
    if source_stem.startswith(REALWASTE_PREFIX):
        return "rw-" + safe_token(source_stem[len(REALWASTE_PREFIX):])
    prefix = f"{class_name}_"
    if source_stem.startswith(prefix):
        # foto propia: <clase>_<grupo>_<fecha>_<n>; el grupo es lo que sigue al prefijo
        rest = source_stem[len(prefix):].split("_", 1)[0]
        return "own-" + safe_token(rest)
    return "own-" + safe_token(source_stem)


def background_group(background_stem: str) -> str:
    return "fondo-" + safe_token(background_stem)


def paste_file_name(class_name: str, group: str, k: int) -> str:
    """``<clase>_<grupo>_paste<k>.jpg``; el grupo no debe contener '_'."""
    if "_" in group:
        raise ValueError(f"el grupo no puede contener '_': {group}")
    return f"{class_name}_{group}_paste{k}.jpg"


# ---------------------------------------------------------------- geometría y parámetros

@dataclass(frozen=True)
class PasteParams:
    width_frac: float      # ancho del objeto / ancho final
    angle: float           # grados
    flip: bool
    feather: float         # radio del desenfoque del borde, px
    shadow: bool
    shadow_opacity: float
    shadow_offset: float   # fracción del ancho del objeto
    x_frac: float          # 0..1, posición horizontal dentro del espacio libre
    bottom_frac: float     # 0..1: borde inferior entre la mitad (0) y el borde (1) del fondo


def sample_paste_params(rng: random.Random, *, with_shadow: bool = True) -> PasteParams:
    return PasteParams(
        width_frac=rng.uniform(0.20, 0.70),
        angle=rng.uniform(-20.0, 20.0),
        flip=rng.random() < 0.5,
        feather=rng.uniform(2.0, 4.0),
        shadow=with_shadow and rng.random() < 0.7,
        shadow_opacity=rng.uniform(0.2, 0.4),
        shadow_offset=rng.uniform(0.03, 0.08),
        x_frac=rng.random(),
        bottom_frac=rng.random(),
    )


def scaled_size(width: int, height: int, width_frac: float, canvas: int,
                max_height_frac: float = 0.9) -> tuple[int, int]:
    """Tamaño final del recorte: ancho = width_frac*canvas, limitado en alto."""
    if width < 1 or height < 1:
        raise ValueError("recorte vacío")
    scale = width_frac * canvas / width
    scale = min(scale, max_height_frac * canvas / height)
    return max(1, round(width * scale)), max(1, round(height * scale))


def placement(canvas: int, width: int, height: int, x_frac: float, bottom_frac: float) -> tuple[int, int]:
    """Esquina superior izquierda; la base del objeto queda en la mitad baja del fondo."""
    x = round(x_frac * max(0, canvas - width))
    bottom = max(height, canvas * (0.5 + 0.5 * bottom_frac))
    bottom = min(bottom, canvas)
    return x, max(0, round(bottom - height))


def brightness_gain(object_luma: float, background_luma: float,
                    strength: float = 0.35, limit: float = 0.12) -> float:
    """Ganancia uniforme (cerca de 1) que acerca el brillo del objeto al del fondo."""
    if object_luma <= 1e-6:
        return 1.0
    gain = 1.0 + strength * (background_luma / object_luma - 1.0)
    return min(1.0 + limit, max(1.0 - limit, gain))


def validate_mask_stats(area_fraction: float, border_fraction: float) -> Optional[str]:
    """None si la máscara es aceptable; si no, el motivo de rechazo."""
    if area_fraction <= 0:
        return "vacia"
    if area_fraction < MIN_AREA_FRACTION:
        return "area_pequena"
    if area_fraction > MAX_AREA_FRACTION:
        return "area_grande"
    if border_fraction > MAX_BORDER_FRACTION:
        return "toca_borde"
    return None


# ---------------------------------------------------------------- segmentación por umbral

def rgb_to_lab(rgb):
    """RGB 0..255 (..., 3) -> Lab D65."""
    c = np.asarray(rgb, dtype=np.float64) / 255.0
    lin = np.where(c > 0.04045, ((c + 0.055) / 1.055) ** 2.4, c / 12.92)
    matrix = np.array([[0.4124564, 0.3575761, 0.1804375],
                       [0.2126729, 0.7151522, 0.0721750],
                       [0.0193339, 0.1191920, 0.9503041]])
    xyz = (lin @ matrix.T) / np.array([0.95047, 1.0, 1.08883])
    f = np.where(xyz > 0.008856, np.cbrt(xyz), 7.787 * xyz + 16.0 / 116.0)
    return np.stack([116 * f[..., 1] - 16, 500 * (f[..., 0] - f[..., 1]), 200 * (f[..., 1] - f[..., 2])], axis=-1)


def _border_strip(shape: tuple[int, int], frac: float = 0.04):
    h, w = shape
    width = max(2, int(round(min(h, w) * frac)))
    strip = np.zeros((h, w), dtype=bool)
    strip[:width, :] = strip[-width:, :] = True
    strip[:, :width] = strip[:, -width:] = True
    return strip


def lab_distance(lab, background):
    """Distancia Lab al fondo; oscurecer cuenta menos (SHADOW_L_WEIGHT) porque la sombra
    que el objeto proyecta en el suelo es el fondo más oscuro, con el mismo color.
    ``background`` puede ser un color (3,) o un mapa (..., 3) del mismo tamaño que ``lab``."""
    delta = lab - background
    l_weight = np.where(delta[..., 0] < 0, SHADOW_L_WEIGHT, 1.0)
    return np.sqrt((delta[..., 0] * l_weight) ** 2 + delta[..., 1] ** 2 + delta[..., 2] ** 2)


def _design(height: int, width: int):
    ys, xs = np.mgrid[0:height, 0:width].astype(np.float64)
    ys, xs = ys / max(height - 1, 1) - 0.5, xs / max(width - 1, 1) - 0.5
    return np.stack([np.ones_like(xs), xs, ys, xs * xs, xs * ys, ys * ys], axis=-1)


def estimate_background_map(lab, border_frac: float = 0.04):
    """Fondo suave (polinomio de 2.º grado por canal Lab, ajustado de forma robusta al borde).

    Los suelos reales tienen viñeteo y degradados; un color único los confunde con el objeto.
    Devuelve (mapa de fondo HxWx3, distancias del propio borde al mapa).
    """
    height, width = lab.shape[:2]
    strip = _border_strip((height, width), border_frac)
    design = _design(height, width)
    rows, targets = design[strip], lab[strip]
    keep = np.ones(len(rows), dtype=bool)
    coefficients = np.zeros((design.shape[-1], 3))
    for _ in range(3):  # ajuste con descarte de valores atípicos (el objeto puede tocar el borde)
        coefficients, *_ = np.linalg.lstsq(rows[keep], targets[keep], rcond=None)
        residual = np.linalg.norm(targets - rows @ coefficients, axis=1)
        limit = max(3.0, 2.5 * float(np.median(residual[keep])) * 1.4826)
        keep = residual <= limit
        if keep.sum() < 20:
            break
    background = design @ coefficients
    return background, lab_distance(targets, rows @ coefficients)


def otsu_threshold(values, bins: int = 128) -> float:
    hist, edges = np.histogram(values, bins=bins)
    hist = hist.astype(np.float64)
    centers = (edges[:-1] + edges[1:]) / 2
    weight0 = np.cumsum(hist)
    weight1 = weight0[-1] - weight0
    sum0 = np.cumsum(hist * centers)
    mean0 = sum0 / np.maximum(weight0, 1)
    mean1 = (sum0[-1] - sum0) / np.maximum(weight1, 1)
    between = weight0 * weight1 * (mean0 - mean1) ** 2
    return float(centers[int(np.argmax(between))])


def _dilate(mask, radius: int):
    padded = np.pad(mask, radius)
    h, w = mask.shape
    out = np.zeros_like(mask)
    for dy in range(2 * radius + 1):
        for dx in range(2 * radius + 1):
            out |= padded[dy:dy + h, dx:dx + w]
    return out


def _erode(mask, radius: int):
    return ~_dilate(~mask, radius)


def _label(mask):
    """Etiquetado 4-conexo en Python puro; devuelve (etiquetas 2D, tamaños por etiqueta)."""
    h, w = mask.shape
    flat = mask.ravel().tolist()
    labels = [0] * (h * w)
    sizes = [0]
    for start in np.flatnonzero(mask.ravel()).tolist():
        if labels[start]:
            continue
        label = len(sizes)
        labels[start] = label
        stack = [start]
        count = 0
        while stack:
            i = stack.pop()
            count += 1
            x = i % w
            for j, ok in ((i - 1, x > 0), (i + 1, x < w - 1), (i - w, i >= w), (i + w, i < h * w - w)):
                if ok and flat[j] and not labels[j]:
                    labels[j] = label
                    stack.append(j)
        sizes.append(count)
    return np.array(labels, dtype=np.int32).reshape(h, w), sizes


def keep_largest_and_fill(mask):
    """Componente conexa mayor, con los huecos interiores rellenos."""
    if not mask.any():
        return mask
    labels, sizes = _label(mask)
    largest = labels == (1 + int(np.argmax(sizes[1:])))
    holes, _ = _label(~largest)
    touching = set(np.unique(np.concatenate([holes[0], holes[-1], holes[:, 0], holes[:, -1]])).tolist())
    inner = (holes > 0) & ~np.isin(holes, list(touching))
    return largest | inner


def cleanup_mask(mask, open_radius: int = 1, close_radius: int = 2):
    """Apertura (quita ruido), cierre (une fragmentos), mayor componente y relleno de huecos."""
    cleaned = _dilate(_erode(mask, open_radius), open_radius) if open_radius else mask
    if close_radius:
        cleaned = _erode(_dilate(cleaned, close_radius), close_radius)
    return keep_largest_and_fill(cleaned)


def threshold_mask_small(rgb):
    """Máscara booleana (resolución de trabajo) para un objeto sobre fondo uniforme."""
    lab = rgb_to_lab(rgb)
    background, border_dist = estimate_background_map(lab)
    distance = lab_distance(lab, background)
    distance = _box_blur(distance)
    noise = float(np.percentile(border_dist, 95))
    threshold = max(otsu_threshold(distance), 1.6 * noise, MIN_THRESHOLD)
    return cleanup_mask(distance > threshold)


def _box_blur(values, radius: int = 1):
    padded = np.pad(values, radius, mode="edge")
    h, w = values.shape
    acc = np.zeros_like(values)
    for dy in range(2 * radius + 1):
        for dx in range(2 * radius + 1):
            acc += padded[dy:dy + h, dx:dx + w]
    return acc / (2 * radius + 1) ** 2


def working_image(image):
    """Imagen RGB reducida a WORK_SIDE como máximo, y su matriz uint8."""
    scale = WORK_SIDE / max(image.size)
    if scale < 1:
        image = image.resize((max(1, round(image.width * scale)), max(1, round(image.height * scale))),
                             Image.BILINEAR)
    return image, np.asarray(image, dtype=np.uint8)


def upscale_mask(mask, size: tuple[int, int]):
    """Máscara booleana pequeña -> máscara booleana (ancho, alto) con borde suavizado por bicúbica."""
    pic = Image.fromarray((mask * 255).astype(np.uint8)).resize(size, Image.BICUBIC)
    return np.asarray(pic) > 127


def segment_threshold(image):
    """Segmentación propia sin dependencias externas. Devuelve máscara bool a tamaño completo."""
    small, rgb = working_image(image.convert("RGB"))
    return upscale_mask(threshold_mask_small(rgb), image.size)


def mask_from_alpha(alpha, threshold: int = 128):
    """Alfa 0..255 (p. ej. de rembg) -> máscara bool limpia, a tamaño completo."""
    pic = Image.fromarray(np.asarray(alpha, dtype=np.uint8))
    size = pic.size
    scale = WORK_SIDE / max(size)
    small = pic.resize((max(1, round(size[0] * scale)), max(1, round(size[1] * scale))), Image.BILINEAR) \
        if scale < 1 else pic
    cleaned = cleanup_mask(np.asarray(small) >= threshold, open_radius=1, close_radius=1)
    return upscale_mask(cleaned, size)


def validate_mask(mask) -> Optional[str]:
    """Motivo de rechazo de una máscara bool completa, o None si vale."""
    area = float(mask.mean())
    perimeter = 2 * (mask.shape[0] + mask.shape[1])
    on_border = int(mask[0].sum() + mask[-1].sum() + mask[:, 0].sum() + mask[:, -1].sum())
    return validate_mask_stats(area, on_border / perimeter)


def crop_to_mask(image, mask, margin: int = 2):
    """Recorta imagen RGB y máscara L a la caja del objeto (+ margen)."""
    ys, xs = np.nonzero(mask)
    left, right = max(0, int(xs.min()) - margin), min(mask.shape[1], int(xs.max()) + 1 + margin)
    top, bottom = max(0, int(ys.min()) - margin), min(mask.shape[0], int(ys.max()) + 1 + margin)
    alpha = Image.fromarray((mask * 255).astype(np.uint8), "L")
    box = (left, top, right, bottom)
    return image.convert("RGB").crop(box), alpha.crop(box)


# ---------------------------------------------------------------- fondos

def vary_background(image, size: int, rng: random.Random):
    """Recorte cuadrado aleatorio del fondo, reescalado, con volteo y cambios de brillo/tono."""
    image = image.convert("RGB")
    side = min(image.size)
    crop = max(8, int(side * rng.uniform(0.4, 1.0)))
    left = rng.randint(0, image.width - crop)
    top = rng.randint(0, image.height - crop)
    out = image.crop((left, top, left + crop, top + crop)).resize((size, size), Image.BICUBIC)
    if rng.random() < 0.5:
        out = out.transpose(Image.FLIP_LEFT_RIGHT)
    hsv = np.asarray(out.convert("HSV"), dtype=np.int16).copy()
    hsv[..., 0] = (hsv[..., 0] + rng.randint(-20, 20)) % 256                       # tono (solo fondo)
    hsv[..., 1] = np.clip(hsv[..., 1] * rng.uniform(0.7, 1.25), 0, 255)           # saturación
    hsv[..., 2] = np.clip(hsv[..., 2] * rng.uniform(0.7, 1.3), 0, 255)            # brillo
    return Image.fromarray(hsv.astype(np.uint8), "HSV").convert("RGB")


# ---------------------------------------------------------------- composición

def _luma(array) -> float:
    return float(np.dot(array.reshape(-1, 3).mean(axis=0), (0.299, 0.587, 0.114)))


def _prepare_object(obj, alpha, params: PasteParams, canvas: int):
    """Volteo, giro, recorte ajustado y escalado del objeto y su máscara."""
    if params.flip:
        obj, alpha = obj.transpose(Image.FLIP_LEFT_RIGHT), alpha.transpose(Image.FLIP_LEFT_RIGHT)
    obj = obj.rotate(params.angle, expand=True, resample=Image.BICUBIC)
    alpha = alpha.rotate(params.angle, expand=True, resample=Image.BICUBIC)
    box = alpha.point(lambda v: 255 if v > 127 else 0).getbbox()
    if box is None:
        raise ValueError("máscara vacía tras girar")
    obj, alpha = obj.crop(box), alpha.crop(box)
    size = scaled_size(obj.width, obj.height, params.width_frac, canvas)
    return obj.resize(size, Image.LANCZOS), alpha.resize(size, Image.LANCZOS)


def _pad(obj, alpha, pad: int):
    """Margen alrededor del objeto: color replicado en RGB y transparente en la máscara."""
    rgb = np.pad(np.asarray(obj), ((pad, pad), (pad, pad), (0, 0)), mode="edge")
    mask = np.pad(np.asarray(alpha), pad, mode="constant")
    return Image.fromarray(rgb, "RGB"), Image.fromarray(mask, "L")


def _decontaminate(obj, alpha):
    """Sustituye el color de los píxeles del borde por el del interior cercano (evita halos de fondo)."""
    inner = alpha.point(lambda v: 255 if v > 250 else 0).filter(ImageFilter.MinFilter(3))
    weights = np.asarray(inner, dtype=np.float32)[..., None] / 255.0
    rgb = np.asarray(obj, dtype=np.float32)
    radius = max(2.0, min(obj.size) / 40)
    blur = ImageFilter.GaussianBlur(radius)
    num = np.stack([np.asarray(Image.fromarray((rgb[..., c] * weights[..., 0]).astype(np.uint8)).filter(blur),
                               dtype=np.float32) for c in range(3)], axis=-1)
    den = np.asarray(inner.filter(blur), dtype=np.float32)[..., None] / 255.0
    fill = num / np.maximum(den, 1e-3)
    keep = weights  # interior firme: se conserva el píxel original
    out = np.where((keep > 0) | (den < 0.02), rgb, fill)
    return Image.fromarray(np.clip(out, 0, 255).astype(np.uint8), "RGB")


def compose(obj, alpha, background, params: PasteParams):
    """Pega ``obj`` (RGB) con su máscara ``alpha`` (L) sobre ``background`` (RGB cuadrado)."""
    canvas = background.width
    obj, alpha = _prepare_object(obj, alpha, params, canvas)
    obj, alpha = _pad(obj, alpha, int(params.feather * 3) + 2)  # sitio para que el borde se difumine hacia fuera
    obj = _decontaminate(obj, alpha)
    x, y = placement(canvas, obj.width, obj.height, params.x_frac, params.bottom_frac)

    soft = alpha.filter(ImageFilter.MinFilter(3)).filter(ImageFilter.GaussianBlur(params.feather / 2))
    base = np.asarray(background, dtype=np.float32)

    if params.shadow:
        layer = Image.new("L", (canvas, canvas), 0)
        dx = int(params.shadow_offset * obj.width)
        layer.paste(alpha, (x + dx, y + int(dx * 0.8)))
        layer = layer.filter(ImageFilter.GaussianBlur(max(2.0, obj.width * 0.04)))
        shade = np.asarray(layer, dtype=np.float32)[..., None] / 255.0 * params.shadow_opacity
        base = base * (1.0 - shade)

    region = base[y:y + obj.height, x:x + obj.width]
    inside = np.asarray(alpha, dtype=np.uint8)[:region.shape[0], :region.shape[1]] > 127
    obj_rgb = np.asarray(obj, dtype=np.float32)
    if region.size and inside.any():
        gain = brightness_gain(_luma(obj_rgb[:region.shape[0], :region.shape[1]][inside]), _luma(region))
        obj = Image.fromarray(np.clip(obj_rgb * gain, 0, 255).astype(np.uint8), "RGB")

    out = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8), "RGB")
    out.paste(obj, (x, y), soft)
    return out
