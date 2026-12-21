"""Convierte texturas cenitales en vistas de suelo rasantes (cámara a ~10 cm, 14-27 grados).

Uso: python tools/warp_floor_textures.py <raw> <salida> (necesita numpy y Pillow). Una imagen por textura (1024x768),
con perspectiva, desenfoque progresivo hacia el horizonte y variación de luz.
"""
import random
import sys
from pathlib import Path

from PIL import Image, ImageEnhance, ImageFilter


def perspective_coeffs(src, dst):
    """Coeficientes de Image.transform(PERSPECTIVE) que llevan dst -> src."""
    import numpy as np
    rows = []
    for (x, y), (u, v) in zip(dst, src):
        rows.append([x, y, 1, 0, 0, 0, -u * x, -u * y])
        rows.append([0, 0, 0, x, y, 1, -v * x, -v * y])
    a = np.array(rows, dtype=float)
    b = np.array([c for point in src for c in point], dtype=float)
    return np.linalg.solve(a, b).tolist()


def warp(texture: Image.Image, rng: random.Random, size=(1024, 768)) -> Image.Image:
    w, h = size
    tiled = Image.new("RGB", (texture.width * 3, texture.height * 3))
    for i in range(3):
        for j in range(3):
            tiled.paste(texture, (i * texture.width, j * texture.height))
    tw, th = tiled.size
    # Zona del suelo vista: trapecio ancho arriba (lejos) y estrecho abajo (cerca).
    squeeze = rng.uniform(0.18, 0.32)  # cuánto converge hacia el horizonte
    far = rng.uniform(0.05, 0.25) * th
    src = [(0, far), (tw, far), (tw * (0.5 + squeeze), th), (tw * (0.5 - squeeze), th)]
    dst = [(0, 0), (w, 0), (w, h), (0, h)]
    image = tiled.transform(size, Image.PERSPECTIVE, perspective_coeffs(src, dst), Image.BICUBIC)
    # Desenfoque progresivo: la parte lejana (arriba) más borrosa.
    blurred = image.filter(ImageFilter.GaussianBlur(rng.uniform(1.5, 3.0)))
    mask = Image.linear_gradient("L").resize(size).point(lambda p: 255 - p)
    image = Image.composite(blurred, image, mask)
    image = ImageEnhance.Brightness(image).enhance(rng.uniform(0.7, 1.25))
    image = ImageEnhance.Contrast(image).enhance(rng.uniform(0.85, 1.15))
    return image


def main():
    raw, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    rng = random.Random(42)
    count = 0
    for path in sorted(raw.glob("*.jpg")):
        texture = Image.open(path).convert("RGB")
        warp(texture, rng).save(out / path.name, quality=92)
        count += 1
    (out / "ATTRIBUTION.txt").write_text((raw / "ATTRIBUTION.txt").read_text(encoding="utf-8")
                                         + "Transformadas a perspectiva rasante por el equipo.\n", encoding="utf-8")
    print("fondos rasantes:", count)


if __name__ == "__main__":
    main()
