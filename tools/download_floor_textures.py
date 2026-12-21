"""Descarga texturas de suelo de interior de Poly Haven (CC0 1.0) para usarlas como fondos.

    python tools/download_floor_textures.py <destino>

Usa la API pública de Poly Haven (https://polyhaven.com/license: CC0). Filtra
suelos de interior (baldosa, parqué, linóleo, moqueta...) y descarta exteriores.
Descarga el mapa Diffuse a 1k en JPG y escribe ATTRIBUTION.txt. Idempotente.
"""
import json
import re
import sys
import time
import urllib.request
from pathlib import Path

UA = {"User-Agent": "uax-robot-dataset-script"}
DEST = Path(sys.argv[1])
INDOOR = re.compile(r"tile|floor|parquet|linoleum|laminate|carpet|marble|terrazzo|plank|vinyl|rubber|granite|wood")
OUTDOOR = re.compile(r"asphalt|cobble|gravel|dirt|moss|mud|grass|rock|riverbed|pavement|pavers|crosswalk|sand|ground|path|leaves|forest|snow|aerial|soil")


def get_json(url):
    with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=30) as r:
        return json.loads(r.read().decode("utf-8"))


def main():
    DEST.mkdir(parents=True, exist_ok=True)
    assets = get_json("https://api.polyhaven.com/assets?type=textures&categories=floor")
    names = sorted(n for n in assets if INDOOR.search(n) and not OUTDOOR.search(n))
    print(len(names), "texturas de interior")
    ok = 0
    for name in names:
        target = DEST / f"{name}.jpg"
        if target.exists():
            ok += 1
            continue
        try:
            files = get_json(f"https://api.polyhaven.com/files/{name}")
            url = files["Diffuse"]["1k"]["jpg"]["url"]
            with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=60) as r:
                target.write_bytes(r.read())
            ok += 1
            time.sleep(0.2)
        except Exception as error:  # textura sin mapa difuso 1k: se omite
            print("omitida", name, type(error).__name__)
    (DEST / "ATTRIBUTION.txt").write_text(
        "Texturas de suelo de Poly Haven (https://polyhaven.com), licencia CC0 1.0 "
        "(https://polyhaven.com/license). Mapa Diffuse a 1k.\n" + "\n".join(names) + "\n",
        encoding="utf-8")
    print("descargadas", ok)


if __name__ == "__main__":
    main()
