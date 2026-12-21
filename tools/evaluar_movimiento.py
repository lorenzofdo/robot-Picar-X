"""Banco offline de motion_check; no ordena ni controla motores."""
from __future__ import annotations
import argparse, base64, json, subprocess
from pathlib import Path
from robotica.motion_check import Frame, assess_motion


def read_frame(path: Path) -> Frame:
    data = json.loads(path.read_text(encoding="utf-8"))
    return Frame(base64.b64decode(data["rgb"]), int(data["width"]), int(data["height"]))


def evaluate(samples: list[dict]) -> dict:
    total = hits = false_static = unknown = 0
    for sample in samples:
        evidence = assess_motion(read_frame(Path(sample["before"])), read_frame(Path(sample["after"])))
        expected = bool(sample["moving"]); total += 1; hits += evidence.moving is expected
        false_static += expected and evidence.moving is False; unknown += evidence.moving is None
    return {"total": total, "aciertos": hits, "falsos_no_avanza": false_static, "casos_none": unknown}


def capture(output: Path) -> None:
    """Pide una foto a rpicam-still; solo cámara, nunca motores."""
    subprocess.run(["rpicam-still", "-n", "-o", str(output)], check=True)


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--muestras", type=Path); parser.add_argument("--capturar", type=Path)
    args = parser.parse_args()
    if args.capturar: capture(args.capturar); return 0
    if not args.muestras: parser.error("indica --muestras o --capturar")
    print(json.dumps(evaluate(json.loads(args.muestras.read_text(encoding="utf-8"))))); return 0
if __name__ == "__main__": raise SystemExit(main())
