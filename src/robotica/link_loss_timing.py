"""Cronometra la pérdida de enlace a partir de los registros de la misión.

Mide desde el último latido del panel hasta que el software decide parar.
No mide el frenado físico de las ruedas: eso solo se ve en el vídeo.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

LIMIT_S = 2.0  # requisito del reto: estado seguro en ≤2 s


def parse_line(line: str) -> tuple[str, str] | None:
    """Devuelve (hora, evento) si la línea es '[HH:MM:SS.mmm] EVENTO'; si no, None."""
    if not line.startswith("["):
        return None
    cierre = line.find("]")
    if cierre == -1:
        return None
    hora = line[1:cierre]
    evento = line[cierre + 1:].strip()
    return hora, evento


def link_loss_seconds(lines: list[str]) -> float | None:
    """Segundos desde el último latido hasta la parada por LINK_LOST, o None.

    Con varias rondas en el mismo log hay una línea JSON por ronda: vale la primera
    que acabó por LINK_LOST (las demás se saltan).
    """
    for line in lines:
        if not line.startswith("{"):
            continue
        try:
            data = json.loads(line)
        except json.JSONDecodeError:
            continue
        final = data.get("final", {})
        if final.get("stop_source") != "LINK_LOST":
            continue
        reason = final.get("stop_reason") or ""
        _, _, number = reason.partition(":")
        try:
            return float(number)
        except ValueError:
            continue
    return None


def summarize(seconds: list[float], limit: float = LIMIT_S) -> dict[str, float | int]:
    """Resumen de los tiempos: cuántos, cuántos cumplen el límite, media y máximo."""
    if not seconds:
        return {"count": 0, "within_limit": 0, "mean_s": 0.0, "max_s": 0.0}
    return {
        "count": len(seconds),
        "within_limit": sum(1 for s in seconds if s <= limit),
        "mean_s": round(sum(seconds) / len(seconds), 3),
        "max_s": round(max(seconds), 3),
    }


def times_in_folder(folder: Path) -> dict[str, float]:
    """Para cada .log de la carpeta que acabó por LINK_LOST, su tiempo en segundos."""
    results: dict[str, float] = {}
    for log in sorted(folder.glob("*.log")):
        lines = log.read_text(encoding="utf-8", errors="replace").splitlines()
        seconds = link_loss_seconds(lines)
        if seconds is not None:
            results[log.name] = seconds
    return results


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        print("Uso: python -m robotica.link_loss_timing CARPETA_DE_REGISTROS")
        return 2
    folder = Path(args[0])
    if not folder.is_dir():
        print(f"No existe la carpeta: {folder}")
        return 2
    times = times_in_folder(folder)
    for name, seconds in times.items():
        mark = "OK" if seconds <= LIMIT_S else "SUPERA 2 s"
        print(f"{name}: {seconds:.3f} s  {mark}")
    s = summarize(list(times.values()))
    print(
        f"Total {s['count']} - cumplen <= {LIMIT_S:g} s: {s['within_limit']} - "
        f"media {s['mean_s']} s - maximo {s['max_s']} s"
    )
    print("Mide hasta que el software decide parar; el frenado de las ruedas se mide en el vídeo.")
    return 0 if s["count"] and s["within_limit"] == s["count"] else 1


if __name__ == "__main__":
    raise SystemExit(main())