"""Resume mediciones manuales del ultrasonido; lectura y registro, sin motores."""
from __future__ import annotations
import argparse, json, math
from pathlib import Path

def summarise(rows: list[dict]) -> dict:
    groups: dict[str, list[float | None]] = {}
    for row in rows:
        key = f"{row.get('distance_cm')}cm/{row.get('angle_deg')}deg/{row.get('material')}"
        groups.setdefault(key, []).append(row.get("reading_cm"))
    result = {}
    for key, values in groups.items():
        ok = [float(x) for x in values if isinstance(x, (int, float)) and math.isfinite(x)]
        mean = sum(ok) / len(ok) if ok else None
        noise = (sum((x - mean) ** 2 for x in ok) / len(ok)) ** .5 if mean is not None else None
        result[key] = {"invalid_pct": round(100 * (len(values)-len(ok))/len(values), 1), "noise_cm": round(noise, 2) if noise is not None else None}
    return {"cases": result, "proposal": "Ajustar RangeFilter solo tras repetir estas mediciones en el robot."}

def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("lecturas", type=Path); parser.add_argument("--salida", type=Path, required=True)
    args=parser.parse_args(); rows=[json.loads(x) for x in args.lecturas.read_text(encoding="utf-8").splitlines() if x]
    args.salida.write_text(json.dumps(summarise(rows), indent=2), encoding="utf-8"); return 0
if __name__ == "__main__": raise SystemExit(main())
