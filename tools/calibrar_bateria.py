"""Registra y resume batería; el movimiento de banco lo hace una persona."""
from __future__ import annotations
import argparse, json
from pathlib import Path

def summarise(rows: list[dict]) -> dict:
    pairs = [(float(r["hat_v"]), float(r["multimeter_v"])) for r in rows if "hat_v" in r and "multimeter_v" in r]
    offset = sum(real - hat for hat, real in pairs) / len(pairs) if pairs else None
    values = [float(r["hat_v"]) for r in rows if "hat_v" in r]
    return {"samples": len(rows), "offset_adc_v": round(offset, 3) if offset is not None else None,
            "min_hat_v": min(values) if values else None, "recommended_low_v": 7.0,
            "recommended_critical_v": 6.6, "recommended_start_v": 7.2, "provisional": True}

def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("lecturas", type=Path); parser.add_argument("--salida", type=Path, required=True)
    args = parser.parse_args(); rows = [json.loads(x) for x in args.lecturas.read_text(encoding="utf-8").splitlines() if x]
    args.salida.write_text(json.dumps(summarise(rows), indent=2), encoding="utf-8"); return 0
if __name__ == "__main__": raise SystemExit(main())
