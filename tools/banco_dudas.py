"""Banco sintético de dudas: solo inspección y API falsa local."""
from __future__ import annotations

import argparse
import json
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "tools")]

from api_falsa import FakeApiServer
from robotica.doubt_judge import judge
from robotica.external_client import ApiConfig


@dataclass(frozen=True)
class LocalPrediction:
    confidence: float
    category: str
    decision: str = "INCIDENCIA"
    scores: dict = field(default_factory=dict)


CASES = (("papel_plano", LocalPrediction(.9, "carton_papel"), False),
         ("sombra", LocalPrediction(.1, "sin_residuo", scores={"sin_residuo": .9}), False),
         ("cable", LocalPrediction(.6, "otros_residuos"), True))
MODES = {"acierta": "siempre-residuo", "falla": "nunca", "caida": "error500"}


def _jpeg() -> bytes:
    sof = b"\xff\xc0\x00\x0b\x08\x00\x20\x00\x20\x01\x01\x11\x00"
    sos = b"\xff\xda\x00\x08\x01\x01\x00\x00\x3f\x00"
    return b"\xff\xd8" + sof + sos + b"\x55" * 2048 + b"\xff\xd9"


def _config(server: FakeApiServer) -> ApiConfig:
    return ApiConfig("openai", server.base_url, "api-falsa-model", "local", timeout_s=1.0)


def _run_mode(label: str) -> dict:
    matrix: dict[str, int] = {}; failures = 0
    with tempfile.TemporaryDirectory() as directory, FakeApiServer(mode=MODES[label]) as server:
        photo = Path(directory) / "sintetica.jpg"; photo.write_bytes(_jpeg())
        for name, local, floor_doubt in CASES:
            verdict = judge(local, image_path=photo, floor_doubt=floor_doubt, api_config=_config(server))
            key = f"{name}:marcar={verdict.mark}:seguir={verdict.keep_moving}"
            matrix[key] = matrix.get(key, 0) + 1
            failures += verdict.api_state != "OK"
    return {"matriz": matrix, "api_fallos": failures}


def run_bank() -> dict:
    return {label: _run_mode(label) for label in MODES}


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--salida", type=Path, required=True)
    args = parser.parse_args(); result = run_bank()
    args.salida.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False)); return 0


if __name__ == "__main__": raise SystemExit(main())
