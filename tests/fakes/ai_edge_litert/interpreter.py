"""``Interpreter`` falso con la API que usa ``vision_model.TfliteImageClassifier``.

Las etiquetas se leen del ``labels.txt`` junto al modelo. La clase ganadora la fija
``FAKE_IA_CLASS`` (por defecto ``sin_residuo``, con 0,93 de probabilidad). Cada ``invoke``
se registra en el JSONL de ``FAKE_ROBOT_HAT_LOG`` (``src`` = ``ai_edge_litert``).
"""

import json
import os
import time
from pathlib import Path

WINNER_SCORE = 0.93


def _log(event: str, **fields) -> None:
    path = os.environ.get("FAKE_ROBOT_HAT_LOG")
    if path:
        with open(path, "a", encoding="utf-8") as handle:
            handle.write(json.dumps({"t": time.monotonic(), "src": "ai_edge_litert", "ev": event, **fields}) + "\n")


class Interpreter:
    def __init__(self, model_path=None, num_threads=None, **kwargs):
        if not Path(model_path).is_file():
            raise ValueError("Could not open model")
        labels = [line.strip() for line in (Path(model_path).parent / "labels.txt").read_text(
            encoding="utf-8").splitlines() if line.strip()]
        self._labels = labels
        self._classes = len(labels)

    def allocate_tensors(self):
        return None

    def get_input_details(self):
        return [{"index": 0, "shape": [1, 8, 8, 3], "dtype": "float32", "quantization": (0.0, 0)}]

    def get_output_details(self):
        return [{"index": 1, "shape": [1, self._classes], "dtype": "float32", "quantization": (0.0, 0)}]

    def set_tensor(self, index, tensor):
        return None

    def invoke(self):
        _log("invoke")

    def get_tensor(self, index):
        winner = os.environ.get("FAKE_IA_CLASS", "sin_residuo")
        rest = (1.0 - WINNER_SCORE) / max(1, self._classes - 1)
        return [[WINNER_SCORE if label == winner else rest for label in self._labels]]
