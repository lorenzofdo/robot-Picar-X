"""Pruebas de evaluación offline de una función de suelo."""

import sys
import unittest

sys.path.insert(0, "tools")
from evaluar_suelo import evaluate, threshold_sweep


def assessor(rgb: bytes, width: int, height: int) -> tuple[bool | None, float]:
    if rgb == b"?":
        return None, 0.0
    return rgb == b"B", 0.9 if rgb == b"B" else 0.1


class EvaluarSueloTests(unittest.TestCase):
    def test_informa_matriz_y_no_concluyentes(self) -> None:
        rows = [(b"B", 1, 1, "bloqueado"), (b"L", 1, 1, "libre"), (b"?", 1, 1, "dudoso")]
        report = evaluate(rows, assessor)
        self.assertEqual(report["true_positive"], 1)
        self.assertEqual(report["true_negative"], 1)
        self.assertEqual(report["nonconclusive"], 1)
        self.assertEqual(report["nonconclusive_pct"], 33.33)

    def test_barrido_prioriza_precision_minima(self) -> None:
        rows = [(b"B", 1, 1, "bloqueado"), (b"L", 1, 1, "libre")]
        result = threshold_sweep(rows, assessor, [0.1, 0.5, 0.9])
        self.assertEqual(result["threshold"], 0.5)
        self.assertEqual(result["recall_blocked"], 1.0)


if __name__ == "__main__":
    unittest.main()
