"""Fuzz determinista del parser de veredictos externos."""

import json
import random
import unittest

from robotica.doubt_judge import parse_judgement


class FuzzDoubtJudgeTests(unittest.TestCase):
    def test_textos_hostiles_no_lanzan(self) -> None:
        rng = random.Random(2603)
        samples = ["", "{", "[" * 500, "\ud83d\ude00", "{\"es_residuo\": true}" * 2]
        samples.extend("".join(chr(rng.randrange(32, 127)) for _ in range(rng.randrange(0, 900))) for _ in range(100))
        for text in samples:
            with self.subTest(size=len(text)):
                self.assertIn(parse_judgement(text), (None, parse_judgement(text)))

    def test_json_valido_sigue_devolviendo_veredicto(self) -> None:
        text = json.dumps({"es_residuo": True, "categoria": "plastico", "suelo_seguro": False,
                           "motivo": "prueba", "confianza": 90})
        self.assertTrue(parse_judgement(text).is_waste)
