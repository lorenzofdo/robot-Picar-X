"""Métricas del barrido de búsqueda con casos sintéticos (sin ejecutar el runner largo)."""

from __future__ import annotations

import sys
import unittest

sys.path.insert(0, "tools")
import barrido_busqueda as bb  # noqa: E402
from robotica.explore import S_ADVANCE, S_INSPECT, S_WAIT  # noqa: E402


def resultado(**kw) -> bb.Resultado:  # noqa: ANN003
    base = dict(escenario="x", semilla=1, fin="TIEMPO", motivo="", duracion_s=10.0, esquivas=2, recuperaciones=1,
                parado_sin_motivo_s=1.0, parado_max_s=1.0, contactos=0, sep_global_cm=9.0, sep_bajos_cm=9.0,
                cobertura_pct=20.0, basuras_encontradas=1, basuras_total=2, falsas_basuras=0, primera_basura_s=5.0)
    return bb.Resultado(**{**base, **kw})


class MedidorParadaTests(unittest.TestCase):
    def test_parado_sin_motivo_suma_y_guarda_maximo(self) -> None:
        m = bb.MedidorParada()
        for movio in (False, False, True, False):
            m.muestra(0.5, movio, S_ADVANCE)
        self.assertAlmostEqual(m.total_s, 1.5)
        self.assertAlmostEqual(m.maximo_s, 1.0)

    def test_inspeccionar_y_esperar_aviso_no_cuentan(self) -> None:
        m = bb.MedidorParada()
        m.muestra(5.0, False, S_INSPECT)
        m.muestra(5.0, False, S_WAIT)
        self.assertEqual((m.total_s, m.maximo_s), (0.0, 0.0))

    def test_motivo_corta_la_racha(self) -> None:
        m = bb.MedidorParada()
        m.muestra(1.0, False, S_ADVANCE)
        m.muestra(1.0, False, S_INSPECT)
        m.muestra(1.0, False, S_ADVANCE)
        self.assertEqual(m.maximo_s, 1.0)
        self.assertEqual(m.total_s, 2.0)


class ResumenTests(unittest.TestCase):
    def test_clasifica_el_fin(self) -> None:
        self.assertEqual(bb.clasificar_fin("FIN:ATASCADO: esquiva sin éxito"), "ATASCADO")
        self.assertEqual(bb.clasificar_fin("FIN:TIEMPO_AGOTADO"), "TIEMPO")
        self.assertEqual(bb.clasificar_fin("STOPPED:SUPERVISOR"), "STOPPED")

    def test_agrega_por_escenario(self) -> None:
        a = bb.agregar([resultado(), resultado(fin="ATASCADO", contactos=2, sep_global_cm=3.0, primera_basura_s=None,
                                               basuras_encontradas=0, parado_max_s=7.0)])
        self.assertEqual(a["atascados"], 1)
        self.assertEqual(a["contactos_total"], 2)
        self.assertEqual(a["sep_global_min_cm"], 3.0)
        self.assertEqual(a["parado_max_s"], 7.0)
        self.assertEqual(a["primera_basura_media_s"], 5.0)
        self.assertEqual(a["sin_ninguna_basura"], 1)
        self.assertEqual(a["fin"], {"ATASCADO": 1, "TIEMPO": 1})

    def test_agregar_vacio_y_tabla(self) -> None:
        self.assertEqual(bb.agregar([]), {"semillas": 0})
        self.assertIn("escenario", bb.formatear_tabla({"x": [resultado()]}))

    def test_escenarios_validos(self) -> None:
        self.assertGreaterEqual(len(bb._escenarios("todos")), 6)
        self.assertEqual(bb._escenarios("rincon_u, defecto"), ["rincon_u", "defecto"])
        with self.assertRaises(ValueError):
            bb._escenarios("nada")

    def test_ejecucion_corta_de_extremo_a_extremo(self) -> None:
        r = bb.ejecutar_semilla(1, escenario="defecto", segundos=6.0)
        self.assertEqual(r.fin, "TIEMPO")
        self.assertEqual(r.basuras_total, 3)
        self.assertGreater(r.recorrido_cm, 0)
        self.assertGreater(r.cobertura_pct, 0)
        self.assertEqual(r, bb.ejecutar_semilla(1, escenario="defecto", segundos=6.0))  # reproducible

    def test_informe_serializable(self) -> None:
        import json
        json.dumps(bb.informe({"x": [resultado()]}, segundos=1.0, fallos=0.0))


if __name__ == "__main__":
    unittest.main()
