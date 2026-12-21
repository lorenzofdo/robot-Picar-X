"""Dedup de incidencias por la posición ESTIMADA del residuo (misma ejecución y registro)."""

from __future__ import annotations

import unittest

from robotica.search_runner import _projected
from test_search_runner import NoInspector, make_runner


class RegistryInspector(NoInspector):
    def __init__(self, spots) -> None:  # noqa: ANN001
        self.spots = spots

    def recorded_locations(self):  # noqa: ANN201
        return list(self.spots)


class DedupTests(unittest.TestCase):
    def test_mismo_residuo_visto_desde_dos_lados_cuenta_una_vez(self) -> None:
        runner, *_ = make_runner()
        first = (40.0, 0.0, 0.0)
        self.assertIsNone(runner._suppress_incident(first))  # noqa: SLF001
        runner._incident_xy.append(_projected(first))  # noqa: SLF001
        self.assertIn("cm", runner._suppress_incident((170.0, 0.0, 180.0)))  # noqa: SLF001 - desde el otro lado

    def test_residuo_distinto_a_mas_de_40_cm_no_se_suprime(self) -> None:
        runner, *_ = make_runner()
        runner._incident_xy.append(_projected((40.0, 0.0, 0.0)))  # noqa: SLF001
        self.assertIsNone(runner._suppress_incident((40.0, 150.0, 0.0)))  # noqa: SLF001

    def test_cuenta_las_incidencias_abiertas_del_registro(self) -> None:
        inspector = RegistryInspector([(40.0, 0.0, 0.0)])
        runner, *_ = make_runner(inspector=inspector)
        self.assertIn("cm", runner._suppress_incident((170.0, 0.0, 180.0)))  # noqa: SLF001
        self.assertIsNone(runner._suppress_incident((170.0, 200.0, 180.0)))  # noqa: SLF001

    def test_registro_ilegible_no_rompe_la_politica(self) -> None:
        class Broken(NoInspector):
            def recorded_locations(self):  # noqa: ANN201
                raise OSError("disco")
        runner, *_ = make_runner(inspector=Broken())
        self.assertIsNone(runner._suppress_incident((10.0, 0.0, 0.0)))  # noqa: SLF001


if __name__ == "__main__":
    unittest.main()
