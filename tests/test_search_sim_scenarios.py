"""Escenarios del mundo simulado de búsqueda: se construyen y hacen lo que dicen."""

from __future__ import annotations

import unittest

from robotica.search_sim import SCENARIOS, Rect, SearchWorld, SearchWorldConfig, scenario_layout


class Clock:
    t = 0.0

    def __call__(self) -> float:
        return self.t


def mundo(config: SearchWorldConfig) -> tuple[SearchWorld, Clock]:
    clock = Clock()
    return SearchWorld(config, clock=clock), clock


def avanzar(world: SearchWorld, clock: Clock, segundos: float, paso: float = 0.1) -> None:
    for _ in range(round(segundos / paso)):
        clock.t += paso
        world.update()


class EscenariosTests(unittest.TestCase):
    def test_todos_se_construyen_y_son_reproducibles(self) -> None:
        for nombre in SCENARIOS:
            with self.subTest(nombre):
                a, b = scenario_layout(nombre, seed=3), scenario_layout(nombre, seed=3)
                self.assertEqual(a, b)
                self.assertEqual(a.seed, 3)
                self.assertTrue(a.residues)
                world, _ = mundo(a)
                self.assertIsNotNone(world.grab_frame())

    def test_nombre_desconocido(self) -> None:
        with self.assertRaises(ValueError):
            scenario_layout("no_existe")

    def test_rincon_u_cierra_el_paso_delante(self) -> None:
        world, _ = mundo(scenario_layout("rincon_u", invalid_prob=0.0))
        self.assertGreater(len(world.config.tall), 2)
        self.assertEqual(len(world.config.vanishing), 0)

    def test_caja_baja_es_invisible_al_ultrasonido(self) -> None:
        cfg = scenario_layout("caja_baja_lateral", invalid_prob=0.0)
        self.assertFalse(cfg.tall)
        self.assertTrue(cfg.low)

    def test_ultrasonido_roto_siempre_none(self) -> None:
        world, clock = mundo(scenario_layout("ultrasonido_roto", invalid_prob=0.0))
        self.assertTrue(all(world.read_distance() is None for _ in range(20)))

    def test_cono_ultrasonido_por_defecto_conserva_mas_menos_diez_grados(self) -> None:
        self.assertEqual(SearchWorldConfig().us_cone_deg, 20.0)

    def test_cono_ancho_ve_obstaculo_lateral_que_el_estrecho_no_ve(self) -> None:
        # Obstaculo a ~100 cm y ~8,5-14 grados de la proa: solo lo alcanza el rayo de +-10 grados.
        lateral = (Rect(100, 15, 110, 25),)
        ancho, _ = mundo(SearchWorldConfig(tall=lateral, invalid_prob=0.0, us_cone_deg=20.0))
        estrecho, _ = mundo(SearchWorldConfig(tall=lateral, invalid_prob=0.0, us_cone_deg=10.0))
        self.assertLess(ancho.read_distance(), 110.0)
        self.assertGreater(estrecho.read_distance() or 1e9, 150.0)

    def test_obstaculo_retirado_desaparece(self) -> None:
        world, clock = mundo(scenario_layout("obstaculo_retirado", invalid_prob=0.0))
        self.assertLess(world.read_distance(), 80.0)
        avanzar(world, clock, 50.0, 1.0)
        self.assertIsNone(world.read_distance())  # pared a 370 cm: fuera de alcance (300)

    def test_rueda_bloqueada_no_avanza_hasta_retroceder(self) -> None:
        cfg = SearchWorldConfig(stuck_from_s=1.0, stuck_release_back_s=1.0, tall=(Rect(500, 0, 510, 5),))
        world, clock = mundo(cfg)
        world.drive_forward(1.0)
        avanzar(world, clock, 2.0)
        recorrido = world.travelled_cm
        self.assertTrue(world.wheel_stuck)
        self.assertIsNone(world.read_distance())
        avanzar(world, clock, 2.0)
        self.assertEqual(world.travelled_cm, recorrido)  # atrapado: aunque se ordene
        world.drive_backward(1.0)
        avanzar(world, clock, 1.5)
        self.assertFalse(world.wheel_stuck)
        world.drive_forward(1.0)
        avanzar(world, clock, 0.5)
        self.assertGreater(world.travelled_cm, recorrido)

    def test_cobertura_cuenta_celdas_pisadas(self) -> None:
        world, clock = mundo(SearchWorldConfig())
        inicial = world.coverage_fraction()
        world.drive_forward(1.0)
        avanzar(world, clock, 3.0)
        self.assertGreater(world.coverage_fraction(), inicial)
        self.assertLessEqual(world.coverage_fraction(), 1.0)


if __name__ == "__main__":
    unittest.main()
