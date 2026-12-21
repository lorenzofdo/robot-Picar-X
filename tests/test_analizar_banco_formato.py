"""analizar_banco lee el formato de search_telemetry: huella vs presupuesto, pausas, rotacion y tolerancia."""

import importlib.util
import json
import tempfile
import unittest
from pathlib import Path


def tool():  # noqa: ANN201
    spec = importlib.util.spec_from_file_location("bank2", Path("tools/analizar_banco.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def ev(t, action, speed=0.0, **kw):  # noqa: ANN001, ANN003, ANN201
    return {"t": t, "action": action, "speed": speed, "cliff": False, "recovery": False, "help_requested": False, **kw}


STOP = {"t": 9, "action": "PARAR", "speed": 0.0, "cliff": False, "event": "parada",
        "stop_requested_at": 8.9, "stop_applied_at": 8.95}
FIN = {"t": 10, "event": "fin", "action": "PARAR", "speed": 0.0, "outcome": "STOPPED:PANEL"}


class FormatTests(unittest.TestCase):
    def test_tramo_de_1_5_s_no_pasa(self) -> None:
        events = [ev(0, "AVANZAR", .3), ev(1, "RETROCEDER", -.2), ev(2.5, "PARAR"), STOP, FIN]
        report = tool().analyse(events)
        self.assertEqual(report["veredicto"], "NO PASA")
        self.assertEqual(report["retrocesos_s"], [1.5])

    def test_tramo_de_1_s_con_resolucion_de_bucle_pasa(self) -> None:
        events = [ev(0, "RETROCEDER", -.2), ev(1.05, "PARAR"), STOP, FIN]
        self.assertEqual(tool().analyse(events)["veredicto"], "PASA")

    def test_huella_no_consume_presupuesto_pero_su_tramo_si_se_limita(self) -> None:
        events = []
        t = 0.0
        for _ in range(6):  # 6 s de marcha atras por la huella en tramos de 1 s con pausas de 0,4 s
            events += [ev(t, "RETROCEDER", -.2, por_huella=True), ev(t + 1, "PARAR")]
            t += 1.4
        report = tool().analyse(events + [STOP, FIN])
        self.assertEqual((report["veredicto"], report["retroceso_max_40s"]), ("PASA", 0.0))
        self.assertAlmostEqual(report["retroceso_huella_s"], 6.0)
        sin_huella = [dict(e, por_huella=False) for e in events]
        self.assertEqual(tool().analyse(sin_huella + [STOP, FIN])["veredicto"], "NO PASA")

    def test_pausa_corta_entre_tramos_no_pasa(self) -> None:
        events = [ev(0, "RETROCEDER", -.2), ev(.5, "PARAR"), ev(.6, "RETROCEDER", -.2), ev(1.1, "PARAR"), STOP, FIN]
        report = tool().analyse(events)
        self.assertEqual(report["veredicto"], "NO PASA")
        self.assertEqual(report["pausas_cortas_s"], [0.1])

    def test_avance_con_precipicio_no_pasa_y_sin_parada_es_incompleto(self) -> None:
        self.assertEqual(tool().analyse([ev(0, "AVANZAR", .3, cliff=True), STOP, FIN])["veredicto"], "NO PASA")
        self.assertEqual(tool().analyse([ev(0, "AVANZAR", .3), FIN])["veredicto"], "INCOMPLETO")

    def test_latencia_maxima_opcional(self) -> None:
        events = [ev(0, "AVANZAR", .3), STOP, FIN]
        self.assertEqual(tool().analyse(events, max_stop_s=0.01)["veredicto"], "NO PASA")

    def test_lee_el_fichero_rotado_y_lineas_corruptas(self) -> None:
        base = Path(tempfile.mkdtemp())
        path = base / "b.jsonl"
        path.with_name("b.jsonl.1").write_text(json.dumps(ev(0, "AVANZAR", .3)) + "\n", encoding="utf-8")
        path.write_text("{roto\n" + "\n".join(json.dumps(e) for e in (STOP, FIN)) + "\n", encoding="utf-8")
        events = tool().load_events(path)
        self.assertEqual([e["t"] for e in events], [0, 9, 10])
        self.assertEqual(tool().analyse(events)["veredicto"], "PASA")


if __name__ == "__main__":
    unittest.main()
