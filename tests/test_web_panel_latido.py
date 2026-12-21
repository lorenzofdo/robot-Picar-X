"""Panel: si no se puede escribir panel.hb, se avisa (una vez por cambio) y se ve en /api/estado."""

import unittest

from robotica.control_bus import ControlBus
from robotica.stop_arbiter import StopArbiter
from robotica.web_panel import build_panel

TOKEN = "clave-de-prueba"


class LatidoSupervisorTests(unittest.TestCase):
    def make(self, results):
        seq = iter(results)

        def beat():
            value = next(seq)
            if isinstance(value, Exception):
                raise value
            return value

        server = build_panel(ControlBus(arbiter=StopArbiter()), host="127.0.0.1", port=0, token=TOKEN,
                             on_heartbeat=beat)
        self.addCleanup(server._httpd.server_close)
        return server

    def test_sin_latidos_no_hay_campo(self):
        server = self.make([])
        self.assertNotIn("latido_supervisor_ok", server.state_payload())

    def test_fallo_se_ve_en_estado_y_se_avisa_solo_al_cambiar(self):
        server = self.make([True, False, False, False, True, True])
        server.handle_heartbeat()
        self.assertIs(server.state_payload()["latido_supervisor_ok"], True)
        with self.assertLogs("robotica.web_panel", level="WARNING") as logs:
            for _ in range(3):
                server.handle_heartbeat()
        self.assertIs(server.state_payload()["latido_supervisor_ok"], False)
        self.assertEqual(len([r for r in logs.records if "panel.hb" in r.getMessage()]), 1)
        with self.assertLogs("robotica.web_panel", level="INFO") as logs:
            server.handle_heartbeat()
            server.handle_heartbeat()
        self.assertIs(server.state_payload()["latido_supervisor_ok"], True)
        self.assertEqual(len([r for r in logs.records if "panel.hb" in r.getMessage()]), 1)

    def test_excepcion_cuenta_como_fallo(self):
        server = self.make([RuntimeError("disco")])
        with self.assertLogs("robotica.web_panel", level="WARNING"):
            server.handle_heartbeat()
        self.assertIs(server.state_payload()["latido_supervisor_ok"], False)

    def test_callback_sin_resultado_no_cambia_el_estado(self):
        server = self.make([None])
        server.handle_heartbeat()
        self.assertNotIn("latido_supervisor_ok", server.state_payload())


if __name__ == "__main__":
    unittest.main()
