"""CLI de la app de incidencias: host seguro por defecto, aviso LAN y ayuda."""

import contextlib
import io
import unittest

from robotica.incident_app_cli import build_parser, lan_warning


class CliSecurityTests(unittest.TestCase):
    def test_default_host_is_loopback(self):
        self.assertEqual(build_parser().parse_args([]).host, "127.0.0.1")

    def test_no_warning_for_loopback(self):
        for host in ("127.0.0.1", "localhost", "::1"):
            self.assertIsNone(lan_warning(host), host)

    def test_lan_host_warns_about_wpa2_and_cleartext_tokens(self):
        for host in ("0.0.0.0", "192.168.1.5", "::"):
            text = lan_warning(host)
            self.assertIsNotNone(text, host)
            self.assertIn("WPA2", text)
            self.assertIn("claro", text)

    def test_help_mentions_lan_flag_and_external_photo_warning(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), self.assertRaises(SystemExit):
            build_parser().parse_args(["--help"])
        text = out.getvalue()
        self.assertIn("0.0.0.0", text)
        self.assertIn("API externa", text)
        self.assertIn("app_users", text)


if __name__ == "__main__":
    unittest.main()
