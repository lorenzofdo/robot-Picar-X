import tempfile
import unittest
from pathlib import Path

from robotica.link_loss_timing import link_loss_seconds, parse_line, summarize, times_in_folder


class ParseLineTests(unittest.TestCase):
    def test_line_with_time_and_event(self):
        self.assertEqual(
            parse_line("[18:51:15.876] SAFE_STOPPED:STOPPED:LINK_LOST"),
            ("18:51:15.876", "SAFE_STOPPED:STOPPED:LINK_LOST"),
        )

    def test_line_without_bracket_returns_none(self):
        self.assertIsNone(parse_line("Panel web: error en una petición"))

    def test_line_without_closing_bracket_returns_none(self):
        self.assertIsNone(parse_line("[18:51:15.876 SIN CIERRE"))


class LinkLossSecondsTests(unittest.TestCase):
    def test_reads_heartbeat_age_when_link_lost(self):
        lines = [
            "[18:51:15.876] SAFE_STOPPED:STOPPED:LINK_LOST",
            '{"final": {"stop_source": "LINK_LOST", "stop_reason": "PANEL_HEARTBEAT_AGE:1.0129"}}',
        ]
        self.assertAlmostEqual(link_loss_seconds(lines), 1.0129)

    def test_other_stop_source_returns_none(self):
        lines = ['{"final": {"stop_source": "PANEL", "stop_reason": "BUTTON"}}']
        self.assertIsNone(link_loss_seconds(lines))

    def test_unknown_age_returns_none(self):
        lines = ['{"final": {"stop_source": "LINK_LOST", "stop_reason": "PANEL_HEARTBEAT_AGE:None"}}']
        self.assertIsNone(link_loss_seconds(lines))

    def test_no_json_line_returns_none(self):
        self.assertIsNone(link_loss_seconds(["Panel web: error en una petición"]))


class SummarizeTests(unittest.TestCase):
    def test_counts_within_limit_mean_and_max(self):
        s = summarize([1.0, 1.5, 2.5])
        self.assertEqual(s["count"], 3)
        self.assertEqual(s["within_limit"], 2)
        self.assertAlmostEqual(s["mean_s"], 1.667)
        self.assertAlmostEqual(s["max_s"], 2.5)

    def test_exactly_two_seconds_counts_as_within(self):
        self.assertEqual(summarize([2.0])["within_limit"], 1)

    def test_empty_list(self):
        self.assertEqual(summarize([])["count"], 0)


class TimesInFolderTests(unittest.TestCase):
    def test_only_link_lost_logs_are_counted(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "corte.log").write_text(
                '{"final": {"stop_source": "LINK_LOST", "stop_reason": "PANEL_HEARTBEAT_AGE:1.2"}}\n',
                encoding="utf-8",
            )
            (folder / "panel.log").write_text(
                '{"final": {"stop_source": "PANEL", "stop_reason": "BUTTON"}}\n',
                encoding="utf-8",
            )
            (folder / "notas.txt").write_text("no es un log", encoding="utf-8")
            self.assertEqual(times_in_folder(folder), {"corte.log": 1.2})



class MultiRoundTests(unittest.TestCase):
    def test_later_round_with_link_lost_is_found(self):
        lines = [
            '{"final": {"stop_source": null, "stop_reason": null}}',
            '[12:00:01.000] ROUND_READY:2',
            '{"final": {"stop_source": "LINK_LOST", "stop_reason": "PANEL_HEARTBEAT_AGE:0.61"}}',
        ]
        self.assertEqual(link_loss_seconds(lines), 0.61)

    def test_main_prints_ascii_safe_summary(self):
        import io
        from contextlib import redirect_stdout
        from robotica.link_loss_timing import main
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "a.log").write_text(
                '{"final": {"stop_source": "LINK_LOST", "stop_reason": "PANEL_HEARTBEAT_AGE:0.6"}}\n', encoding="utf-8")
            out = io.StringIO()
            with redirect_stdout(out):
                self.assertEqual(main([tmp]), 0)
        out.getvalue().encode("cp1252")  # no debe lanzar en la consola de Windows

if __name__ == "__main__":
    unittest.main()