from __future__ import annotations

from contextlib import contextmanager
import queue
import time
import unittest

from robotica.stop_arbiter import StopArbiter, StopSource
from robotica.stop_sources import (
    HatButtonStopSource,
    KeyboardStopSource,
    parse_pinctrl_level,
    read_pinctrl_level,
    start_stop_sources,
    stop_all,
)


class FakeStream:
    def __init__(self, tty: bool = True) -> None:
        self._tty = tty

    def isatty(self) -> bool:
        return self._tty


class Terminal:
    """Fábrica de terminal falsa: entrega las teclas de una cola y anota la restauración."""

    def __init__(self, keys: list[str | None], fail_on_enter: bool = False) -> None:
        self.queue: queue.Queue = queue.Queue()
        for key in keys:
            self.queue.put(key)
        self.entered = 0
        self.restored = 0
        self.fail_on_enter = fail_on_enter

    @contextmanager
    def __call__(self, _stream):
        if self.fail_on_enter:
            raise OSError("sin termios")
        self.entered += 1

        def read(timeout: float):
            try:
                return self.queue.get(timeout=min(timeout, 0.02))
            except queue.Empty:
                return ""

        try:
            yield read
        finally:
            self.restored += 1


def wait_for(predicate, timeout: float = 2.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.005)
    return predicate()


class KeyboardStopSourceTests(unittest.TestCase):
    def setUp(self) -> None:
        self.arbiter = StopArbiter()
        self.logs: list[str] = []

    def make(self, terminal: Terminal, **kw) -> KeyboardStopSource:
        return KeyboardStopSource(self.arbiter, stream=FakeStream(), terminal_factory=terminal,
                                  log=self.logs.append, **kw)

    def test_space_latches_with_reason_and_restores_terminal(self) -> None:
        terminal = Terminal(["x", "\n", " "])
        source = self.make(terminal)
        self.assertTrue(source.start())
        self.assertTrue(wait_for(self.arbiter))
        self.assertTrue(wait_for(lambda: terminal.restored == 1))
        event = self.arbiter.latched
        self.assertEqual((event.source, event.reason), (StopSource.KEYBOARD, "KEY_SPACE"))
        source.stop()
        self.assertEqual(terminal.restored, 1)

    def test_p_and_s_are_accepted_case_insensitively_by_default(self) -> None:
        for key, reason in (("p", "KEY_P"), ("P", "KEY_P"), ("S", "KEY_S")):
            with self.subTest(key=key):
                arbiter = StopArbiter()
                source = KeyboardStopSource(arbiter, stream=FakeStream(), terminal_factory=Terminal([key]),
                                            log=self.logs.append)
                source.start()
                self.assertTrue(wait_for(arbiter))
                self.assertEqual(arbiter.latched.reason, reason)
                source.stop()

    def test_space_inside_multibyte_chunk_still_stops(self) -> None:
        # Una flecha (ESC [ A) seguida de ESPACIO llega en un solo bloque de bytes.
        terminal = Terminal(["[A "])
        source = self.make(terminal)
        self.assertTrue(source.start())
        self.assertTrue(wait_for(self.arbiter))
        self.assertEqual(self.arbiter.latched.reason, "KEY_SPACE")
        source.stop()

    def test_action_key_runs_without_stopping_and_space_still_stops(self) -> None:
        calls: list[int] = []
        terminal = Terminal(["r", "R"])
        source = self.make(terminal, action_keys={"r": lambda: calls.append(1), "R": lambda: calls.append(2)})
        self.assertTrue(source.start())
        self.assertTrue(wait_for(lambda: calls == [1, 2]))
        self.assertFalse(self.arbiter())
        terminal.queue.put("r ")  # acción y ESPACIO en el mismo bloque: la parada manda
        self.assertTrue(wait_for(self.arbiter))
        self.assertEqual(self.arbiter.latched.reason, "KEY_SPACE")
        self.assertEqual(calls, [1, 2])
        source.stop()

    def test_action_keys_cannot_reuse_stop_keys_and_failures_are_contained(self) -> None:
        with self.assertRaises(ValueError):
            self.make(Terminal([]), action_keys={" ": lambda: None})

        def boom() -> None:
            raise RuntimeError("x")
        terminal = Terminal(["r", " "])
        source = self.make(terminal, action_keys={"r": boom})
        source.start()
        self.assertTrue(wait_for(self.arbiter))
        source.stop()

    def test_other_keys_are_ignored(self) -> None:
        terminal = Terminal(["a", "q", "1", "\x1b"])
        source = self.make(terminal)
        self.assertTrue(source.start())
        time.sleep(0.15)
        self.assertFalse(self.arbiter())
        source.stop()
        self.assertEqual(terminal.restored, 1)

    def test_custom_keys_only(self) -> None:
        terminal = Terminal([" ", "p", "z"])
        source = self.make(terminal, keys=("z",))
        source.start()
        self.assertTrue(wait_for(self.arbiter))
        self.assertEqual(self.arbiter.latched.reason, "KEY_Z")
        source.stop()

    def test_not_a_tty_is_inactive_and_logged(self) -> None:
        terminal = Terminal([" "])
        source = KeyboardStopSource(self.arbiter, stream=FakeStream(tty=False), terminal_factory=terminal,
                                    log=self.logs.append)
        self.assertFalse(source.start())
        self.assertFalse(source.active)
        self.assertEqual(terminal.entered, 0)
        self.assertFalse(self.arbiter())
        self.assertTrue(any("TTY" in line for line in self.logs))

    def test_terminal_setup_failure_is_inactive(self) -> None:
        source = self.make(Terminal([], fail_on_enter=True))
        self.assertFalse(source.start())
        self.assertFalse(self.arbiter())
        self.assertTrue(self.logs)

    def test_stop_restores_terminal_and_is_idempotent(self) -> None:
        terminal = Terminal([])
        source = self.make(terminal)
        self.assertTrue(source.start())
        source.stop()
        source.stop()
        self.assertEqual(terminal.restored, 1)
        self.assertFalse(source.active)

    def test_end_of_input_after_start_requests_keyboard_lost(self) -> None:
        # Se cerró la terminal (SSH caído) con la misión en marcha: la tecla ya no
        # puede parar, así que se para (igual que HAT_BUTTON_LOST).
        terminal = Terminal([None])
        source = self.make(terminal)
        self.assertTrue(source.start())
        self.assertTrue(wait_for(self.arbiter))
        self.assertTrue(wait_for(lambda: terminal.restored == 1))
        event = self.arbiter.latched
        self.assertEqual((event.source, event.reason), (StopSource.KEYBOARD, "KEYBOARD_LOST"))
        self.assertTrue(any("fin de la entrada" in line for line in self.logs))
        source.stop()

    def test_read_exception_after_start_requests_keyboard_lost(self) -> None:
        class Broken(Terminal):
            @contextmanager
            def __call__(self, _stream):
                self.entered += 1

                def read(timeout: float):
                    raise OSError("terminal perdida")

                try:
                    yield read
                finally:
                    self.restored += 1

        terminal = Broken([])
        source = self.make(terminal)
        self.assertTrue(source.start())
        self.assertTrue(wait_for(self.arbiter))
        event = self.arbiter.latched
        self.assertEqual((event.source, event.reason), (StopSource.KEYBOARD, "KEYBOARD_LOST"))
        self.assertTrue(any("OSError" in line for line in self.logs))
        source.stop()

    def test_normal_stop_does_not_request_keyboard_lost(self) -> None:
        terminal = Terminal([])
        source = self.make(terminal)
        self.assertTrue(source.start())
        source.stop()
        self.assertEqual(terminal.restored, 1)
        self.assertFalse(self.arbiter())

    def test_invalid_keys_rejected(self) -> None:
        with self.assertRaises(ValueError):
            KeyboardStopSource(self.arbiter, keys=("ab",))
        with self.assertRaises(ValueError):
            KeyboardStopSource(self.arbiter, keys=())


class PinctrlParsingTests(unittest.TestCase):
    def test_real_outputs(self) -> None:
        self.assertEqual(parse_pinctrl_level("25: ip    pu | hi // GPIO25 = input"), "hi")
        self.assertEqual(parse_pinctrl_level("25: ip    pu | lo // GPIO25 = input\n"), "lo")

    def test_garbage_raises(self) -> None:
        for text in ("", "error", "25: ip pu | ?? // x"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse_pinctrl_level(text)

    def test_read_uses_get_only_without_shell(self) -> None:
        calls: list[tuple[list[str], dict]] = []

        class Result:
            returncode = 0
            stdout = "25: ip    pu | lo // GPIO25 = input"

        def fake_run(argv, **kwargs):
            calls.append((argv, kwargs))
            return Result()

        self.assertEqual(read_pinctrl_level(25, run=fake_run), "lo")
        argv, kwargs = calls[0]
        self.assertEqual(argv, ["pinctrl", "get", "25"])
        self.assertNotIn("set", argv)
        self.assertFalse(kwargs["shell"])
        self.assertIn("timeout", kwargs)

    def test_nonzero_return_raises(self) -> None:
        class Result:
            returncode = 1
            stdout = ""

        with self.assertRaises(RuntimeError):
            read_pinctrl_level(25, run=lambda *a, **k: Result())

    def test_missing_binary_propagates(self) -> None:
        def missing(*a, **k):
            raise FileNotFoundError("pinctrl")

        with self.assertRaises(FileNotFoundError):
            read_pinctrl_level(25, run=missing)


class HatButtonStopSourceTests(unittest.TestCase):
    def setUp(self) -> None:
        self.arbiter = StopArbiter()
        self.logs: list[str] = []

    def make(self, levels, **kw) -> HatButtonStopSource:
        it = iter(levels)

        def reader() -> str:
            value = next(it, "hi")
            if isinstance(value, Exception):
                raise value
            return value

        return HatButtonStopSource(self.arbiter, reader=reader, log=self.logs.append, period_s=0.001, **kw)

    def test_two_consecutive_active_reads_latch(self) -> None:
        source = self.make([])
        source._reader = iter(["hi", "lo", "lo"]).__next__
        self.assertTrue(source.poll_once())
        self.assertTrue(source.poll_once())
        self.assertFalse(self.arbiter())
        self.assertFalse(source.poll_once())
        event = self.arbiter.latched
        self.assertEqual((event.source, event.reason), (StopSource.HAT_BUTTON, "HAT_USR_BUTTON"))

    def test_bounce_does_not_latch(self) -> None:
        source = self.make([])
        source._reader = iter(["lo", "hi", "lo", "hi", "lo", "hi"]).__next__
        for _ in range(6):
            self.assertTrue(source.poll_once())
        self.assertFalse(self.arbiter())

    def test_hi_polarity(self) -> None:
        source = self.make([], active_level="hi")
        source._reader = iter(["lo", "lo", "hi", "hi"]).__next__
        results = [source.poll_once() for _ in range(4)]
        self.assertEqual(results, [True, True, True, False])
        self.assertTrue(self.arbiter())

    def test_failing_reader_at_start_is_inactive_without_stop(self) -> None:
        source = self.make([FileNotFoundError("pinctrl")])
        self.assertFalse(source.start())
        self.assertFalse(self.arbiter())
        self.assertTrue(any("desactivado" in line for line in self.logs))

    def test_start_failure_prints_visible_fix(self) -> None:
        source = self.make([FileNotFoundError("pinctrl")])
        self.assertFalse(source.start())
        self.assertTrue(any("sudo pinctrl set 25 ip pu" in line for line in self.logs))

    def test_lost_button_prints_visible_fix(self) -> None:
        source = self.make([])

        def boom() -> str:
            raise RuntimeError("fallo")

        source._reader = boom
        for _ in range(5):
            source.poll_once()
        self.assertTrue(any("HAT_BUTTON_LOST" in line for line in self.logs))
        self.assertTrue(any("sudo pinctrl set 25 ip pu" in line for line in self.logs))

    def test_fail_closed_requests_stop_when_unreadable(self) -> None:
        source = self.make([RuntimeError("x")], fail_closed=True)
        self.assertFalse(source.start())
        self.assertEqual(self.arbiter.latched.reason, "HAT_BUTTON_UNREADABLE")

    def test_repeated_failures_disable_during_polling(self) -> None:
        source = self.make([])

        def boom() -> str:
            raise RuntimeError("fallo")

        source._reader = boom
        results = [source.poll_once() for _ in range(5)]
        self.assertEqual(results, [True, True, True, True, False])
        self.assertEqual(self.arbiter.latched.reason, "HAT_BUTTON_LOST")

    def test_isolated_failure_resets_debounce(self) -> None:
        source = self.make([])
        seq = iter(["lo", None, "lo"])

        def reader() -> str:
            value = next(seq)
            if value is None:
                raise RuntimeError("x")
            return value

        source._reader = reader
        for _ in range(3):
            self.assertTrue(source.poll_once())
        self.assertFalse(self.arbiter())

    def test_thread_latches_and_stops(self) -> None:
        source = self.make(["hi", "lo", "lo", "lo"])
        self.assertTrue(source.start())
        self.assertTrue(wait_for(self.arbiter))
        self.assertTrue(wait_for(lambda: not source.active))
        source.stop()

    def test_default_reader_never_calls_set(self) -> None:
        argvs: list[list[str]] = []

        class Result:
            returncode = 0
            stdout = "25: ip    pu | hi // GPIO25 = input"

        def fake_run(argv, **kwargs):
            argvs.append(list(argv))
            return Result()

        for _ in range(3):
            read_pinctrl_level(25, run=fake_run)
        self.assertTrue(all(a[:2] == ["pinctrl", "get"] for a in argvs))

    def test_invalid_parameters(self) -> None:
        with self.assertRaises(ValueError):
            HatButtonStopSource(self.arbiter, active_level="x")
        with self.assertRaises(ValueError):
            HatButtonStopSource(self.arbiter, pin=-1)
        with self.assertRaises(ValueError):
            HatButtonStopSource(self.arbiter, period_s=0)


class StartStopAllTests(unittest.TestCase):
    def test_returns_only_active_sources_and_stops_them(self) -> None:
        arbiter = StopArbiter()
        terminal = Terminal([])
        sources = start_stop_sources(
            arbiter,
            keyboard_options={"stream": FakeStream(tty=True), "terminal_factory": terminal},
            hat_options={"reader": lambda: "hi", "period_s": 0.001},
            log=lambda _t: None,
        )
        self.assertEqual([type(s).__name__ for s in sources], ["KeyboardStopSource", "HatButtonStopSource"])
        stop_all(sources)
        self.assertEqual(terminal.restored, 1)
        self.assertFalse(arbiter())

    def test_inactive_sources_are_filtered(self) -> None:
        def broken() -> str:
            raise FileNotFoundError("pinctrl")

        sources = start_stop_sources(
            StopArbiter(),
            keyboard_options={"stream": FakeStream(tty=False)},
            hat_options={"reader": broken}, log=lambda _t: None,
        )
        self.assertEqual(sources, [])

    def test_flags_disable_sources(self) -> None:
        self.assertEqual(start_stop_sources(StopArbiter(), keyboard=False, hat_button=False), [])


if __name__ == "__main__":
    unittest.main()
