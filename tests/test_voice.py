"""Pruebas de la voz con backends falsos (sin audio, sin hardware)."""

from __future__ import annotations

import io
import threading
import time
import unittest
from contextlib import redirect_stderr
from unittest import mock

from robotica import voice as voice_module
from robotica.voice import (
    EVENTS, EspeakTTS, LogVoice, NullVoice, RobotHatTTS, Voice, build_voice,
    render_phrase, sanitize_category,
)
from robotica.waste_classes import WASTE_CLASSES


class FakeBackend:
    def __init__(self, fail: bool = False, gated: bool = False) -> None:
        self.spoken: list[str] = []
        self.beeps = 0
        self.closed = 0
        self.fail = fail
        self.gate = threading.Event()
        self.started = threading.Event()
        if not gated:
            self.gate.set()

    def available(self) -> bool:
        return True

    def speak(self, text: str) -> None:
        self.started.set()
        self.gate.wait(5)
        if self.fail:
            raise RuntimeError("boom")
        self.spoken.append(text)

    def beep(self) -> bool:
        self.beeps += 1
        return True

    def close(self) -> None:
        self.closed += 1


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def make(backend: FakeBackend, clock: Clock | None = None, **kw: object) -> Voice:
    return Voice(backend, clock=clock or Clock(), **kw)  # type: ignore[arg-type]


class PhraseTests(unittest.TestCase):
    def test_return_to_exit_events_present(self) -> None:
        expected = {
            "SENSOR_DEGRADADO": "El sensor de distancia falla. Sigo con la cámara, más despacio",
            "BATERIA_BAJA": "Batería baja. Vuelvo a la salida",
            "BATERIA_CRITICA": "Batería crítica. Me detengo",
            "BATERIA_SIN_DATO": "No leo la batería. Vuelvo a la salida",
            "VUELTA_SALIDA": "Vuelvo a la salida",
            "EN_SALIDA": "He llegado a la salida",
            "SALIDA_NO_ENCONTRADA": "No encuentro la salida. Me detengo, venid a por mí",
            "BATERIA_BAJA_PARO": "Batería baja. Me detengo",
            "BATERIA_SIN_DATO_PARO": "No leo la batería. Me detengo",
            "BATERIA_SIN_VUELTA": "No puedo volver a la salida. Me detengo, venid a por mí",
        }
        for event, text in expected.items():
            self.assertIn(event, EVENTS)
            self.assertEqual(render_phrase(event, {}), text)

    def test_paro_por_bateria_sin_vuelta_es_alta_prioridad_y_no_promete_volver(self) -> None:
        from robotica.voice import HIGH_PRIORITY
        self.assertIn("BATERIA_SIN_VUELTA", HIGH_PRIORITY)
        for event in ("BATERIA_BAJA_PARO", "BATERIA_SIN_DATO_PARO", "BATERIA_SIN_VUELTA"):
            self.assertNotIn("Vuelvo", render_phrase(event, {}))

    def test_ayuda_necesaria_frase_y_alta_prioridad(self) -> None:
        from robotica.voice import HIGH_PRIORITY
        self.assertIn("AYUDA_NECESARIA", EVENTS)
        self.assertEqual(render_phrase("AYUDA_NECESARIA", {}), "No consigo salir. Necesito ayuda")
        self.assertIn("AYUDA_NECESARIA", HIGH_PRIORITY)

    def test_no_phrase_starts_with_dash_or_is_empty(self) -> None:
        for event in EVENTS:
            text = render_phrase(event, {"categoria": "metal"})
            self.assertTrue(text and not text.lstrip().startswith("-"), event)

    def test_unknown_event_does_not_raise(self) -> None:
        voice = make(FakeBackend())
        with self.assertLogs("robotica.voice", level="WARNING"):
            self.assertFalse(voice.say("NO_EXISTE"))
        self.assertFalse(voice.say(None))  # type: ignore[arg-type]
        voice.close()

    def test_every_event_has_text(self) -> None:
        for event in EVENTS:
            self.assertTrue(render_phrase(event, {}))

    def test_category_translated(self) -> None:
        self.assertEqual(
            render_phrase("BASURA", {"categoria": "carton_papel"}),
            "Basura encontrada: cartón o papel. Informe y foto enviados a la app")

    def test_every_waste_class_has_label(self) -> None:
        for key in WASTE_CLASSES:
            self.assertNotEqual(sanitize_category(key), "desconocida", key)

    def test_free_text_never_reaches_tts(self) -> None:
        for bad in ("; rm -rf /", "plastico\nHola", None, 5, "PLASTICO"):
            text = render_phrase("BASURA", {"categoria": bad})
            self.assertIn("desconocida", text or "")
            self.assertNotIn("rm -rf", text or "")

    def test_extra_params_ignored(self) -> None:
        self.assertEqual(render_phrase("PARADA", {"x": "hola"}), "Parada")

    def test_unknown_event_is_none(self) -> None:
        self.assertIsNone(render_phrase("NOPE", {}))


class VoiceTests(unittest.TestCase):
    def test_say_does_not_block_and_speaks(self) -> None:
        backend = FakeBackend(gated=True)
        voice = make(backend)
        start = time.monotonic()
        self.assertTrue(voice.say("EN_MARCHA"))
        self.assertLess(time.monotonic() - start, 0.5)
        backend.gate.set()
        self.assertTrue(voice.join())
        self.assertEqual(backend.spoken, ["En marcha. Buscando basura"])
        voice.close()

    def test_order_is_preserved(self) -> None:
        backend = FakeBackend()
        voice = make(backend)
        for event in ("EN_MARCHA", "INSPECCIONANDO", "FIN"):
            voice.say(event)
        voice.join()
        self.assertEqual(backend.spoken, [
            "En marcha. Buscando basura", "Inspeccionando", "Búsqueda terminada"])
        voice.close()

    def test_dedup_within_repeat_window(self) -> None:
        clock, backend = Clock(), FakeBackend()
        voice = make(backend, clock, repeat_s=4.0)
        self.assertTrue(voice.say("BUSCANDO"))
        clock.now += 3.9
        self.assertFalse(voice.say("BUSCANDO"))
        clock.now += 0.2
        self.assertTrue(voice.say("BUSCANDO"))
        voice.join()
        self.assertEqual(backend.spoken, ["Buscando", "Buscando"])
        voice.close()

    def test_different_categories_not_deduped(self) -> None:
        voice = make(FakeBackend())
        self.assertTrue(voice.say("BASURA", categoria="metal"))
        self.assertTrue(voice.say("BASURA", categoria="vidrio"))
        voice.close()

    def test_high_priority_goes_first_and_clears_low(self) -> None:
        backend = FakeBackend(gated=True)
        voice = make(backend)
        voice.say("EN_MARCHA")
        self.assertTrue(backend.started.wait(2))
        voice.say("INSPECCIONANDO")
        voice.say("FIN")
        voice.say("PARADA")
        backend.gate.set()
        voice.join()
        self.assertEqual(backend.spoken, ["En marcha. Buscando basura", "Parada"])
        voice.close()

    def test_high_before_low_when_both_pending(self) -> None:
        backend = FakeBackend(gated=True)
        voice = make(backend)
        voice.say("EN_MARCHA")
        backend.started.wait(2)
        voice.say("PARADA")
        voice.say("FIN")
        backend.gate.set()
        voice.join()
        self.assertEqual(backend.spoken[1:], ["Parada", "Búsqueda terminada"])
        voice.close()

    def test_bounded_queue_drops_oldest_low(self) -> None:
        backend = FakeBackend(gated=True)
        voice = make(backend, max_queue=2)
        voice.say("EN_MARCHA")
        backend.started.wait(2)
        voice.say("INSPECCIONANDO")
        voice.say("SIGO")
        self.assertTrue(voice.say("FIN"))
        backend.gate.set()
        voice.join()
        self.assertEqual(backend.spoken[1:], ["Camino libre. Sigo", "Búsqueda terminada"])
        voice.close()

    def test_link_pause_and_panel_rearm_are_high_priority(self) -> None:
        from robotica.voice import HIGH_PRIORITY
        for event in ("ENLACE_PAUSA", "REARMAR_PANEL", "PAUSA"):
            self.assertIn(event, HIGH_PRIORITY)

    def test_full_queue_of_high_priority_drops_oldest_for_new_high(self) -> None:
        backend = FakeBackend(gated=True)
        voice = make(backend, max_queue=2)
        voice.say("EN_MARCHA")
        backend.started.wait(2)
        voice.say("PARADA")
        voice.say("PRECIPICIO")
        self.assertTrue(voice.say("ENLACE_PAUSA"))
        backend.gate.set()
        voice.join()
        self.assertEqual(len(backend.spoken), 3)
        self.assertNotIn("Parada", backend.spoken[1:])
        self.assertIn(render_phrase("ENLACE_PAUSA", {}), backend.spoken)
        voice.close()

    def test_unknown_event_ignored_with_log(self) -> None:
        voice = make(FakeBackend())
        with self.assertLogs("robotica.voice", level="WARNING"):
            self.assertFalse(voice.say("NOPE"))
        voice.close()

    def test_backend_failures_never_raise_and_disable(self) -> None:
        backend = FakeBackend(fail=True)
        voice = make(backend, max_failures=2)
        with self.assertLogs("robotica.voice", level="WARNING"):
            voice.say("EN_MARCHA")
            voice.join()
            voice.say("FIN")
            voice.join()
        self.assertFalse(voice.enabled)
        self.assertFalse(voice.say("PARADA"))
        voice.close()

    def test_success_resets_failure_count(self) -> None:
        backend = FakeBackend(fail=True)
        voice = make(backend, max_failures=2)
        with self.assertLogs("robotica.voice", level="WARNING"):
            voice.say("EN_MARCHA")
            voice.join()
            backend.fail = False
            voice.say("FIN")
            voice.join()
            backend.fail = True
            voice.say("PARADA")
            voice.join()
        self.assertTrue(voice.enabled)
        voice.close()

    def test_close_idempotent_and_blocks_say(self) -> None:
        backend = FakeBackend()
        voice = make(backend)
        voice.say("FIN")
        voice.close()
        voice.close()
        self.assertEqual(backend.closed, 1)
        self.assertFalse(voice.enabled)
        self.assertFalse(voice.say("PARADA"))

    def test_beep_uses_backend(self) -> None:
        backend = FakeBackend()
        voice = make(backend)
        self.assertTrue(voice.beep())
        voice.join()
        self.assertEqual(backend.beeps, 1)
        voice.close()


class BackendTests(unittest.TestCase):
    def test_espeak_uses_list_without_shell(self) -> None:
        with mock.patch.object(voice_module.shutil, "which",
                               side_effect=lambda n: "/usr/bin/espeak-ng" if n == "espeak-ng" else None):
            tts = EspeakTTS()
        with mock.patch.object(voice_module.subprocess, "run") as run:
            tts.speak("Hola")
        args, kwargs = run.call_args
        self.assertEqual(args[0][:2], ["/usr/bin/espeak-ng", "-v"])
        self.assertEqual(args[0][-1], "Hola")
        self.assertIn("timeout", kwargs)
        self.assertFalse(kwargs.get("shell", False))

    def test_espeak_falls_back_to_espeak(self) -> None:
        with mock.patch.object(voice_module.shutil, "which",
                               side_effect=lambda n: "/usr/bin/espeak" if n == "espeak" else None):
            self.assertTrue(EspeakTTS().available())

    def test_espeak_unavailable_without_binaries(self) -> None:
        with mock.patch.object(voice_module.shutil, "which", return_value=None):
            tts = EspeakTTS()
        self.assertFalse(tts.available())
        with self.assertRaises(RuntimeError):
            tts.speak("Hola")

    def test_robot_hat_unavailable_without_module(self) -> None:
        speech = mock.Mock(available=mock.Mock(return_value=True))
        with mock.patch.dict("sys.modules", {"robot_hat": None, "robot_hat.utils": None}):
            self.assertFalse(RobotHatTTS(speech).available())

    def test_robot_hat_enables_speaker(self) -> None:
        speech = mock.Mock(available=mock.Mock(return_value=True))
        utils = mock.Mock()
        with mock.patch.dict("sys.modules", {"robot_hat": mock.Mock(utils=utils),
                                             "robot_hat.utils": utils}):
            tts = RobotHatTTS(speech)
            self.assertTrue(tts.available())
        utils.enable_speaker.assert_called_once()
        tts.speak("Hola")
        speech.speak.assert_called_once_with("Hola")

    def test_log_voice_writes_stderr_and_log(self) -> None:
        err = io.StringIO()
        with redirect_stderr(err), self.assertLogs("robotica.voice", level="INFO") as logs:
            LogVoice().speak("Hola")
        self.assertIn("VOZ: Hola", err.getvalue())
        self.assertIn("VOZ: Hola", logs.output[0])

    def test_build_voice_modes(self) -> None:
        with mock.patch.object(voice_module.shutil, "which", return_value=None):
            self.assertIsInstance(build_voice("auto")._backend, LogVoice)  # noqa: SLF001
            self.assertIsInstance(build_voice("espeak")._backend, NullVoice)  # noqa: SLF001
        self.assertIsInstance(build_voice("off")._backend, NullVoice)  # noqa: SLF001
        self.assertIsInstance(build_voice("log")._backend, LogVoice)  # noqa: SLF001
        with self.assertRaises(ValueError):
            build_voice("raro")


if __name__ == "__main__":
    unittest.main()
