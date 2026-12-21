"""Voz del robot PiCar-X: frases cortas en español sin bloquear el bucle de control.

`Voice.say(evento, **params)` solo encola (cola acotada, hilo daemon). El texto que llega
al sintetizador sale SIEMPRE de la tabla PHRASES; los parámetros se sanean (la categoría
debe ser una clave de WASTE_CLASSES, si no "desconocida"), así que nunca hay texto libre.

Altavoz de la Robot HAT V4 (fuentes oficiales comprobadas en GitHub, rama v2.0 de
https://github.com/sunfounder/robot-hat):
  - robot_hat/utils.py: `enable_speaker()` ejecuta `pinctrl set <__device__.spk_en> op dh`
    (o `raspi-gpio`) y reproduce 0,5 s de silencio con `play`; `disable_speaker()` hace `op dl`.
    `set_volume(v)` usa `sudo amixer -M sset 'PCM' v%`.
  - robot_hat/tts.py: la clase TTS ejecuta espeak/espeak-ng/pico2wave con una cadena de shell
    (`... --stdout | aplay &`) y un `eval`; por eso aquí NO se usa TTS.say: solo se llama a
    `enable_speaker()` y se habla con EspeakTTS (subprocess con lista, sin shell).
POR VERIFICAR EN EL ROBOT: que `enable_speaker()` funcione en la Raspberry Pi 5 (`pinctrl`),
que el canal de audio por defecto de ALSA sea el de la HAT (aplay -l) y el volumen real
(`-a 120` de espeak y el mezclador 'PCM'); el pitido necesita `play` (paquete sox).
"""

from __future__ import annotations

import logging
import shutil
import subprocess
import sys
import threading
import time
from typing import Callable, Protocol

from robotica.waste_classes import WASTE_CLASSES

logger = logging.getLogger(__name__)

PHRASES: dict[str, str] = {
    "EN_MARCHA": "En marcha. Buscando basura",
    "BUSCANDO": "Buscando",
    "INSPECCIONANDO": "Inspeccionando",
    "OBSTACULO": "Obstáculo delante. Intentando sortearlo",
    "SIGO": "Camino libre. Sigo",
    "ATASCADO": "Estoy atascado. Pruebo otra salida",
    "ESPERANDO_AVISO": "Esperando aviso recibido",
    "AVISO_RECIBIDO": "Aviso recibido. Sigo buscando",
    "PRECIPICIO": "Cuidado. Suelo peligroso",
    "FIN": "Búsqueda terminada",
    "BASURA": "Basura encontrada: {categoria}. Informe y foto enviados a la app",
    "PARADA": "Parada",
    "INFORME_ENVIADO": "Informe enviado a la app",
    "API_FALLO": "Sin respuesta de la API. Decido con el modelo local",
    "SENSOR_DEGRADADO": "El sensor de distancia falla. Sigo con la cámara, más despacio",
    "BATERIA_BAJA": "Batería baja. Vuelvo a la salida",
    "BATERIA_CRITICA": "Batería crítica. Me detengo",
    "BATERIA_SIN_DATO": "No leo la batería. Vuelvo a la salida",
    "BATERIA_BAJA_PARO": "Batería baja. Me detengo",  # batería baja y NO hay vuelta (--sin-vuelta o vuelta imposible)
    "BATERIA_SIN_DATO_PARO": "No leo la batería. Me detengo",
    "BATERIA_SIN_VUELTA": "No puedo volver a la salida. Me detengo, venid a por mí",  # fin ordenado sin vuelta
    "VUELTA_SALIDA": "Vuelvo a la salida",
    "EN_SALIDA": "He llegado a la salida",
    "SALIDA_NO_ENCONTRADA": "No encuentro la salida. Me detengo, venid a por mí",
    "AYUDA_NECESARIA": "No consigo salir. Necesito ayuda",
    # Misión de línea (H4): ver mission_voice.py.
    "MISION_EN_MARCHA": "En marcha. Sigo la línea",
    "OBSTACULO_PARO": "Obstáculo delante. Me paro",
    "BAHIA": "Llego a la bahía. Inspecciono",
    "ZONA_LIMPIA": "Zona limpia",
    "INCIDENCIA": "Residuo detectado. Abro incidencia",
    "FIN_MISION": "Misión terminada",
    "LINEA_PERDIDA": "He perdido la línea. Me paro",
    "NO_ARRANCO": "No puedo arrancar",
    "NO_ARRANCO_SUPERVISOR": "No arranco. Rearmad el supervisor",
    "NO_ARRANCO_ENLACE": "No arranco. No llega el latido del móvil",
    "NO_ARRANCO_BATERIA": "Batería baja. No arranco",
    "NO_ARRANCO_INCIDENCIA": "No arranco. Reconoced la incidencia",
    "PARADA_ENLACE": "Parada. Se perdió el enlace con el móvil",
    "SIN_SUELO": "No veo el suelo. Me paro",
    "ATASCADO_PARO": "Estoy atascado. Me paro",
    "MARCA_ANTICIPADA": "Marca de bahía demasiado pronto. Me paro",
    "SENSOR_DISTANCIA": "No leo la distancia. Me paro",
    "ENLACE_PAUSA": "Parada. Se perdió el enlace con el móvil. Cuando vuelva, pulsad INICIO para seguir",
    "ENLACE_REANUDA": "Enlace recuperado. Sigo",
    "ENLACE_ESPERA": "El enlace acaba de volver. Esperad un segundo",
    # H4+: pausa manual, exámenes, obstáculo con pregunta, Internet y arranque sin terminal.
    "ESPERANDO_INICIO": "Esperando indicación para empezar la prueba",
    "REARMAR_PANEL": "Rearmad desde el panel",
    "PAUSA": "En pausa",
    "REANUDA": "Reanudo la marcha",
    "EXAMINO": "Examino lo que tengo delante",
    "VISTAS_INICIO": "Examino en varias direcciones",
    "VISTAS_FIN": "Examen terminado. Cámara al frente",
    "EXAMEN_LIMPIO": "Examen: sin residuo",
    "EXAMEN_INCIDENCIA": "Examen: posible residuo",
    "OBSTACULO_PREGUNTA": "Obstáculo. ¿Sigo o lo sorteo?",
    "SIN_INTERNET": "Sin Internet. Decido con el modelo local",
    "INTERNET_VUELVE": "Internet recuperado",
    # Sorteo del obstáculo (modo línea, --sortear-obstaculos).
    "SORTEO": "Sorteo el obstáculo",
    "SORTEO_HECHO": "Línea encontrada. Sigo",
    "SORTEO_FALLA": "No encuentro la línea. Me paro",
    "SORTEO_BLOQUEO": "Algo delante. Me paro",
    "NO_ARRANCO_LINEA": "No veo la línea. Colócame sobre la cinta",
    "MISION_TERMINADA": "Misión terminada. Guardando evidencias",
}
EVENTS = tuple(PHRASES)
HIGH_PRIORITY = frozenset({"PARADA", "PRECIPICIO", "OBSTACULO", "BATERIA_CRITICA",
                           "SALIDA_NO_ENCONTRADA", "BATERIA_SIN_VUELTA", "AYUDA_NECESARIA",
                           "OBSTACULO_PARO", "LINEA_PERDIDA", "PARADA_ENLACE", "SIN_SUELO",
                           "ATASCADO_PARO", "SENSOR_DISTANCIA", "MARCA_ANTICIPADA",
                           "ENLACE_PAUSA", "REARMAR_PANEL", "PAUSA", "SORTEO_FALLA", "SORTEO_BLOQUEO"})

CATEGORY_LABELS: dict[str, str] = {
    "sin_residuo": "sin residuo",
    "carton_papel": "cartón o papel",
    "plastico": "plástico",
    "metal": "metal",
    "vidrio": "vidrio",
    "organico": "orgánico",
    "textil": "textil",
    "otros_residuos": "otros residuos",
}
UNKNOWN_CATEGORY = "desconocida"

DEFAULT_REPEAT_S = 4.0
DEFAULT_MAX_QUEUE = 8
DEFAULT_MAX_FAILURES = 3
CLOSE_JOIN_S = 2.0
SPEAK_TIMEOUT_S = 15.0
BEEP_TIMEOUT_S = 3.0
ESPEAK_ARGS = ("-v", "es", "-s", "150", "-a", "120")
MODES = ("auto", "robot_hat", "espeak", "log", "off")


def sanitize_category(value: object) -> str:
    """Devuelve el texto legible de una clave conocida o 'desconocida'."""
    if isinstance(value, str) and value in WASTE_CLASSES:
        return CATEGORY_LABELS.get(value, UNKNOWN_CATEGORY)
    return UNKNOWN_CATEGORY


def render_phrase(event: str, params: dict[str, object]) -> str | None:
    """Frase final del evento, o None si el evento es desconocido."""
    template = PHRASES.get(event) if isinstance(event, str) else None
    if template is None:
        return None
    if "{categoria}" in template:
        return template.format(categoria=sanitize_category(params.get("categoria")))
    return template


class VoiceBackend(Protocol):
    """Contrato mínimo de un backend de voz."""

    def available(self) -> bool: ...
    def speak(self, text: str) -> None: ...
    def beep(self) -> bool: ...
    def close(self) -> None: ...


class NullVoice:
    """No dice nada (tests y --sin-voz)."""

    def available(self) -> bool:
        return True

    def speak(self, text: str) -> None:
        return None

    def beep(self) -> bool:
        return False

    def close(self) -> None:
        return None


class LogVoice:
    """Escribe 'VOZ: ...' en el logger y en stderr (simulador)."""

    def available(self) -> bool:
        return True

    def speak(self, text: str) -> None:
        logger.info("VOZ: %s", text)
        print(f"VOZ: {text}", file=sys.stderr, flush=True)

    def beep(self) -> bool:
        self.speak("[pitido]")
        return True

    def close(self) -> None:
        return None


class EspeakTTS:
    """espeak-ng (o espeak) por subprocess: lista de argumentos, sin shell."""

    def __init__(self, timeout_s: float = SPEAK_TIMEOUT_S) -> None:
        self._binary = shutil.which("espeak-ng") or shutil.which("espeak")
        self._timeout_s = timeout_s

    def available(self) -> bool:
        return self._binary is not None

    def speak(self, text: str) -> None:
        if self._binary is None:
            raise RuntimeError("espeak no disponible")
        subprocess.run(  # noqa: S603 - lista fija, texto de la tabla PHRASES
            [self._binary, *ESPEAK_ARGS, text],
            timeout=self._timeout_s, check=True, capture_output=True,
        )

    def beep(self) -> bool:
        return False

    def close(self) -> None:
        return None


class RobotHatTTS:
    """Altavoz de la Robot HAT V4 (enable_speaker de robot_hat) + habla con espeak.

    POR VERIFICAR EN EL ROBOT: ver la cabecera del módulo (canal ALSA, volumen, pinctrl).
    """

    def __init__(self, speech: EspeakTTS | None = None) -> None:
        self._speech = speech if speech is not None else EspeakTTS()
        self._ready: bool | None = None
        self._play = shutil.which("play")

    def available(self) -> bool:
        if self._ready is None:
            self._ready = self._speech.available() and self._enable_speaker()
        return self._ready

    @staticmethod
    def _enable_speaker() -> bool:
        try:
            from robot_hat.utils import enable_speaker  # import perezoso
        except Exception as error:  # noqa: BLE001 - ImportError u otro fallo de la HAT
            logger.info("robot_hat no disponible para la voz: %s", error)
            return False
        try:
            enable_speaker()
        except Exception as error:  # noqa: BLE001
            logger.warning("enable_speaker falló: %s", error)
            return False
        return True

    def speak(self, text: str) -> None:
        self._speech.speak(text)

    def beep(self) -> bool:
        if self._play is None:
            return False
        try:
            subprocess.run(  # noqa: S603 - argumentos constantes
                [self._play, "-q", "-n", "synth", "0.12", "sine", "880"],
                timeout=BEEP_TIMEOUT_S, check=True, capture_output=True,
            )
        except (OSError, subprocess.SubprocessError) as error:
            logger.warning("pitido falló: %s", error)
            return False
        return True

    def close(self) -> None:
        return None


class Voice:
    """Cola acotada con hilo daemon; `say` nunca bloquea ni lanza excepciones."""

    def __init__(
        self,
        backend: VoiceBackend,
        repeat_s: float = DEFAULT_REPEAT_S,
        max_queue: int = DEFAULT_MAX_QUEUE,
        max_failures: int = DEFAULT_MAX_FAILURES,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._backend = backend
        self._repeat_s = repeat_s
        self._max_queue = max(1, max_queue)
        self._max_failures = max(1, max_failures)
        self._clock = clock
        self._cond = threading.Condition()
        self._pending: list[tuple[int, str | None]] = []  # (prioridad, texto|None=pitido)
        self._last_said: dict[str, float] = {}
        self._speaking = False
        self._closed = False
        self._disabled = False
        self._failures = 0
        self._thread: threading.Thread | None = None

    @property
    def enabled(self) -> bool:
        return not (self._closed or self._disabled)

    def say(self, event: str, **params: object) -> bool:
        """Encola la frase del evento. True si se encoló; nunca bloquea."""
        text = render_phrase(event, params)
        if text is None:
            logger.warning("Evento de voz desconocido ignorado: %r", event)
            return False
        priority = 0 if event in HIGH_PRIORITY else 1
        return self._enqueue(priority, text, dedup_key=text)

    def beep(self) -> bool:
        """Pitido corto opcional (si el backend lo permite); no bloquea."""
        return self._enqueue(1, None, dedup_key=None)

    def _enqueue(self, priority: int, text: str | None, dedup_key: str | None) -> bool:
        with self._cond:
            if not self.enabled:
                return False
            now = self._clock()
            if dedup_key is not None:
                last = self._last_said.get(dedup_key)
                if last is not None and now - last < self._repeat_s:
                    return False
            if not self._make_room(priority):
                return False
            if dedup_key is not None:
                self._last_said[dedup_key] = now
            self._pending.append((priority, text))
            self._ensure_thread()
            self._cond.notify_all()
            return True

    def _make_room(self, priority: int) -> bool:
        """Aplica prioridad y límite de cola (con el candado tomado)."""
        if priority == 0:
            self._pending = [item for item in self._pending if item[0] == 0]
        if len(self._pending) < self._max_queue:
            return True
        if priority == 0:  # cola llena de avisos altos: el nuevo sustituye al más antiguo
            del self._pending[0]
            return True
        for index, item in enumerate(self._pending):
            if item[0] > priority or (priority == 1 and item[0] == 1):
                del self._pending[index]
                return True
        return False

    def _ensure_thread(self) -> None:
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name="voice", daemon=True)
            self._thread.start()

    def _next_item(self) -> tuple[int, str | None] | None:
        with self._cond:
            while not self._pending and not self._closed:
                self._cond.wait()
            if self._closed:
                return None
            self._speaking = True
            return self._pending.pop(0)

    def _run(self) -> None:
        while True:
            item = self._next_item()
            if item is None:
                return
            self._deliver(item[1])
            with self._cond:
                self._speaking = False
                self._cond.notify_all()

    def _deliver(self, text: str | None) -> None:
        try:
            if text is None:
                self._backend.beep()
            else:
                self._backend.speak(text)
        except Exception as error:  # noqa: BLE001 - la voz nunca debe tumbar el robot
            self._register_failure(error)
        else:
            self._failures = 0

    def _register_failure(self, error: Exception) -> None:
        self._failures += 1
        logger.warning("Fallo del backend de voz (%d/%d): %s",
                       self._failures, self._max_failures, error)
        if self._failures >= self._max_failures:
            with self._cond:
                self._disabled = True
                self._pending.clear()
            logger.error("Voz desactivada tras %d fallos seguidos", self._failures)

    def join(self, timeout: float = 5.0) -> bool:
        """Espera a que la cola se vacíe (para pruebas de banco y tests)."""
        deadline = time.monotonic() + timeout
        with self._cond:
            while (self._pending or self._speaking) and not self._closed:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._cond.wait(remaining)
        return True

    def close(self) -> None:
        """Idempotente: vacía la cola, detiene el hilo y cierra el backend."""
        with self._cond:
            if self._closed:
                return
            self._closed = True
            self._pending.clear()
            self._cond.notify_all()
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(CLOSE_JOIN_S)
        try:
            self._backend.close()
        except Exception as error:  # noqa: BLE001
            logger.warning("Error al cerrar el backend de voz: %s", error)


def _make_backend(mode: str) -> VoiceBackend:
    if mode == "off":
        return NullVoice()
    if mode == "log":
        return LogVoice()
    if mode == "espeak":
        return EspeakTTS()
    if mode == "robot_hat":
        return RobotHatTTS()
    for candidate in (RobotHatTTS(), EspeakTTS()):  # auto
        if candidate.available():
            return candidate
    return LogVoice()


def build_voice(mode: str = "auto") -> Voice:
    """Crea la voz: auto (robot_hat, espeak, log) | robot_hat | espeak | log | off."""
    if mode not in MODES:
        raise ValueError(f"modo de voz desconocido: {mode!r} (válidos: {', '.join(MODES)})")
    backend = _make_backend(mode)
    if mode in ("robot_hat", "espeak") and not backend.available():
        logger.warning("Backend de voz '%s' no disponible; voz desactivada", mode)
        backend = NullVoice()
    return Voice(backend)
