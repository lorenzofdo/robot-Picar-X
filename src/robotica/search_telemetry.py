"""Telemetria JSONL de la sesion de busqueda: evidencia medible del banco 7.A (tools/analizar_banco.py).

Una linea JSON por registro. Solo se escribe cuando CAMBIA algo relevante (accion, signo/valor de la velocidad,
precipicio, huella, ayuda...) y, como latido, cada ``heartbeat_s``: asi el tamano queda acotado (~1 KB/s en el peor
caso) y aun se puede reconstruir cada tramo. Escritura con buffer del sistema y ``flush`` cada ``flush_s`` (sin fsync:
el bucle no se bloquea). Rotacion: al pasar de ``max_bytes`` el fichero activo pasa a ``<ruta>.1`` (se descarta el
anterior). Un fallo de disco NUNCA rompe el control: se descarta el registro, se anota en el log 1 de cada
``LOG_EVERY`` fallos y se reintenta abrir cada ``RETRY_S``. Sin datos personales: ni rutas, ni nombres, ni fotos.

Campos (``t`` y ``stop_*_at`` en segundos de reloj monotonico RELATIVOS al inicio de la sesion):
``t, action, speed (con signo: < 0 = marcha atras), steer, state, reason, cliff, distance_cm, us_degraded,
por_huella, recoveries, recovery, help_requested, battery_v`` y, en el registro de parada,
``event="parada", stop_requested_at, stop_applied_at, stop_source``. El ultimo registro lleva ``event="fin"``
y ``outcome``.
"""

from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any, TextIO

DEFAULT_MAX_BYTES = 8 * 1024 * 1024
HEARTBEAT_S = 1.0
FLUSH_S = 1.0
RETRY_S = 5.0
LOG_EVERY = 50
REASON_MAX = 80
ROUND = 3
_KEY_FIELDS = ("action", "speed", "steer", "state", "cliff", "us_degraded", "por_huella", "help_requested",
               "recoveries")


def _num(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return round(number, ROUND) if number == number and abs(number) != float("inf") else None


class SearchTelemetry:
    def __init__(self, path: Path | str, *, clock: Callable[[], float] = time.monotonic,
                 max_bytes: int = DEFAULT_MAX_BYTES, heartbeat_s: float = HEARTBEAT_S, flush_s: float = FLUSH_S,
                 log: Callable[[str], None] = lambda text: None) -> None:
        self._path, self._clock, self._max_bytes = Path(path), clock, max(1024, int(max_bytes))
        self._heartbeat_s, self._flush_s, self._log = heartbeat_s, flush_s, log
        self._t0 = clock()
        self._lock = threading.RLock()  # reentrante: una senal puede parar mientras el bucle escribe
        self._fh: TextIO | None = None
        self._size = 0
        self._last_key: tuple | None = None
        self._last_write = self._last_flush = float("-inf")
        self._last_recoveries = 0
        self._retry_at = float("-inf")
        self._failures = 0
        self.records = 0
        self.dropped = 0
        self._closed = False

    @property
    def path(self) -> Path:
        return self._path

    def rel(self, now: float | None = None) -> float:
        return round((self._clock() if now is None else now) - self._t0, ROUND)

    # ---- API ----
    def record(self, *, action: str, speed: float, steer: float = 0.0, state: str = "", reason: str = "",
               cliff: bool = False, distance_cm: float | None = None, us_degraded: bool = False,
               por_huella: bool = False, recoveries: int = 0, help_requested: bool = False,
               battery_v: float | None = None, force: bool = False) -> None:
        """Registra la orden REALMENTE aplicada a los motores (velocidad con signo). Nunca lanza."""
        try:
            now = self._clock()
            speed_n = _num(speed) or 0.0
            key = (action, speed_n, round(_num(steer) or 0.0, 1), state, bool(cliff), bool(us_degraded),
                   bool(por_huella), bool(help_requested), int(recoveries))
            if not (force or key != self._last_key or now - self._last_write >= self._heartbeat_s):
                return
            data = {"t": self.rel(now), "action": action, "speed": speed_n, "steer": key[2], "state": state,
                    "reason": str(reason)[:REASON_MAX], "cliff": bool(cliff), "distance_cm": _num(distance_cm),
                    "us_degraded": bool(us_degraded), "por_huella": bool(por_huella),
                    "recoveries": int(recoveries), "recovery": int(recoveries) > self._last_recoveries,
                    "help_requested": bool(help_requested), "battery_v": _num(battery_v)}
            self._last_recoveries = max(self._last_recoveries, int(recoveries))
            self._last_key, self._last_write = key, now
            self._write(data, now)
        except Exception as error:  # noqa: BLE001 - la telemetria nunca rompe el control
            self._fail(error)

    def stop_event(self, *, requested_age_s: float, source: str, cliff: bool = False) -> None:
        """Parada pedida (Ctrl+C/ESPACIO/panel/arbitro) y YA aplicada a motores. ``requested_age_s`` = hace cuanto se pidio."""
        try:
            now = self._clock()
            age = max(0.0, _num(requested_age_s) or 0.0)
            data = {"t": self.rel(now), "event": "parada", "action": "PARAR", "speed": 0.0, "cliff": bool(cliff),
                    "stop_requested_at": self.rel(now - age), "stop_applied_at": self.rel(now),
                    "stop_source": str(source)[:40]}
            self._last_key = None
            self._write(data, now, flush=True)
        except Exception as error:  # noqa: BLE001
            self._fail(error)

    def incident(self, *, incident_id: str | None, method: str) -> None:
        """Incidencia anotada y con qué método se ubicó la basura (``proyeccion`` o ``pose_robot``). Nunca lanza."""
        try:
            now = self._clock()
            self._write({"t": self.rel(now), "event": "incidencia", "incident_id": str(incident_id)[:40],
                         "metodo": str(method)[:20]}, now)
        except Exception as error:  # noqa: BLE001
            self._fail(error)

    def close(self, outcome: str = "") -> None:
        """Registro final con el resultado y cierre. Idempotente. Nunca lanza."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            try:
                now = self._clock()
                self._write({"t": self.rel(now), "event": "fin", "action": "PARAR", "speed": 0.0,
                             "outcome": str(outcome)[:120]}, now, flush=True)
            except Exception as error:  # noqa: BLE001
                self._fail(error)
            self._close_file()

    # ---- disco ----
    def _write(self, data: dict, now: float, *, flush: bool = False) -> None:
        line = json.dumps(data, ensure_ascii=False, separators=(",", ":")) + "\n"
        with self._lock:
            if self._closed and data.get("event") != "fin":
                return
            fh = self._open(now)
            if fh is None:
                self.dropped += 1
                return
            try:
                if self._size + len(line) > self._max_bytes:
                    fh = self._rotate(now)
                    if fh is None:
                        self.dropped += 1
                        return
                fh.write(line)
                self._size += len(line)
                self.records += 1
                if flush or now - self._last_flush >= self._flush_s:
                    fh.flush()
                    self._last_flush = now
            except OSError as error:
                self.dropped += 1
                self._close_file()
                self._retry_at = now + RETRY_S
                self._fail(error)

    def _open(self, now: float) -> TextIO | None:
        if self._fh is not None:
            return self._fh
        if now < self._retry_at:
            return None
        try:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            self._size = self._path.stat().st_size if self._path.exists() else 0
            self._fh = self._path.open("a", encoding="utf-8")
        except OSError as error:
            self._retry_at = now + RETRY_S
            self._fail(error)
            return None
        return self._fh

    def _rotate(self, now: float) -> TextIO | None:
        self._close_file()
        backup = self._path.with_name(self._path.name + ".1")
        try:
            self._path.replace(backup)
        except OSError as error:
            self._fail(error)
        self._size = 0
        return self._open(now)

    def _close_file(self) -> None:
        fh, self._fh = self._fh, None
        if fh is not None:
            try:
                fh.close()
            except OSError as error:
                self._fail(error)

    def _fail(self, error: Exception) -> None:
        self._failures += 1
        if self._failures % LOG_EVERY == 1:
            try:
                self._log(f"aviso: telemetria del banco no escribe ({type(error).__name__}), {self._failures} veces")
            except Exception:  # noqa: BLE001, S110
                pass
