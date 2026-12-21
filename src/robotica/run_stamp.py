"""Sello de ejecución de la misión (H3-07): qué código y qué configuración se ejecutó.

Al arrancar se registra el SHA de git del código, si el árbol tiene cambios
locales (con la lista de archivos), el SHA-256 de la configuración efectiva
(argumentos tras el análisis y umbrales derivados, sin secretos) y la velocidad
efectiva. Solo informa: nunca toca motores. ``git`` se inyecta (``GitRunner``)
para probarlo sin repositorio; si no está disponible el resultado es
``desconocido`` en lugar de fallar.
"""

from __future__ import annotations

import hashlib
import json
import re
import subprocess
from datetime import datetime, timezone
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path
from typing import Any

UNKNOWN = "desconocido"
TREE_CLEAN, TREE_MODIFIED, TREE_UNKNOWN = "LIMPIO", "MODIFICADO", "DESCONOCIDO"
MAX_LISTED_FILES = 20
MAX_FILE_NAME_CHARS = 120
GIT_TIMEOUT_S = 5.0
_SHA_RE = re.compile(r"^[0-9a-f]{40}$")
_SECRET_KEY_RE = re.compile(r"(?i)token|clave|key|secret|password|passwd")

# (códigos de salida, salida estándar) de ``git <args>``; puede lanzar (git ausente, tiempo agotado).
GitRunner = Callable[[Sequence[str]], tuple[int, str]]


def make_git_runner(cwd: Path, *, timeout_s: float = GIT_TIMEOUT_S) -> GitRunner:
    """Ejecuta ``git`` dentro de ``cwd`` (el repositorio del código, no el directorio de trabajo)."""

    def run(args: Sequence[str]) -> tuple[int, str]:
        done = subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True,
                              encoding="utf-8", errors="replace", timeout=timeout_s, check=False)
        return done.returncode, done.stdout

    return run


def default_git_runner() -> GitRunner:
    return make_git_runner(Path(__file__).resolve().parent)


def _changed_files(status: str) -> list[str]:
    names: list[str] = []
    for line in status.splitlines():
        name = line[3:].strip()
        if " -> " in name:
            name = name.split(" -> ", 1)[1]
        name = name.strip('"')
        if name:
            names.append(name[:MAX_FILE_NAME_CHARS])
    return names


def read_git_state(git: GitRunner | None = None) -> dict[str, Any]:
    """SHA, estado del árbol y archivos modificados; ``desconocido`` si git no responde."""
    run = git or default_git_runner()
    state: dict[str, Any] = {"sha": UNKNOWN, "arbol": TREE_UNKNOWN, "archivos_modificados": [],
                             "archivos_total": 0}
    try:
        code, out = run(["rev-parse", "HEAD"])
        sha = out.strip()
        if code != 0 or not _SHA_RE.fullmatch(sha):
            return state
        state["sha"] = sha
        code, status = run(["status", "--porcelain"])
    except Exception:  # noqa: BLE001 - git ausente o sin respuesta: el sello sigue sin él
        return state
    if code != 0:
        return state
    files = _changed_files(status)
    state["arbol"] = TREE_MODIFIED if files else TREE_CLEAN
    state["archivos_modificados"] = files[:MAX_LISTED_FILES]
    state["archivos_total"] = len(files)
    return state


def _plain(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, Mapping):
        return {str(k): _plain(v) for k, v in value.items() if not _SECRET_KEY_RE.search(str(k))}
    if isinstance(value, (list, tuple, set, frozenset)):
        items = [_plain(v) for v in value]
        return sorted(items, key=str) if isinstance(value, (set, frozenset)) else items
    return str(value)


def effective_config(args: Any, extra: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """Argumentos ya analizados (más ``extra``, p. ej. umbrales derivados) sin claves ni tokens."""
    values = dict(args) if isinstance(args, Mapping) else dict(vars(args))
    values.update(extra or {})
    return _plain(values)


def config_sha256(config: Mapping[str, Any]) -> str:
    raw = json.dumps(config, sort_keys=True, ensure_ascii=False, separators=(",", ":"), default=str)
    return hashlib.sha256(raw.encode("utf-8")).hexdigest()


def build_stamp(args: Any, *, speed: float, extra: Mapping[str, Any] | None = None,
                git: GitRunner | None = None, api_forced_failure: str | None = None,
                settings: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """Sello público (JSON simple, sin secretos) que va al log, al panel y al informe.

    ``settings`` es la configuración YA resuelta (kp, kd, umbrales, SHA del modelo y de la calibración...).
    """
    state = read_git_state(git)
    config = effective_config(args, extra)
    if settings:  # SHA del modelo, de la calibración y de la referencia de suelo: si cambian, cambia el hash
        config = {**config, "ajustes": _plain(dict(settings))}
    stamp = {**state, "config_sha256": config_sha256(config),
             "velocidad": speed, "api_fallo_forzado": api_forced_failure}
    if settings:
        stamp["ajustes"] = _plain(dict(settings))
    return stamp


CLOCK_TIMEOUT_S = 2.0
ClockRunner = Callable[[], str]


def _timedatectl_ntp() -> str:
    done = subprocess.run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"], capture_output=True,
                          text=True, encoding="utf-8", errors="replace", timeout=CLOCK_TIMEOUT_S, check=False)
    return done.stdout if done.returncode == 0 else ""


def read_clock(*, ntp: ClockRunner | None = None, now: Callable[[], datetime] | None = None) -> dict[str, Any]:
    """``{"ntp_sincronizado": bool|None, "hora_pi_utc": iso}``; None si timedatectl no responde (p. ej. sin systemd)."""
    try:
        answer = (ntp or _timedatectl_ntp)().strip().lower()
    except Exception:  # noqa: BLE001 - sin timedatectl o tiempo agotado
        answer = ""
    synced = True if answer == "yes" else False if answer == "no" else None
    return {"ntp_sincronizado": synced, "hora_pi_utc": (now or (lambda: datetime.now(timezone.utc)))().isoformat()}


def is_modified(stamp: Mapping[str, Any]) -> bool:
    return stamp.get("arbol") == TREE_MODIFIED


def _flat(value: Any) -> str:
    if isinstance(value, Mapping):
        return "{" + ",".join(f"{k}={_flat(v)}" for k, v in value.items()) + "}"
    return str(value)


def stamp_lines(stamp: Mapping[str, Any]) -> list[str]:
    """Líneas legibles del sello para el log de arranque."""
    lines = [f"SELLO código: {stamp.get('sha', UNKNOWN)} · árbol: {stamp.get('arbol', TREE_UNKNOWN)}",
             f"SELLO configuración SHA-256: {stamp.get('config_sha256', UNKNOWN)} · "
             f"velocidad efectiva: {stamp.get('velocidad')}"]
    settings = stamp.get("ajustes")
    if isinstance(settings, Mapping) and settings:
        lines.append("SELLO ajustes: " + " ".join(f"{key}={_flat(value)}" for key, value in settings.items()))
    if is_modified(stamp):
        files = ", ".join(stamp.get("archivos_modificados") or ())
        lines.append(f"AVISO: CÓDIGO MODIFICADO respecto al commit ({stamp.get('archivos_total', 0)} "
                     f"archivos): {files}")
    if stamp.get("api_fallo_forzado"):
        lines.append(f"AVISO: ENSAYO con fallo de API forzado ({stamp['api_fallo_forzado']}); "
                     "no hay llamadas reales a la API")
    preflight = stamp.get("api_preflight")
    if isinstance(preflight, Mapping):
        lines.append("API: clave/cuota OK" if preflight.get("ok") else
                     f"AVISO: API: clave/cuota NO OK ({preflight.get('reason', UNKNOWN)})")
    clock = stamp.get("reloj")
    if isinstance(clock, Mapping):
        if clock.get("ntp_sincronizado") is False:
            lines.append("AVISO: reloj de la Pi SIN sincronizar con NTP: las horas de las evidencias pueden estar "
                         "desfasadas")
        lines.append(f"SELLO reloj Pi (UTC): {clock.get('hora_pi_utc')} · NTP: {clock.get('ntp_sincronizado')}")
    return lines
