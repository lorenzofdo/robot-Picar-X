"""Estado de la app de incidencias: aviso recibido, recogida y descartada.

La app tiene su PROPIO archivo ``datos/incidencias_app.jsonl`` (JSON Lines, solo
añadir, ``fsync`` en cada evento) y es su único escritor. La misión sigue siendo
la única que escribe ``datos/incidencias.jsonl``; este módulo solo lo lee.

Estados: NUEVA -> AVISO_RECIBIDO -> RECOGIDA | DESCARTADA (los finales no se
deshacen). Permisos (el llamador ya autenticó al usuario ``by``):

* ``acknowledge``: cualquier usuario autenticado.
* ``collect``: solo un responsable asignado a esa incidencia (``OPERADOR`` no).
  Se permite desde NUEVA: cuenta también como aviso.
* ``dismiss``: un responsable asignado o ``OPERADOR``.

NADA de este módulo manda órdenes al robot ni interviene en la cadena de parada;
la misión solo consulta ``is_acknowledged`` para decidir si sigue buscando.
"""

from __future__ import annotations

import json
import logging
import os
import threading
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from robotica.app_users import OPERATOR
from robotica.incident_log import MAX_NOTE_CHARS, STATUS_PENDING, Incident, IncidentLog, append_line
from robotica.zones import NO_ZONE_ID, ZoneMap

DEFAULT_APP_PATH = Path("datos/incidencias_app.jsonl")
MAX_READ_BYTES = 20 * 1024 * 1024  # tope de lectura por archivo: si se pasa, solo se lee la cola
LOGGER = logging.getLogger(__name__)

STATE_NEW = "NUEVA"
STATE_ACKNOWLEDGED = "AVISO_RECIBIDO"
STATE_COLLECTED = "RECOGIDA"
STATE_DISMISSED = "DESCARTADA"
FINAL_STATES = (STATE_COLLECTED, STATE_DISMISSED)

EVENT_ACK = "aviso_recibido"
EVENT_COLLECT = "recogida"
EVENT_DISMISS = "descartada"
_EVENT_TARGET = {EVENT_ACK: STATE_ACKNOWLEDGED, EVENT_COLLECT: STATE_COLLECTED, EVENT_DISMISS: STATE_DISMISSED}
_ALLOWED_FROM = {
    EVENT_ACK: (STATE_NEW,),
    EVENT_COLLECT: (STATE_NEW, STATE_ACKNOWLEDGED),
    EVENT_DISMISS: (STATE_NEW, STATE_ACKNOWLEDGED),
}

# Códigos de AppResult.code (la app web los traduce a HTTP: PROHIBIDO -> 403, NO_EXISTE -> 404,
# ESTADO -> 409, NOTA_INVALIDA/USUARIO_INVALIDO -> 400, ERROR_ES -> 500).
CODE_OK = "OK"
CODE_NOT_FOUND = "NO_EXISTE"
CODE_FORBIDDEN = "PROHIBIDO"
CODE_STATE = "ESTADO"
CODE_BAD_NOTE = "NOTA_INVALIDA"
CODE_BAD_USER = "USUARIO_INVALIDO"
CODE_IO = "ERROR_ES"
MAX_USER_CHARS = 32


@dataclass(frozen=True)
class AppResult:
    """``ok`` y, si procede, el estado resultante; si no, ``code`` y ``reason`` explican el rechazo."""

    ok: bool
    code: str
    reason: str
    state: str | None = None


@dataclass(frozen=True)
class AppEvent:
    event: str
    incident_id: str
    by: str
    at: datetime
    note: str | None = None

    def to_dict(self) -> dict[str, object]:
        return {"event": self.event, "incident_id": self.incident_id, "by": self.by,
                "at": self.at.isoformat(), "note": self.note}


def _parse_event(line: str) -> AppEvent:
    raw = json.loads(line)
    kind = raw["event"]
    if kind not in _EVENT_TARGET or not isinstance(raw["by"], str) or not isinstance(raw["incident_id"], str):
        raise ValueError("evento inválido")
    at = datetime.fromisoformat(raw["at"])
    if at.tzinfo is None:
        raise ValueError("hora sin zona")
    note = raw.get("note")
    if note is not None and not isinstance(note, str):
        raise ValueError("nota inválida")
    return AppEvent(kind, raw["incident_id"], raw["by"], at, note)


def _replay(events: tuple[AppEvent, ...]) -> tuple[str, tuple[AppEvent, ...], int]:
    """Aplica los eventos de una incidencia: (estado, eventos válidos, ignorados)."""
    state, valid, skipped = STATE_NEW, [], 0
    for event in events:
        if state in FINAL_STATES or state not in _ALLOWED_FROM[event.event]:
            skipped += 1
            continue
        state = _EVENT_TARGET[event.event]
        valid.append(event)
    return state, tuple(valid), skipped


def _clean_note(note: object) -> tuple[str | None, bool]:
    """(nota limpia, válida)."""
    if note is None:
        return None, True
    text = note.strip() if isinstance(note, str) else ""
    if not text or len(text) > MAX_NOTE_CHARS or not text.isprintable():
        return None, False
    return text, True


@dataclass(frozen=True)
class PhotoRef:
    """Datos internos de la foto de una incidencia (NO forman parte de las vistas de la app)."""

    path: str
    sha256: str | None
    assignees: tuple[str, ...]


@dataclass(frozen=True)
class _IncidentsSnapshot:
    key: tuple | None
    incidents: tuple[Incident, ...]
    index: dict[str, Incident]
    truncated: bool


@dataclass(frozen=True)
class _EventsSnapshot:
    key: tuple | None
    grouped: dict[str, tuple[AppEvent, ...]]
    skipped: int
    truncated: bool


def _stat_key(path: Path) -> tuple | None:
    """(mtime_ns, tamaño) o None si no existe: clave de la caché de lectura."""
    try:
        info = path.stat()
    except OSError:
        return None
    return (info.st_mtime_ns, info.st_size)


class AppStore:
    """Une las incidencias de la misión con el estado de la app. Seguro para varios hilos.

    Rendimiento: cada JSONL se parsea una vez y se cachea por (mtime_ns, tamaño); el parseo
    se hace FUERA del candado, que solo protege el append y el intercambio de la caché. Los
    archivos mayores que ``max_read_bytes`` se leen solo por la cola (``truncated`` = True).
    """

    def __init__(self, *, incidents_path: str | Path, app_path: str | Path = DEFAULT_APP_PATH,
                 zones: ZoneMap, max_read_bytes: int = MAX_READ_BYTES) -> None:
        self._incidents = IncidentLog(incidents_path)
        self._app_path = Path(app_path)
        self._zones = zones
        self._max_read_bytes = max_read_bytes
        self._lock = threading.RLock()
        self._incidents_cache: _IncidentsSnapshot | None = None
        self._events_cache: _EventsSnapshot | None = None
        self.skipped_lines = 0  # líneas ilegibles o incoherentes ignoradas en la última lectura
        self.truncated = False  # True si algún archivo superó el tope y solo se leyó su cola

    # --- lectura (con caché) ---

    def _parse_events_file(self, cap: int) -> tuple[dict[str, tuple[AppEvent, ...]], int, bool]:
        grouped: dict[str, list[AppEvent]] = {}
        skipped = 0
        truncated = False
        if self._app_path.is_file():
            with self._app_path.open("rb") as handle:
                size = os.fstat(handle.fileno()).st_size
                if size > cap:
                    handle.seek(size - cap)
                    handle.readline()  # la primera línea, cortada por el salto, se descarta
                    truncated = True
                for raw_line in handle:
                    line = raw_line.decode("utf-8", errors="replace")
                    if not line.strip():
                        continue
                    try:
                        event = _parse_event(line)
                    except (ValueError, KeyError, TypeError, AttributeError):
                        skipped += 1
                        continue
                    grouped.setdefault(event.incident_id, []).append(event)
        return {key: tuple(value) for key, value in grouped.items()}, skipped, truncated

    def _events_snapshot(self) -> _EventsSnapshot:
        key = _stat_key(self._app_path)
        with self._lock:
            cached = self._events_cache
        if cached is None or cached.key != key:
            grouped, skipped, truncated = self._parse_events_file(self._max_read_bytes)  # sin candado
            cached = _EventsSnapshot(key, grouped, skipped, truncated)
            if truncated:
                LOGGER.warning("App incidencias: %s supera el tope de lectura; se lee solo la cola.",
                               self._app_path.name)
            with self._lock:
                self._events_cache = cached
        return cached

    def _incidents_snapshot(self) -> _IncidentsSnapshot:
        key = _stat_key(self._incidents.path)
        with self._lock:
            cached = self._incidents_cache
        if cached is None or cached.key != key:
            contents = self._incidents.load(max_bytes=self._max_read_bytes)  # sin candado
            cached = _IncidentsSnapshot(key, contents.incidents,
                                        {i.incident_id: i for i in contents.incidents}, contents.truncated)
            if contents.truncated:
                LOGGER.warning("App incidencias: %s supera el tope de lectura; se lee solo la cola.",
                               self._incidents.path.name)
            with self._lock:
                self._incidents_cache = cached
        return cached

    def _snapshots(self) -> tuple[_IncidentsSnapshot, _EventsSnapshot]:
        incidents, events = self._incidents_snapshot(), self._events_snapshot()
        self.skipped_lines = events.skipped
        self.truncated = incidents.truncated or events.truncated
        return incidents, events

    def _resolve(self, incident: Incident) -> tuple[str, str | None, tuple[str, ...]]:
        """(id de zona, nombre, responsables): lo guardado en la incidencia o, si falta, por ubicación."""
        loc = incident.location
        zone = None
        if loc is not None:
            zone = self._zones.zone_for(loc.get("x_cm"), loc.get("y_cm"))
        zone_id = incident.zone or (zone.zone_id if zone else NO_ZONE_ID)
        known = self._zones.zone_by_id(zone_id) or zone
        assignees = incident.assignees or self._zones.assignees(known)
        return zone_id, (known.name if known else None), assignees

    def _view(self, incident: Incident, events: tuple[AppEvent, ...], viewer: str | None) -> dict:
        state, history, _ = _replay(events)
        zone_id, zone_name, assignees = self._resolve(incident)
        item = incident.to_dict()
        # La app no necesita (ni debe ver) rutas del disco ni huellas: solo si hay foto.
        for hidden in ("photo", "photo_sha256", "model_sha256"):
            item.pop(hidden, None)
        item["has_photo"] = bool(incident.photo)
        item.update({
            "zone": zone_id, "zone_name": zone_name, "assignees": list(assignees),
            "assignee_aliases": [self._zones.alias_of(a) or a for a in assignees],
            "app_state": state, "history": [e.to_dict() for e in history],
        })
        if viewer is not None:
            open_ = state not in FINAL_STATES and incident.status == STATUS_PENDING
            mine = viewer in assignees
            item["can"] = {"aviso": open_ and state == STATE_NEW, "recogida": open_ and mine,
                           "descartar": open_ and (mine or viewer == OPERATOR)}
        return item

    def list_page(self, *, viewer: str | None = None, limit: int | None = None,
                  only_assigned_to: str | None = None) -> tuple[tuple[dict, ...], int]:
        """(las ``limit`` incidencias más recientes, más antiguas primero; total que cumple el filtro).

        ``only_assigned_to``: solo las asignadas a ese usuario. Sin ``limit`` devuelve todas.
        """
        incidents, events = self._snapshots()
        matching = incidents.incidents
        if only_assigned_to is not None:
            matching = tuple(i for i in matching if only_assigned_to in self._resolve(i)[2])
        chosen = matching if limit is None else (matching[-limit:] if limit > 0 else ())
        return (tuple(self._view(i, events.grouped.get(i.incident_id, ()), viewer) for i in chosen),
                len(matching))

    def list(self, *, viewer: str | None = None) -> tuple[dict, ...]:
        """Incidencias (más antiguas primero) con zona, responsables, estado de la app e historial.

        Con ``viewer`` añade ``can`` = {aviso, recogida, descartar}: lo que ese usuario puede hacer ahora.
        """
        return self.list_page(viewer=viewer)[0]

    def _locate(self, incident_id: str, viewer: str | None = None) -> tuple[dict | None, tuple | None]:
        """(vista, clave de caché del archivo de la app usada): búsqueda por índice, sin recorrer todo."""
        incidents, events = self._snapshots()
        incident = incidents.index.get(incident_id)
        if incident is None:
            return None, events.key
        return self._view(incident, events.grouped.get(incident_id, ()), viewer), events.key

    def get(self, incident_id: str, *, viewer: str | None = None) -> dict | None:
        return self._locate(incident_id, viewer)[0]

    def photo_ref(self, incident_id: str) -> PhotoRef | None:
        """Ruta y huella de la foto (uso interno del servidor) o None si no existe o no tiene foto."""
        incident = self._snapshots()[0].index.get(incident_id)
        if incident is None or not incident.photo:
            return None
        return PhotoRef(incident.photo, incident.photo_sha256, tuple(self._resolve(incident)[2]))

    def state_of(self, incident_id: str) -> str | None:
        """Estado de la app de esa incidencia, o None si no existe."""
        item = self.get(incident_id)
        return None if item is None else item["app_state"]

    def is_acknowledged(self, incident_id: str) -> bool:
        """True si ya hay aviso (o recogida/descarte): la misión puede seguir buscando."""
        return self.state_of(incident_id) not in (None, STATE_NEW)

    # --- escritura ---

    def acknowledge(self, incident_id: str, *, by: str, now: datetime) -> AppResult:
        return self._apply(EVENT_ACK, incident_id, by, now, None)

    def collect(self, incident_id: str, *, by: str, now: datetime, note: str | None = None) -> AppResult:
        return self._apply(EVENT_COLLECT, incident_id, by, now, note)

    def dismiss(self, incident_id: str, *, by: str, now: datetime, note: str | None = None) -> AppResult:
        return self._apply(EVENT_DISMISS, incident_id, by, now, note)

    def _check(self, kind: str, item: dict, by: str) -> AppResult | None:
        """Motivo de rechazo o None si ``by`` puede aplicar ``kind`` a la incidencia."""
        assigned = by in item["assignees"]
        if kind == EVENT_COLLECT and not assigned:
            return AppResult(False, CODE_FORBIDDEN, "solo un responsable asignado puede marcar la recogida")
        if kind == EVENT_DISMISS and not (assigned or by == OPERATOR):
            return AppResult(False, CODE_FORBIDDEN, "solo un responsable asignado o el operador puede descartar")
        state = item["app_state"]
        if state in FINAL_STATES or item["status"] != STATUS_PENDING:
            return AppResult(False, CODE_STATE, "la incidencia ya está cerrada", state)
        if state not in _ALLOWED_FROM[kind]:
            return AppResult(False, CODE_STATE, f"la incidencia ya está en {state}", state)
        return None

    def _apply(self, kind: str, incident_id: str, by: object, now: datetime, note: object) -> AppResult:
        if not isinstance(by, str) or not by.strip() or len(by) > MAX_USER_CHARS or not by.isprintable():
            return AppResult(False, CODE_BAD_USER, "usuario no válido")
        if not isinstance(now, datetime) or now.tzinfo is None:
            raise ValueError("now debe ser un datetime con zona horaria")
        clean_note, note_ok = _clean_note(note)
        if not note_ok:
            return AppResult(False, CODE_BAD_NOTE, f"la nota debe ser texto de 1 a {MAX_NOTE_CHARS} caracteres")
        item, events_key = self._locate(incident_id)  # el parseo (caro) ocurre fuera del candado
        with self._lock:
            if item is not None and _stat_key(self._app_path) != events_key:
                item, _ = self._locate(incident_id)  # otro hilo escribió entre medias: se relee (raro)
            if item is None:
                return AppResult(False, CODE_NOT_FOUND, "no existe esa incidencia")
            rejection = self._check(kind, item, by)
            if rejection is not None:
                return rejection
            return self._append(AppEvent(kind, incident_id, by, now, clean_note))

    def _append(self, event: AppEvent) -> AppResult:
        line = json.dumps(event.to_dict(), ensure_ascii=False, separators=(",", ":"))
        try:
            # Un único os.write sobre un fd O_APPEND; si había una línea cortada, se antepone \n.
            append_line(self._app_path, line)
        except OSError as error:
            return AppResult(False, CODE_IO, f"no se pudo guardar: {type(error).__name__}")
        return AppResult(True, CODE_OK, "ok", _EVENT_TARGET[event.event])
