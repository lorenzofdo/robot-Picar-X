"""Generación del informe final de misión (HTML autocontenido y resumen JSON).

Al finalizar la misión (y nunca durante la marcha), reúne los registros de cada
ronda del ``MissionRunner``, las llamadas a la API externa (``informes_api.jsonl``),
las incidencias anotadas (``incidencias.jsonl``) y el resumen de telemetría por
ronda (``telemetria/mision_<id>_r*.jsonl``), y escribe en
``<informes_dir>/<mission_id>/``:

* ``informe.html``: página HTML autocontenida con CSS en línea (y reglas
  ``@media print`` para guardar en PDF desde el navegador), mapa esquemático en
  SVG del circuito de patrulla coloreado por estado de cada bahía, tarjetas por
  foto con imagen incrustada en base64 (validada y acotada en tamaño), decisión
  local e informe de la API, tabla de incidencias y aviso de seguridad.
* ``resumen.json``: resumen limpio (sin rutas del sistema de archivos, sin
  claves y sin imágenes) para el histórico del panel web.

Seguridad: solo lectura y escritura de informe al cierre; jamás toca motores,
dirección ni ``stop_arbiter``. Todo texto dinámico se escapa con ``html.escape``
(prevención de XSS desde respuestas de la API o nombres). Se eliminan rutas del
sistema de archivos y secretos conocidos. ``write_report`` nunca lanza
excepciones para no alterar el código de salida de la misión.
"""

from __future__ import annotations

import base64
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import html
import json
import os
from pathlib import Path
import re
from typing import Any

from robotica.camera_validation import validate_camera_image
from robotica.external_report import photo_basename

DEFAULT_REPORTS_DIR = Path("datos/misiones")
MAX_PHOTO_EMBED_BYTES = 1_500_000  # 1,5 MB por foto
MAX_TOTAL_EMBED_BYTES = 6_000_000  # 6 MB en total para todo el informe
MISSION_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")
_PATH_PATTERN = re.compile(
    r"(?:[A-Za-z]:\\[^\s\"'<>]+|/(?:home|root|run|tmp|var|usr|etc|opt|mnt|srv|Users|private)/[^\s\"'<>]+)"
)
_SECRET_PATTERN = re.compile(r"(?i)(bearer\s+|x-api-key\W+|sk-)[A-Za-z0-9._\-]{6,}")

SAFETY_NOTICE = "Informe informativo generado al finalizar la misión; no autoriza movimiento."


@dataclass(frozen=True)
class ReportWriteResult:
    """Resultado de escribir ``informe.html`` y ``resumen.json``; nunca lanza."""

    ok: bool
    reason: str
    mission_id: str | None = None
    report_dir: Path | None = None
    html_path: Path | None = None
    summary_path: Path | None = None


def _env_secrets(extra: Sequence[str] = ()) -> tuple[str, ...]:
    raw = [
        os.environ.get("UAX_API_KEY", ""),
        os.environ.get("UAX_PANEL_TOKEN", ""),
        *extra,
    ]
    seen: list[str] = []
    for item in raw:
        if isinstance(item, str):
            val = item.strip()
            if val and val not in seen:
                seen.append(val)
    return tuple(seen)


def _scrub_text(value: object, secrets: Sequence[str] = (), *, max_chars: int = 4000) -> str:
    if value is None:
        return ""
    text = value if isinstance(value, str) else str(value)
    for secret in secrets:
        if secret:
            text = text.replace(secret, "***")
    text = _SECRET_PATTERN.sub(lambda m: m.group(1) + "***", text)
    text = _PATH_PATTERN.sub("[ruta]", text)
    return text[:max_chars]


def _esc(value: object, secrets: Sequence[str] = (), *, default: str = "-", max_chars: int = 2000) -> str:
    cleaned = _scrub_text(value, secrets, max_chars=max_chars).strip()
    if not cleaned:
        return html.escape(default, quote=True)
    return html.escape(cleaned, quote=True)


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _sha256_file(path: Path) -> str | None:
    try:
        digest = hashlib.sha256()
        with path.open("rb") as handle:
            for block in iter(lambda: handle.read(1 << 16), b""):
                digest.update(block)
        return digest.hexdigest()
    except OSError:
        return None


def _read_jsonl(path: Path | None) -> list[dict[str, Any]]:
    if path is None:
        return []
    try:
        file = Path(path)
        if not file.is_file():
            return []
        items: list[dict[str, Any]] = []
        with file.open("r", encoding="utf-8", errors="replace") as handle:
            for line in handle:
                text = line.strip()
                if not text:
                    continue
                try:
                    obj = json.loads(text)
                except ValueError:
                    continue
                if isinstance(obj, dict):
                    items.append(obj)
        return items
    except OSError:
        return []


def _load_api_log_for_mission(api_log_path: Path | None, mission_id: str) -> dict[tuple[int, int], list[dict[str, Any]]]:
    grouped: dict[tuple[int, int], list[dict[str, Any]]] = {}
    for entry in _read_jsonl(api_log_path):
        if entry.get("mission_id") != mission_id:
            continue
        # Las llamadas de los exámenes (EXAMINAR, obstáculo, vistas) van con station_id «EXAMEN-…» y la misma
        # ronda/foto 0: no son la foto de la bahía y no deben sustituir su respuesta, modelo ni huella.
        if str(entry.get("station_id") or "").startswith("EXAMEN-"):
            continue
        rnd = entry.get("round")
        idx = entry.get("photo_index")
        if not isinstance(rnd, int) or isinstance(rnd, bool):
            continue
        if not isinstance(idx, int) or isinstance(idx, bool):
            idx = 0
        grouped.setdefault((rnd, idx), []).append(entry)
    return grouped


def _load_telemetry_summaries(telemetry_dir: Path | None, mission_id: str) -> dict[int, dict[str, Any]]:
    if telemetry_dir is None:
        return {}
    folder = Path(telemetry_dir)
    if not folder.is_dir():
        return {}
    summaries: dict[int, dict[str, Any]] = {}
    pattern = f"mision_{mission_id}_r*.jsonl"
    try:
        files = sorted(folder.glob(pattern))
    except OSError:
        return {}
    for file in files:
        records = _read_jsonl(file)
        if not records:
            continue
        resumen = None
        for rec in reversed(records):
            if isinstance(rec.get("resumen"), dict):
                resumen = dict(rec["resumen"])
                break
        m = re.search(r"_r(\d+)\.jsonl$", file.name)
        rnd = int(m.group(1)) if m else (resumen.get("ronda") if isinstance(resumen, dict) else None)
        if not isinstance(rnd, int):
            continue
        if resumen is None:
            samples = [r for r in records if "resumen" not in r]
            resumen = {"ronda": rnd, "muestras": len(samples), "intervalo_medio_ms": None,
                       "intervalo_max_ms": None, "fases": []}
        duracion_s = sum(
            float(f.get("duracion_s", 0.0))
            for f in (resumen.get("fases") or ())
            if isinstance(f, Mapping) and isinstance(f.get("duracion_s"), (int, float))
        )
        resumen["duracion_total_s"] = round(duracion_s, 2)
        summaries[rnd] = resumen
    return summaries


def _load_mission_incidents(
    incidents_path: Path | None,
    *,
    incident_ids: set[str],
    photo_shas: set[str],
    photo_names: set[str],
    started_dt: datetime | None,
    ended_dt: datetime | None,
    secrets: Sequence[str],
) -> tuple[list[dict[str, Any]], str | None]:
    """Incidencias de la misión y, si el registro no se pudo leer entero, el motivo (sin rutas)."""
    if incidents_path is None:
        return [], None
    try:
        from robotica.incident_log import IncidentLog

        contents = IncidentLog(incidents_path).load()
        loaded = contents.incidents
    except Exception as error:
        # Antes se devolvía [] en silencio y el informe decía «0 incidencias».
        detail = getattr(error, "strerror", None)
        motivo = f"{type(error).__name__} ({detail})" if detail else type(error).__name__
        return [], _scrub_text(f"registro ilegible: {motivo}", secrets, max_chars=160)
    problem = None
    skipped = getattr(contents, "skipped_lines", 0)
    if isinstance(skipped, int) and skipped > 0:
        problem = f"registro ilegible: {skipped} línea(s) ignorada(s)"
    matched: list[dict[str, Any]] = []
    for inc in loaded:
        inc_photo_name = photo_basename(inc.photo)
        by_id = inc.incident_id in incident_ids
        by_sha = bool(inc.photo_sha256 and inc.photo_sha256 in photo_shas)
        by_name = bool(inc_photo_name and inc_photo_name in photo_names)
        by_time = False
        if started_dt is not None and ended_dt is not None and isinstance(inc.created_at, datetime):
            # Margen de 2 segundos por redondeos de reloj
            by_time = (started_dt.timestamp() - 2.0) <= inc.created_at.timestamp() <= (ended_dt.timestamp() + 2.0)
        if not (by_id or by_sha or by_name or by_time):
            continue
        matched.append({
            "incident_id": _scrub_text(inc.incident_id, secrets, max_chars=80),
            "created_at": inc.created_at.isoformat(),
            "station_id": _scrub_text(inc.station_id, secrets, max_chars=64),
            "category": _scrub_text(inc.category, secrets, max_chars=64) if inc.category else None,
            "confidence": round(float(inc.confidence), 3),
            "reason": _scrub_text(inc.reason, secrets, max_chars=120),
            "photo_name": inc_photo_name,
            "photo_sha256": inc.photo_sha256,
            "photo_problem": _scrub_text(inc.photo_problem, secrets, max_chars=120) if inc.photo_problem else None,
            "status": _scrub_text(inc.status, secrets, max_chars=32),
            "note": _scrub_text(inc.note, secrets, max_chars=200) if inc.note else None,
        })
    return matched, problem


def _parse_iso(value: object) -> datetime | None:
    if not isinstance(value, str) or not value.strip():
        return None
    try:
        dt = datetime.fromisoformat(value)
        return dt if dt.tzinfo is not None else dt.replace(tzinfo=timezone.utc)
    except ValueError:
        return None


def _merge_photo_api(
    round_num: int,
    photo_index: int,
    runner_entry: Mapping[str, Any] | None,
    log_entries: list[dict[str, Any]],
    secrets: Sequence[str],
) -> dict[str, Any]:
    last_log = log_entries[-1] if log_entries else {}
    state = (
        (runner_entry.get("state") if runner_entry else None)
        or last_log.get("state")
        or "NOT_REQUESTED"
    )
    reason = (runner_entry.get("reason") if runner_entry else None) or last_log.get("reason")
    latency_ms = (runner_entry.get("latency_ms") if runner_entry else None)
    if latency_ms is None:
        latency_ms = last_log.get("latency_ms")
    raw_report = (runner_entry.get("report") if runner_entry else None) or last_log.get("report")
    report: dict[str, str] | None = None
    if isinstance(raw_report, Mapping):
        report = {
            "observacion": _scrub_text(raw_report.get("observacion"), secrets, max_chars=600),
            "riesgo": _scrub_text(raw_report.get("riesgo"), secrets, max_chars=64),
            "recomendacion": _scrub_text(raw_report.get("recomendacion"), secrets, max_chars=600),
        }
    attempts = (runner_entry.get("attempts") if runner_entry else None)
    if not attempts:
        attempts = last_log.get("attempt") or len(log_entries) or 0
    return {
        "photo_index": photo_index,
        "photo_name": photo_basename(
            (runner_entry.get("photo_name") if runner_entry else None) or last_log.get("photo_name")
        ),
        "state": str(state),
        "reason": _scrub_text(reason, secrets, max_chars=120) if reason else None,
        "latency_ms": round(float(latency_ms), 1) if isinstance(latency_ms, (int, float)) else None,
        "attempts": int(attempts) if isinstance(attempts, int) else 0,
        "provider": _scrub_text(last_log.get("provider"), secrets, max_chars=40) if last_log.get("provider") else None,
        "model": _scrub_text(last_log.get("model"), secrets, max_chars=80) if last_log.get("model") else None,
        "sent_at": last_log.get("sent_at") or last_log.get("created_at"),
        "logged_at": last_log.get("logged_at") or (runner_entry.get("reported_at") if runner_entry else None),
        "report": report,
        "response_text": (
            _scrub_text(last_log.get("response_text"), secrets, max_chars=4000)
            if last_log.get("response_text") else None
        ),
        "image_sha256": last_log.get("image_sha256"),
        "distance_cm": last_log.get("distance_cm"),
    }


API_ERROR_STATES = ("UNAVAILABLE", "RETRYING")
_REASON_CLEAN = re.compile(r"[^A-Za-z0-9_ .-]")
MAX_INTERVAL_BATCH_N = 1000
MAX_INTERVAL_MS = 60_000.0


def _clean_token(value: object, max_chars: int) -> str:
    return _REASON_CLEAN.sub("", str(value))[:max_chars]


def api_error_kind(reason: object) -> str:
    """Tipo legible del fallo de la API: timeout, HTTP <código>, red o respuesta inválida."""
    text = _clean_token(reason or "", 40)
    upper = text.upper()
    if upper == "TIMEOUT":
        return "timeout"
    if re.fullmatch(r"HTTP_\d{3}", upper):
        return "HTTP " + upper[5:]
    return {"NETWORK_ERROR": "red", "INVALID_RESPONSE": "respuesta inv\u00e1lida",
            "CLIENT_ERROR": "error del cliente"}.get(upper, text.lower() or "desconocido")


def api_error_line(reason: object, decision: object, category: object, confidence: object) -> str:
    """Una sola frase con el error de la API y la decisi\u00f3n local que se conserva (panel e informe)."""
    conf = f"{float(confidence):.2f}" if isinstance(confidence, (int, float)) \
        and not isinstance(confidence, bool) and confidence == confidence else "-"
    return (f"API: ERROR ({api_error_kind(reason)}) \u2014 decisi\u00f3n local conservada: "
            f"{_clean_token(decision or 'UNKNOWN', 20)}, clase {_clean_token(category or '-', 40) or '-'}, "
            f"confianza {conf}")


def _interval_number(value: object, maximum: float) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if 0.0 <= number <= maximum else None


def _valid_interval_batch(item: object) -> dict[str, Any] | None:
    if not isinstance(item, Mapping):
        return None
    n = item.get("n")
    lost = item.get("perdidas")
    if any(isinstance(v, bool) or not isinstance(v, int) for v in (n, lost)):
        return None
    if not 0 <= n <= MAX_INTERVAL_BATCH_N or not 0 <= lost <= MAX_INTERVAL_BATCH_N:
        return None
    values = {key: _interval_number(item.get(key), MAX_INTERVAL_MS)
              for key in ("media_ms", "p50_ms", "p95_ms", "max_ms")}
    nominal = _interval_number(item.get("nominal_ms"), 10_000.0)
    if nominal is None or any(v is None for v in values.values()):
        return None
    return {"n": n, "perdidas": lost, "nominal_ms": int(nominal), **values}


def summarize_panel_intervals(path: Path | str | None) -> dict[str, Any] | None:
    """Cifras del intervalo entre respuestas de estado recibidas en el navegador (H3-05).

    Agrega los lotes que envi\u00f3 el panel (``panel_intervalos.jsonl``): media ponderada por n, mediana de
    las p50, peor p95 y m\u00e1ximo de los lotes (los percentiles no se pueden fusionar con exactitud), y
    p\u00e9rdidas. Ignora l\u00edneas inv\u00e1lidas; None si no hay ning\u00fan lote v\u00e1lido.
    """
    batches = [b for b in (_valid_interval_batch(i) for i in _read_jsonl(Path(path) if path else None)) if b]
    if not batches:
        return None
    total_n = sum(b["n"] for b in batches)
    lost = sum(b["perdidas"] for b in batches)
    weighted = sum(b["media_ms"] * b["n"] for b in batches)
    p50s = sorted(b["p50_ms"] for b in batches if b["n"]) or [0.0]
    middle = len(p50s) // 2
    p50 = p50s[middle] if len(p50s) % 2 else (p50s[middle - 1] + p50s[middle]) / 2
    return {
        "lotes": len(batches), "n": total_n,
        "media_ms": round(weighted / total_n, 1) if total_n else 0.0,
        "p50_mediana_lotes_ms": round(p50, 1),
        "p95_max_lotes_ms": max(b["p95_ms"] for b in batches),
        "max_ms": max(b["max_ms"] for b in batches),
        "perdidas": lost,
        "tasa_perdida": round(lost / (total_n + lost), 4) if total_n + lost else 0.0,
        "nominal_ms": batches[-1]["nominal_ms"],
    }


def _clean_settings(raw: object, secrets: Sequence[str]) -> dict[str, Any]:
    """Ajustes resueltos del sello (escalares y un nivel de diccionarios); vacío si no hay."""
    if not isinstance(raw, Mapping) or not raw:
        return {}

    def scalar(value: object) -> Any:
        if value is None or isinstance(value, (bool, int, float)):
            return value
        return _scrub_text(value, secrets, max_chars=80)

    return {"ajustes": {str(k)[:40]: ({str(k2)[:40]: scalar(v2) for k2, v2 in v.items()}
                                      if isinstance(v, Mapping) else scalar(v))
                        for k, v in list(raw.items())[:40]}}


def _clean_stamp(stamp: object, secrets: Sequence[str]) -> dict[str, Any] | None:
    """Sello de ejecuci\u00f3n acotado y sin secretos (para resumen.json e informe)."""
    if not isinstance(stamp, Mapping):
        return None
    files = stamp.get("archivos_modificados")
    speed = stamp.get("velocidad")
    forced = stamp.get("api_fallo_forzado")
    return {
        "sha": _scrub_text(stamp.get("sha") or "desconocido", secrets, max_chars=64),
        "arbol": _scrub_text(stamp.get("arbol") or "DESCONOCIDO", secrets, max_chars=16),
        "archivos_modificados": [_scrub_text(f, secrets, max_chars=120)
                                 for f in (files if isinstance(files, (list, tuple)) else ())][:20],
        "archivos_total": int(stamp["archivos_total"]) if isinstance(stamp.get("archivos_total"), int) else 0,
        "config_sha256": _scrub_text(stamp.get("config_sha256") or "", secrets, max_chars=64),
        "velocidad": float(speed) if isinstance(speed, (int, float)) and not isinstance(speed, bool) else None,
        "api_fallo_forzado": _scrub_text(forced, secrets, max_chars=16) if forced else None,
        **_clean_settings(stamp.get("ajustes"), secrets),
    }


def _clean_events(events: object, secrets: Sequence[str]) -> list[dict[str, str]]:
    if not isinstance(events, (list, tuple)):
        return []
    return [{"t": _scrub_text(e.get("t") or "", secrets, max_chars=40),
             "event": _scrub_text(e.get("event") or "", secrets, max_chars=200)}
            for e in events if isinstance(e, Mapping)]


def _model_info(rounds: Sequence[Mapping[str, Any]], secrets: Sequence[str]) -> dict[str, Any] | None:
    """SHA-256, versión y umbral del modelo local (el de la primera ronda que lo tenga) o None."""
    def first(key: str) -> Any:
        return next((r.get(key) for r in rounds if r.get(key) not in (None, "")), None)

    sha, version, threshold = first("model_sha256"), first("model_version"), first("min_confidence")
    if sha is None and version is None and threshold is None:
        return None
    return {"sha256": _scrub_text(sha, secrets, max_chars=64) if sha else None,
            "version": _scrub_text(version, secrets, max_chars=64) if version else None,
            "umbral": float(threshold) if isinstance(threshold, (int, float)) and not isinstance(threshold, bool)
            else None}


def collect_mission(
    runner: Any,
    *,
    mission_id: str | None = None,
    outcome: str = "UNKNOWN",
    simulated: bool = False,
    started_at: datetime | str | None = None,
    ended_at: datetime | str | None = None,
    rounds_total: int | None = None,
    station_id: str = "BAHIA-1",
    api_log_path: Path | str | None = None,
    incidents_path: Path | str | None = None,
    telemetry_dir: Path | str | None = None,
    secrets: Sequence[str] = (),
    run_stamp: Mapping[str, Any] | None = None,
    panel_intervals_path: Path | str | None = None,
) -> dict[str, Any]:
    """Reúne todos los datos de la misión desde el runner y los registros en disco."""
    all_secrets = _env_secrets(secrets)
    snap: dict[str, Any] = {}
    if runner is not None and callable(getattr(runner, "snapshot", None)):
        try:
            snap = dict(runner.snapshot())
        except Exception:
            snap = {}
    mid = str(mission_id or snap.get("mission_id") or getattr(runner, "_mission_id", None)
              or datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S"))
    raw_rounds = list(runner.round_records()) if runner is not None and callable(getattr(runner, "round_records", None)) else []
    api_by_round = (
        dict(runner.api_reports_by_round())
        if runner is not None and callable(getattr(runner, "api_reports_by_round", None))
        else {}
    )
    api_log = _load_api_log_for_mission(Path(api_log_path) if api_log_path else None, mid)
    telemetry_by_round = _load_telemetry_summaries(Path(telemetry_dir) if telemetry_dir else None, mid)

    if isinstance(started_at, datetime):
        start_iso = started_at.isoformat()
    elif isinstance(started_at, str) and started_at:
        start_iso = started_at
    elif raw_rounds and raw_rounds[0].get("started_at"):
        start_iso = str(raw_rounds[0]["started_at"])
    else:
        start_iso = snap.get("recorded_at") or datetime.now(timezone.utc).isoformat()

    if isinstance(ended_at, datetime):
        end_iso = ended_at.isoformat()
    elif isinstance(ended_at, str) and ended_at:
        end_iso = ended_at
    elif raw_rounds and raw_rounds[-1].get("ended_at"):
        end_iso = str(raw_rounds[-1]["ended_at"])
    else:
        end_iso = snap.get("recorded_at") or datetime.now(timezone.utc).isoformat()

    total_rounds = (
        int(rounds_total)
        if isinstance(rounds_total, int) and not isinstance(rounds_total, bool)
        else int(snap.get("rondas") or getattr(getattr(runner, "_config", None), "rounds", 1) or 1)
    )
    default_station = _scrub_text(
        station_id or getattr(getattr(runner, "_hooks", None), "station_id", "BAHIA-1") or "BAHIA-1",
        all_secrets, max_chars=64,
    ) or "BAHIA-1"

    incident_ids: set[str] = set()
    photo_shas: set[str] = set()
    photo_names: set[str] = set()
    rounds_out: list[dict[str, Any]] = []
    photos_total = 0
    api_calls_total = 0
    api_calls_ok = 0
    api_calls_failed = 0
    api_calls_pending = 0  # pedidas pero sin respuesta al cerrar (no son fallos)

    for rec in raw_rounds:
        rnd = int(rec.get("round", len(rounds_out) + 1))
        st_id = _scrub_text(rec.get("station_id") or default_station, all_secrets, max_chars=64) or default_station
        if isinstance(rec.get("incident_id"), str) and rec["incident_id"]:
            incident_ids.add(rec["incident_id"])
        runner_api_list = api_by_round.get(rnd) or rec.get("api_reports") or ()
        runner_api_map = {
            int(item.get("photo_index", idx)): item
            for idx, item in enumerate(runner_api_list)
            if isinstance(item, Mapping)
        }
        votes_in = list(rec.get("votes") or ())
        photos_out: list[dict[str, Any]] = []
        for idx, vote in enumerate(votes_in):
            p_idx = int(vote.get("index", idx)) if isinstance(vote, Mapping) else idx
            raw_path = vote.get("path") if isinstance(vote, Mapping) else None
            p_name = photo_basename((vote.get("photo_name") if isinstance(vote, Mapping) else None) or raw_path)
            if p_name:
                photo_names.add(p_name)
            log_entries = api_log.get((rnd, p_idx), [])
            merged_api = _merge_photo_api(rnd, p_idx, runner_api_map.get(p_idx), log_entries, all_secrets)
            sha = (vote.get("sha256") if isinstance(vote, Mapping) else None) or merged_api.get("image_sha256")
            if not sha and raw_path:
                sha = _sha256_file(Path(str(raw_path)))
            if isinstance(sha, str) and sha:
                photo_shas.add(sha)
            if merged_api["state"] != "NOT_REQUESTED":
                api_calls_total += 1
                if merged_api["state"] == "AVAILABLE":
                    api_calls_ok += 1
                elif merged_api["state"] == "PENDING":
                    api_calls_pending += 1
                else:
                    api_calls_failed += 1
            ok_vote = bool(vote.get("ok")) if isinstance(vote, Mapping) else False
            photos_out.append({
                "index": p_idx,
                "path": str(raw_path) if raw_path else None,
                "photo_name": p_name or merged_api.get("photo_name") or f"foto_{p_idx + 1}.jpg",
                "ok": ok_vote,
                "decision": "OK" if ok_vote else "INCIDENCIA",
                "kind": vote.get("kind") if isinstance(vote, Mapping) else None,
                "category": _scrub_text(vote.get("category"), all_secrets, max_chars=64)
                if isinstance(vote, Mapping) and vote.get("category") else None,
                "confidence": vote.get("confidence") if isinstance(vote, Mapping) else None,
                "reason": _scrub_text(vote.get("reason"), all_secrets, max_chars=120)
                if isinstance(vote, Mapping) and vote.get("reason") else None,
                "photo_problem": _scrub_text(vote.get("photo_problem"), all_secrets, max_chars=120)
                if isinstance(vote, Mapping) and vote.get("photo_problem") else None,
                "latency_ms": vote.get("latency_ms") if isinstance(vote, Mapping) else None,
                "sha256": sha,
                "api": merged_api,
            })
        # Si hubo llamadas a la API sin voto (p. ej. solicitud única representativa en pruebas):
        existing_indices = {p["index"] for p in photos_out}
        extra_indices = sorted(
            (set(runner_api_map) | {idx for (r_num, idx) in api_log if r_num == rnd}) - existing_indices
        )
        for p_idx in extra_indices:
            merged_api = _merge_photo_api(rnd, p_idx, runner_api_map.get(p_idx), api_log.get((rnd, p_idx), []), all_secrets)
            if merged_api["state"] != "NOT_REQUESTED":
                api_calls_total += 1
                if merged_api["state"] == "AVAILABLE":
                    api_calls_ok += 1
                elif merged_api["state"] == "PENDING":
                    api_calls_pending += 1
                else:
                    api_calls_failed += 1
            photos_out.append({
                "index": p_idx,
                "path": None,
                "photo_name": merged_api.get("photo_name") or f"foto_{p_idx + 1}.jpg",
                "ok": rec.get("local_decision") == "OK",
                "decision": str(rec.get("local_decision") or "UNKNOWN"),
                "kind": None,
                "category": _scrub_text(rec.get("local_category"), all_secrets, max_chars=64)
                if rec.get("local_category") else None,
                "confidence": rec.get("local_confidence"),
                "reason": _scrub_text(rec.get("local_reason"), all_secrets, max_chars=120)
                if rec.get("local_reason") else None,
                "photo_problem": None,
                "latency_ms": rec.get("local_latency_ms"),
                "sha256": merged_api.get("image_sha256"),
                "api": merged_api,
            })

        photos_total += len(votes_in)
        failing = next((p["api"] for p in photos_out
                        if p["api"]["state"] in API_ERROR_STATES and p["api"].get("reason")), None)
        local_decision = str(rec.get("local_decision") or "UNKNOWN")
        rounds_out.append({
            "api_error": (api_error_line(failing["reason"], local_decision, rec.get("local_category"),
                                         rec.get("local_confidence")) if failing else None),
            "round": rnd,
            "station_id": st_id,
            "started_at": rec.get("started_at"),
            "ended_at": rec.get("ended_at"),
            "outcome": _scrub_text(rec.get("outcome") or outcome, all_secrets, max_chars=80),
            "final_state": rec.get("final_state"),
            "incident_ack_at": rec.get("incident_ack_at"),
            "local_decision": str(rec.get("local_decision") or "UNKNOWN"),
            "local_category": _scrub_text(rec.get("local_category"), all_secrets, max_chars=64)
            if rec.get("local_category") else None,
            "local_confidence": rec.get("local_confidence"),
            "local_latency_ms": rec.get("local_latency_ms"),
            "local_reason": _scrub_text(rec.get("local_reason"), all_secrets, max_chars=120)
            if rec.get("local_reason") else None,
            "incident_logged": rec.get("incident_logged"),
            "incident_id": rec.get("incident_id"),
            "model_sha256": rec.get("model_sha256"),
            "model_version": rec.get("model_version"),
            "min_confidence": rec.get("min_confidence"),
            "telemetry": telemetry_by_round.get(rnd),
            "photos": photos_out,
        })

    started_dt = _parse_iso(start_iso)
    ended_dt = _parse_iso(end_iso)
    incidents, incidents_problem = _load_mission_incidents(
        Path(incidents_path) if incidents_path else None,
        incident_ids=incident_ids,
        photo_shas=photo_shas,
        photo_names=photo_names,
        started_dt=started_dt,
        ended_dt=ended_dt,
        secrets=all_secrets,
    )
    if not incidents:
        for r_item in rounds_out:
            if r_item.get("incident_logged") or r_item.get("final_state") in ("INCIDENCIA_ABIERTA", "INCIDENCIA_REVISADA"):
                incidents.append({
                    "incident_id": _scrub_text(r_item.get("incident_id") or f"R{r_item['round']}", all_secrets, max_chars=80),
                    "created_at": r_item.get("ended_at") or end_iso,
                    "station_id": r_item["station_id"],
                    "category": r_item.get("local_category"),
                    "confidence": r_item.get("local_confidence"),
                    "reason": r_item.get("local_reason") or "INCIDENCIA",
                    "photo_name": r_item["photos"][0]["photo_name"] if r_item["photos"] else None,
                    "photo_sha256": r_item["photos"][0]["sha256"] if r_item["photos"] else None,
                    "photo_problem": None,
                    "status": "revisada" if r_item.get("final_state") == "INCIDENCIA_REVISADA" else "pendiente",
                    "note": None,
                })

    bays: list[dict[str, Any]] = []
    if rounds_out:
        for r_item in rounds_out:
            bays.append({
                "station_id": r_item["station_id"],
                "round": r_item["round"],
                "final_state": r_item["final_state"],
                "local_decision": r_item["local_decision"],
            })
    else:
        bays.append({
            "station_id": default_station,
            "round": 1,
            "final_state": None,
            "local_decision": "UNKNOWN",
        })

    rounds_completed = sum(1 for r_item in rounds_out if r_item.get("outcome") == "ROUTE_COMPLETED")
    is_sim = bool(simulated or snap.get("simulated") is True)
    summary: dict[str, Any] = {
        "mission_id": _scrub_text(mid, all_secrets, max_chars=64),
        "started_at": _scrub_text(start_iso, all_secrets, max_chars=64),
        "ended_at": _scrub_text(end_iso, all_secrets, max_chars=64),
        "outcome": _scrub_text(outcome, all_secrets, max_chars=80),
        "simulated": is_sim,
        "rounds_completed": rounds_completed,
        "rounds_total": total_rounds,
        "bays": bays,
        "photos_total": photos_total,
        "incidents_total": len(incidents),
        "api_calls_total": api_calls_total,
        "api_calls_ok": api_calls_ok,
        "api_calls_failed": api_calls_failed,
        "api_calls_pending": api_calls_pending,
        "has_report_html": True,
    }
    stamp = _clean_stamp(run_stamp, all_secrets)
    model = _model_info(rounds_out, all_secrets)
    if model is not None:
        summary["modelo"] = model
    intervals = summarize_panel_intervals(panel_intervals_path)
    if stamp is not None:
        summary["sello"] = stamp
    if intervals is not None:
        summary["intervalos_panel"] = intervals
    if incidents_problem:
        summary["registro_incidencias"] = incidents_problem
    events_fn = getattr(runner, "events_log", None)
    return {
        "events": _clean_events(events_fn() if callable(events_fn) else (), all_secrets),
        "summary": summary,
        "default_station": default_station,
        "rounds": rounds_out,
        "incidents": incidents,
        "secrets": list(all_secrets),
    }


def build_summary(data: Mapping[str, Any], *, has_report_html: bool = True) -> dict[str, Any]:
    """Construye el diccionario exacto de ``resumen.json`` sin rutas ni secretos."""
    secrets = _env_secrets(data.get("secrets") or ())
    raw = dict(data.get("summary") or data)
    bays_in = raw.get("bays") or ()
    clean_bays: list[dict[str, Any]] = []
    for bay in bays_in:
        if not isinstance(bay, Mapping):
            continue
        final_state = bay.get("final_state")
        clean_bays.append({
            "station_id": _scrub_text(bay.get("station_id") or "BAHIA-1", secrets, max_chars=64),
            "round": int(bay.get("round", 1)),
            "final_state": _scrub_text(final_state, secrets, max_chars=40) if final_state else None,
            "local_decision": _scrub_text(bay.get("local_decision") or "UNKNOWN", secrets, max_chars=32),
        })
    result = {
        "mission_id": _scrub_text(raw.get("mission_id") or "", secrets, max_chars=64),
        "started_at": _scrub_text(raw.get("started_at") or "", secrets, max_chars=64),
        "ended_at": _scrub_text(raw.get("ended_at") or "", secrets, max_chars=64),
        "outcome": _scrub_text(raw.get("outcome") or "UNKNOWN", secrets, max_chars=80),
        "simulated": bool(raw.get("simulated", False)),
        "rounds_completed": int(raw.get("rounds_completed", 0)),
        "rounds_total": int(raw.get("rounds_total", 1)),
        "bays": clean_bays,
        "photos_total": int(raw.get("photos_total", 0)),
        "incidents_total": int(raw.get("incidents_total", 0)),
        "api_calls_total": int(raw.get("api_calls_total", 0)),
        "api_calls_ok": int(raw.get("api_calls_ok", 0)),
        "api_calls_failed": int(raw.get("api_calls_failed", 0)),
        "api_calls_pending": int(raw.get("api_calls_pending", 0)),
        "has_report_html": bool(has_report_html),
    }
    stamp = _clean_stamp(raw.get("sello"), secrets)
    if stamp is not None:
        result["sello"] = stamp
    if isinstance(raw.get("modelo"), Mapping):
        result["modelo"] = dict(raw["modelo"])
    if isinstance(raw.get("intervalos_panel"), Mapping):
        result["intervalos_panel"] = dict(raw["intervalos_panel"])
    if raw.get("registro_incidencias"):
        result["registro_incidencias"] = _scrub_text(raw["registro_incidencias"], secrets, max_chars=160)
    return result


def _embed_photo(
    photo: Mapping[str, Any],
    *,
    used_bytes: int,
    max_photo_bytes: int,
    max_total_bytes: int,
) -> tuple[str | None, str | None, str | None, int]:
    """Devuelve ``(data_uri, sha256, placeholder_note, bytes_added)``."""
    raw_path = photo.get("path")
    known_sha = photo.get("sha256") if isinstance(photo.get("sha256"), str) else None
    if not raw_path:
        problem = photo.get("photo_problem") or "sin archivo de imagen"
        return None, known_sha, f"Imagen no disponible ({problem})", 0
    path = Path(str(raw_path))
    try:
        if not path.exists() or not path.is_file():
            return None, known_sha, "Archivo de imagen no encontrado", 0
        size = path.stat().st_size
    except OSError:
        return None, known_sha, "No se pudo acceder a la imagen", 0
    sha = known_sha or _sha256_file(path)
    if size > max_photo_bytes:
        return (
            None,
            sha,
            f"Imagen no incrustada: tamaño {size} bytes supera el tope por foto ({max_photo_bytes} bytes)",
            0,
        )
    if used_bytes + size > max_total_bytes:
        return (
            None,
            sha,
            f"Imagen no incrustada: superaría el tope total del informe ({max_total_bytes} bytes)",
            0,
        )
    check = validate_camera_image(path, max_bytes=max_photo_bytes)
    if not check.ok:
        return None, sha, f"Imagen no válida ({check.reason})", 0
    try:
        raw_bytes = path.read_bytes()
    except OSError:
        return None, sha, "Error al leer los bytes de la imagen", 0
    if len(raw_bytes) > max_photo_bytes or used_bytes + len(raw_bytes) > max_total_bytes:
        return None, sha, "Imagen omitida por límite de tamaño", 0
    sha = sha or _sha256_bytes(raw_bytes)
    encoded = base64.b64encode(raw_bytes).decode("ascii")
    return f"data:image/jpeg;base64,{encoded}", sha, None, len(raw_bytes)


def _bay_visual(final_state: str | None) -> tuple[str, str, str]:
    """Devuelve ``(fill_hex, stroke_hex, label_es)`` para el mapa SVG."""
    if final_state == "BAHIA_LIMPIA":
        return "#d9f5c9", "#2e9b57", "BAHÍA LIMPIA"
    if final_state == "INCIDENCIA_ABIERTA":
        return "#ffd0c2", "#d9352b", "INCIDENCIA ABIERTA"
    if final_state == "INCIDENCIA_REVISADA":
        return "#ffe9b0", "#e69a00", "INCIDENCIA REVISADA"
    return "#e4e4e0", "#6e6e77", "SIN DATOS"


def _render_svg_map(bays: Sequence[Mapping[str, Any]], default_station: str, secrets: Sequence[str]) -> str:
    # Agrupa por station_id conservando el orden de aparición; garantiza al menos BAHIA-1.
    ordered_ids: list[str] = []
    latest_by_station: dict[str, Mapping[str, Any]] = {}
    rounds_by_station: dict[str, list[int]] = {}
    for bay in bays:
        if not isinstance(bay, Mapping):
            continue
        st = _scrub_text(bay.get("station_id") or default_station, secrets, max_chars=64) or default_station
        if st not in ordered_ids:
            ordered_ids.append(st)
        latest_by_station[st] = bay
        rnd = bay.get("round")
        if isinstance(rnd, int) and not isinstance(rnd, bool):
            rounds_by_station.setdefault(st, []).append(rnd)
    if not ordered_ids:
        ordered_ids.append(default_station or "BAHIA-1")
    if "BAHIA-1" not in ordered_ids and default_station == "BAHIA-1":
        ordered_ids.insert(0, "BAHIA-1")

    step_x = 210
    start_x = 90
    first_bay_x = 270
    width = max(560, first_bay_x + (len(ordered_ids) - 1) * step_x + 150)
    height = 170
    line_end_x = first_bay_x + (len(ordered_ids) - 1) * step_x

    nodes: list[str] = [
        f'<svg viewBox="0 0 {width} {height}" width="100%" height="{height}" '
        'role="img" aria-label="Mapa esquemático del circuito de patrulla">',
        f'<line x1="{start_x}" y1="82" x2="{line_end_x}" y2="82" '
        'stroke="#4a4a52" stroke-width="5" stroke-dasharray="10 6"/>',
        f'<text x="{(start_x + first_bay_x) // 2}" y="66" text-anchor="middle" '
        'font-family="ui-monospace,Consolas,monospace" font-size="11" fill="#4a4a52">'
        'LÍNEA DE PATRULLA</text>',
        f'<g transform="translate({start_x},82)">'
        '<circle r="28" fill="#aeb9ff" stroke="#3c4884" stroke-width="2.5"/>'
        '<text y="4" text-anchor="middle" font-family="ui-monospace,Consolas,monospace" '
        'font-size="11" font-weight="700" fill="#14141a">SALIDA</text>'
        '</g>',
    ]
    for idx, st_id in enumerate(ordered_ids):
        bx = first_bay_x + idx * step_x
        bay_info = latest_by_station.get(st_id, {})
        final_state = bay_info.get("final_state") if isinstance(bay_info, Mapping) else None
        fill, stroke, state_label = _bay_visual(str(final_state) if final_state else None)
        rnds = rounds_by_station.get(st_id, [])
        rnd_badge = f"Ronda {', '.join(str(r) for r in rnds)}" if rnds else "Sin ronda"
        st_esc = _esc(st_id, secrets, max_chars=32)
        state_esc = _esc(state_label, secrets, max_chars=32)
        badge_esc = _esc(rnd_badge, secrets, max_chars=32)
        state_attr = _esc(final_state or "SIN_DATOS", secrets, max_chars=32)
        nodes.append(
            f'<g class="bahia-nodo" data-station="{st_esc}" data-state="{state_attr}" '
            f'transform="translate({bx - 75},34)">'
            f'<rect width="150" height="96" rx="16" fill="{fill}" stroke="{stroke}" stroke-width="3"/>'
            f'<text x="75" y="28" text-anchor="middle" font-family="ui-monospace,Consolas,monospace" '
            f'font-size="13" font-weight="700" fill="#14141a">{st_esc}</text>'
            f'<text x="75" y="52" text-anchor="middle" font-family="system-ui,sans-serif" '
            f'font-size="12" font-weight="700" fill="{stroke}">{state_esc}</text>'
            f'<rect x="35" y="64" width="80" height="20" rx="10" fill="#ffffff" stroke="{stroke}" stroke-width="1"/>'
            f'<text x="75" y="78" text-anchor="middle" font-family="ui-monospace,Consolas,monospace" '
            f'font-size="10" fill="#1b1b1f">{badge_esc}</text>'
            '</g>'
        )
    nodes.append("</svg>")
    return "\n".join(nodes)


def _render_photo_card(
    photo: Mapping[str, Any],
    *,
    secrets: Sequence[str],
    used_bytes: int,
    max_photo_bytes: int,
    max_total_bytes: int,
) -> tuple[str, int]:
    uri, sha, placeholder, added = _embed_photo(
        photo,
        used_bytes=used_bytes,
        max_photo_bytes=max_photo_bytes,
        max_total_bytes=max_total_bytes,
    )
    name_esc = _esc(photo.get("photo_name") or f"foto_{int(photo.get('index', 0)) + 1}.jpg", secrets, max_chars=120)
    sha_esc = _esc(sha or "no disponible", secrets, max_chars=70)
    if uri is not None:
        media_html = f'<img class="foto-img" src="{uri}" alt="Evidencia {name_esc}">'
    else:
        note_esc = _esc(placeholder or "Imagen no disponible", secrets, max_chars=240)
        media_html = (
            '<div class="foto-placeholder">'
            f'<div><strong>{note_esc}</strong></div>'
            f'<div class="peq">Archivo: {name_esc}</div>'
            f'<div class="peq mono">SHA-256: {sha_esc}</div>'
            "</div>"
        )

    ok_vote = bool(photo.get("ok"))
    decision_label = "OK" if ok_vote else "INCIDENCIA"
    decision_cls = "ok" if ok_vote else "mal"
    cat_esc = _esc(photo.get("category") or "-", secrets, max_chars=64)
    conf_val = photo.get("confidence")
    conf_str = f"{float(conf_val):.2f}" if isinstance(conf_val, (int, float)) else "-"
    lat_val = photo.get("latency_ms")
    lat_str = f"{float(lat_val):.0f} ms" if isinstance(lat_val, (int, float)) else "-"
    reason_raw = str(photo.get("reason") or "")
    reason_esc = _esc(reason_raw or "-", secrets, max_chars=120)
    dark_badge = (
        ' <span class="etiqueta mal-et">IMAGEN_OSCURA</span>'
        if reason_raw == "IMAGEN_OSCURA" or photo.get("photo_problem") == "IMAGEN_OSCURA"
        else ""
    )

    api = photo.get("api") if isinstance(photo.get("api"), Mapping) else {}
    api_state = str(api.get("state") or "NOT_REQUESTED")
    api_model = _esc(api.get("model") or "-", secrets, max_chars=80)
    api_provider = _esc(api.get("provider") or "-", secrets, max_chars=40)
    api_lat = api.get("latency_ms")
    api_lat_str = f"{float(api_lat):.0f} ms" if isinstance(api_lat, (int, float)) else "-"
    api_sent = _esc(api.get("sent_at") or api.get("logged_at") or "-", secrets, max_chars=64)
    api_reason = _esc(api.get("reason") or "-", secrets, max_chars=120)
    rep = api.get("report") if isinstance(api.get("report"), Mapping) else None

    if api_state == "AVAILABLE" and rep is not None:
        obs_esc = _esc(rep.get("observacion"), secrets, max_chars=600)
        riesgo_esc = _esc(rep.get("riesgo"), secrets, max_chars=64)
        rec_esc = _esc(rep.get("recomendacion"), secrets, max_chars=600)
        api_body = (
            f'<div class="peq"><strong>Estado API:</strong> <span class="etiqueta ok-et">AVAILABLE</span> '
            f'· Modelo: {api_model} ({api_provider}) · Latencia: {api_lat_str}</div>'
            f'<div class="peq"><strong>Enviado:</strong> {api_sent}</div>'
            f'<div class="peq"><strong>Observación:</strong> {obs_esc}</div>'
            f'<div class="peq"><strong>Riesgo:</strong> {riesgo_esc}</div>'
            f'<div class="peq"><strong>Recomendación:</strong> {rec_esc}</div>'
        )
    elif api_state == "NOT_REQUESTED":
        api_body = '<div class="peq"><strong>Informe API:</strong> NOT_REQUESTED (API externa desactivada)</div>'
    else:
        api_body = (
            f'<div class="peq"><strong>Estado API:</strong> <span class="etiqueta aviso-et">'
            f'{_esc(api_state, secrets, max_chars=32)}</span> '
            f'· Motivo: {api_reason} · Modelo: {api_model} · Latencia: {api_lat_str}</div>'
            f'<div class="peq"><strong>Enviado:</strong> {api_sent}</div>'
        )

    card = (
        f'<div class="foto-card {decision_cls}">'
        f'<div class="foto-cab"><span class="mono">Foto #{int(photo.get("index", 0)) + 1}: {name_esc}</span>'
        f'<span class="etiqueta {"ok-et" if ok_vote else "mal-et"}">{decision_label}</span></div>'
        f"{media_html}"
        f'<div class="peq"><strong>Voto local:</strong> {decision_label}{dark_badge} · '
        f"Categoría: {cat_esc} · Confianza: {conf_str} · Latencia: {lat_str} · Motivo: {reason_esc}</div>"
        f'<div class="peq mono">SHA-256: {sha_esc}</div>'
        f'<hr class="sep">'
        f"{api_body}"
        "</div>"
    )
    return card, added


API_UNAVAILABLE_LABEL = "API_NO_DISPONIBLE"
EOL = chr(10)


def _round_model_text(rnd: Mapping[str, Any], secrets: Sequence[str]) -> str:
    sha, version, threshold = rnd.get("model_sha256"), rnd.get("model_version"), rnd.get("min_confidence")
    if not (sha or version or threshold):
        return ""
    threshold_s = f"{float(threshold):.2f}" if isinstance(threshold, (int, float)) else "-"
    return (f'<div class="peq mono">Modelo: SHA-256 {_esc(sha or "-", secrets, max_chars=64)} '
            f'· versión {_esc(version or "-", secrets, max_chars=64)} · umbral {threshold_s}</div>')


def _render_stamp(stamp: Mapping[str, Any] | None, secrets: Sequence[str]) -> str:
    if not stamp:
        return ""
    modified = stamp.get("arbol") == "MODIFICADO"
    files = ", ".join(_esc(f, secrets, max_chars=120) for f in stamp.get("archivos_modificados") or ())
    warning = (
        '<div class="valor">CÓDIGO MODIFICADO respecto al commit: lo ejecutado no coincide con el '
        f'repositorio ({int(stamp.get("archivos_total") or 0)} archivos)</div>'
        f'<div class="peq mono">{files}</div>'
    ) if modified else ""
    forced = stamp.get("api_fallo_forzado")
    forced_html = (f'<div class="peq"><strong>ENSAYO:</strong> fallo de API forzado '
                   f'({_esc(forced, secrets, max_chars=16)}); no hubo llamadas reales a la API.</div>'
                   if forced else "")
    speed = stamp.get("velocidad")
    settings = stamp.get("ajustes")
    settings_html = (f'<div class="peq mono">Ajustes: {_esc(" ".join(f"{k}={v}" for k, v in settings.items()), secrets, max_chars=1500)}</div>'
                     if isinstance(settings, Mapping) and settings else "")
    return (
        f'<section class="caja {"mal" if modified else "ok"}" id="sello"><h2>Sello de ejecución</h2>{warning}'
        f'<div class="peq mono">Código (git): {_esc(stamp.get("sha"), secrets, max_chars=64)} · '
        f'Árbol: {_esc(stamp.get("arbol"), secrets, max_chars=16)}</div>'
        f'<div class="peq mono">Configuración SHA-256: {_esc(stamp.get("config_sha256"), secrets, max_chars=64)}</div>'
        f'<div class="peq">Velocidad efectiva: {_esc(speed, secrets, max_chars=16)}</div>{settings_html}{forced_html}</section>'
    )


def _render_model_line(model: Mapping[str, Any] | None, secrets: Sequence[str]) -> str:
    if not model:
        return ""
    threshold = model.get("umbral")
    threshold_s = f"{float(threshold):.2f}" if isinstance(threshold, (int, float)) else "-"
    return (f'<div class="mono peq">Modelo local: SHA-256 {_esc(model.get("sha256") or "-", secrets, max_chars=64)}'
            f' · versión {_esc(model.get("version") or "-", secrets, max_chars=64)}'
            f' · umbral {threshold_s}</div>')


def _render_intervals(summary: Mapping[str, Any] | None) -> str:
    if not summary:
        return ""
    lost = summary.get("perdidas", 0)
    return (
        '<section class="caja" id="intervalos"><h2>Intervalo de sondeo en el navegador</h2>'
        f'<div class="peq">Nominal: {summary.get("nominal_ms")} ms · respuestas medidas: {summary.get("n")} '
        f'en {summary.get("lotes")} lotes de 5 s</div>'
        f'<div class="peq">Media: {summary.get("media_ms")} ms · p50 (mediana de lotes): '
        f'{summary.get("p50_mediana_lotes_ms")} ms · p95 (peor lote): {summary.get("p95_max_lotes_ms")} ms '
        f'· máximo: {summary.get("max_ms")} ms</div>'
        f'<div class="peq">Pérdidas (sondeos sin respuesta): {lost} '
        f'({float(summary.get("tasa_perdida", 0.0)) * 100:.1f} %)</div></section>'
    )


def render_html(
    data: Mapping[str, Any],
    *,
    max_photo_bytes: int = MAX_PHOTO_EMBED_BYTES,
    max_total_bytes: int = MAX_TOTAL_EMBED_BYTES,
) -> str:
    """Genera el HTML autocontenido del informe final de la misión."""
    secrets = _env_secrets(data.get("secrets") or ())
    summary = build_summary(data)
    default_station = str(data.get("default_station") or "BAHIA-1")
    rounds = list(data.get("rounds") or ())
    incidents = list(data.get("incidents") or ())

    stamp_html = _render_stamp(summary.get("sello"), secrets)
    model_line = _render_model_line(summary.get("modelo"), secrets)
    intervals_html_block = _render_intervals(summary.get("intervalos_panel"))
    mid_esc = _esc(summary["mission_id"], secrets, max_chars=64)
    start_esc = _esc(summary["started_at"], secrets, max_chars=64)
    end_esc = _esc(summary["ended_at"], secrets, max_chars=64)
    outcome_esc = _esc(summary["outcome"], secrets, max_chars=80)
    is_sim = summary["simulated"]
    mode_badge = (
        '<span class="etiqueta aviso-et">SIMULACIÓN</span>'
        if is_sim
        else '<span class="etiqueta ok-et">REAL</span>'
    )
    header_cls = "f_ok" if summary["outcome"] == "ROUTE_COMPLETED" and summary["incidents_total"] == 0 else (
        "f_mal" if summary["incidents_total"] > 0 or str(summary["outcome"]).startswith("STOPPED:") else "f_aviso"
    )

    svg_map = _render_svg_map(summary["bays"], default_station, secrets)

    used_bytes = 0
    rounds_html_parts: list[str] = []
    if not rounds:
        rounds_html_parts.append(
            '<div class="caja aviso">'
            "<h2>Sin rondas completadas</h2>"
            f'<div class="peq">La misión finalizó con estado <strong>{outcome_esc}</strong> '
            "antes de inspeccionar la bahía (0 fotos capturadas).</div>"
            "</div>"
        )
    for rnd in rounds:
        if not isinstance(rnd, Mapping):
            continue
        r_num = int(rnd.get("round", 1))
        st_esc = _esc(rnd.get("station_id") or default_station, secrets, max_chars=64)
        r_outcome = _esc(rnd.get("outcome") or "-", secrets, max_chars=80)
        final_state = rnd.get("final_state")
        _, _, final_label = _bay_visual(str(final_state) if final_state else None)
        final_esc = _esc(final_state or "SIN_DATOS", secrets, max_chars=40)
        local_dec = _esc(rnd.get("local_decision") or "UNKNOWN", secrets, max_chars=32)
        local_cat = _esc(rnd.get("local_category") or "-", secrets, max_chars=64)
        local_conf = rnd.get("local_confidence")
        local_conf_str = f"{float(local_conf):.2f}" if isinstance(local_conf, (int, float)) else "-"
        local_reason = _esc(rnd.get("local_reason") or "-", secrets, max_chars=120)

        telem = rnd.get("telemetry") if isinstance(rnd.get("telemetry"), Mapping) else None
        if telem is not None:
            muestras = int(telem.get("muestras", 0))
            dur = telem.get("duracion_total_s")
            dur_str = f"{float(dur):.2f} s" if isinstance(dur, (int, float)) else "-"
            medio = telem.get("intervalo_medio_ms")
            medio_str = f"{float(medio):.0f} ms" if isinstance(medio, (int, float)) else "-"
            telem_line = f"Muestras: {muestras} · Duración registrada: {dur_str} · Intervalo medio: {medio_str}"
        else:
            telem_line = "Resumen de telemetría no disponible"

        photos = list(rnd.get("photos") or ())
        cards: list[str] = []
        for photo in photos:
            if not isinstance(photo, Mapping):
                continue
            card_html, added = _render_photo_card(
                photo,
                secrets=secrets,
                used_bytes=used_bytes,
                max_photo_bytes=max_photo_bytes,
                max_total_bytes=max_total_bytes,
            )
            used_bytes += added
            cards.append(card_html)
        photos_grid = (
            f'<div class="fotos-rejilla">{"".join(cards)}</div>'
            if cards
            else '<div class="peq">0 fotos capturadas en esta ronda.</div>'
        )
        api_err = rnd.get("api_error")
        api_err_html = (f'<div class="peq"><strong>{API_UNAVAILABLE_LABEL}: '
                        f'{_esc(api_err, secrets, max_chars=300)}</strong></div>' if api_err else "")
        round_model = _round_model_text(rnd, secrets)
        r_cls = "ok" if final_state == "BAHIA_LIMPIA" else ("mal" if final_state else "aviso")
        rounds_html_parts.append(
            f'<section class="caja {r_cls}">'
            f"<h2>Ronda {r_num} · Estación {st_esc}</h2>"
            f'<div class="valor">{_esc(final_label, secrets, max_chars=40)} '
            f'<span class="peq mono">({final_esc})</span></div>'
            f'<div class="peq"><strong>Resultado de ronda:</strong> {r_outcome} · '
            f"<strong>Decisión agregada local:</strong> {local_dec} (categoría: {local_cat}, "
            f"confianza: {local_conf_str}, motivo: {local_reason})</div>"
            f"{round_model}"
            f"{api_err_html}"
            f'<div class="peq"><strong>Telemetría:</strong> {_esc(telem_line, secrets, max_chars=200)}</div>'
            f"{photos_grid}"
            "</section>"
        )

    if incidents:
        rows: list[str] = []
        for inc in incidents:
            if not isinstance(inc, Mapping):
                continue
            conf = inc.get("confidence")
            conf_s = f"{float(conf):.2f}" if isinstance(conf, (int, float)) else "-"
            rows.append(
                "<tr>"
                f'<td class="mono">{_esc(inc.get("incident_id"), secrets, max_chars=80)}</td>'
                f'<td>{_esc(inc.get("created_at"), secrets, max_chars=40)}</td>'
                f'<td>{_esc(inc.get("station_id"), secrets, max_chars=40)}</td>'
                f'<td>{_esc(inc.get("category") or "-", secrets, max_chars=40)}</td>'
                f"<td>{conf_s}</td>"
                f'<td>{_esc(inc.get("reason"), secrets, max_chars=120)}</td>'
                f'<td class="mono">{_esc(inc.get("photo_name") or "-", secrets, max_chars=120)}</td>'
                f'<td>{_esc(inc.get("status") or "pendiente", secrets, max_chars=32)}</td>'
                "</tr>"
            )
        incidents_html = (
            '<table class="tabla-inc">'
            "<thead><tr><th>ID</th><th>Fecha</th><th>Bahía</th><th>Categoría</th>"
            "<th>Confianza</th><th>Motivo</th><th>Foto</th><th>Estado</th></tr></thead>"
            f'<tbody>{"".join(rows)}</tbody></table>'
        )
    else:
        incidents_html = '<div class="peq">Sin incidencias registradas en esta misión.</div>'
    registro_problema = summary.get("registro_incidencias")
    if registro_problema:
        aviso_registro = (f'<div class="peq"><span class="etiqueta aviso-et">AVISO</span> '
                          f'{_esc(registro_problema, secrets, max_chars=160)}: '
                          "puede haber incidencias que no salen aquí.</div>")
        if incidents:
            incidents_html = aviso_registro + incidents_html
        else:
            incidents_html = aviso_registro

    return f"""<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'none'; style-src 'unsafe-inline'; img-src 'self' data:; base-uri 'none'; form-action 'none'">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Informe de misión {mid_esc}</title>
<style>
*{{box-sizing:border-box}}
body{{margin:0;padding:16px;background:#f2f2f0;color:#1b1b1f;font-family:system-ui,-apple-system,"Segoe UI",Roboto,"Helvetica Neue",Arial,sans-serif;font-size:16px;line-height:1.4;max-width:1100px;margin-left:auto;margin-right:auto}}
h1{{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:12px;letter-spacing:.14em;text-transform:uppercase;font-weight:600;color:#4a4a52;margin:8px 4px}}
.mono{{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}}
.rejilla{{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:10px;margin:10px 0}}
.caja{{border-radius:18px;padding:14px 16px;margin:12px 0;background:#fff;box-shadow:0 1px 2px rgba(20,20,30,.05),0 6px 18px rgba(20,20,30,.06)}}
.rejilla .caja{{margin:0}}
.caja h2{{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:11px;letter-spacing:.14em;text-transform:uppercase;font-weight:600;margin:0 0 8px;color:#4a4a52}}
.valor{{font-size:22px;font-weight:700;word-break:break-word}}
.peq{{font-size:14px;color:#3d3d45;word-break:break-word;margin:4px 0}}
.ok{{box-shadow:inset 0 4px 0 #2e9b57,0 6px 18px rgba(20,20,30,.06)}}
.aviso{{box-shadow:inset 0 4px 0 #e69a00,0 6px 18px rgba(20,20,30,.06)}}
.mal{{background:#fff1ee;box-shadow:inset 0 4px 0 #d9352b,0 6px 18px rgba(20,20,30,.06)}}
#cab{{padding:20px;border-radius:22px;color:#14141a;background:linear-gradient(160deg,#aeb9ff 0%,#cdbdf2 100%);box-shadow:0 8px 24px rgba(20,20,30,.10)}}
#cab.f_ok{{background:linear-gradient(160deg,#8fdcae 0%,#bfe8a8 100%)}}
#cab.f_mal{{background:linear-gradient(160deg,#ff8f7e 0%,#ffb8a3 100%)}}
#cab.f_aviso{{background:linear-gradient(160deg,#ffb35c 0%,#ffd48a 100%)}}
.etiqueta{{display:inline-block;padding:2px 8px;border-radius:10px;font-family:ui-monospace,Consolas,monospace;font-size:11px;font-weight:700;letter-spacing:.06em;text-transform:uppercase}}
.ok-et{{background:#d9f5c9;color:#0a6b2d}}
.aviso-et{{background:#ffe9b0;color:#7a4b00}}
.mal-et{{background:#ffd0c2;color:#8a0018}}
.fotos-rejilla{{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:12px;margin-top:10px}}
.foto-card{{border:1px solid #d9d9d6;border-radius:14px;padding:12px;background:#fafaf8}}
.foto-cab{{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px;font-size:13px}}
.foto-img{{display:block;width:100%;max-height:240px;object-fit:contain;background:#14141a;border-radius:10px;margin-bottom:8px}}
.foto-placeholder{{padding:18px 12px;border:2px dashed #8a5a00;border-radius:10px;background:#fff8eb;color:#5c3d00;text-align:center;margin-bottom:8px}}
.sep{{border:0;border-top:1px solid #e2e2de;margin:8px 0}}
.tabla-inc{{width:100%;border-collapse:collapse;font-size:13px;margin-top:6px}}
.tabla-inc th,.tabla-inc td{{text-align:left;padding:6px 8px;border-bottom:1px solid #e2e2de}}
.tabla-inc th{{font-family:ui-monospace,Consolas,monospace;font-size:11px;text-transform:uppercase;color:#4a4a52}}
.aviso-seguridad{{font-weight:600;color:#3d3d45;text-align:center;padding:10px;border-top:2px solid #d9d9d6;margin-top:18px}}
@media print{{
  body{{background:#fff;padding:0;font-size:12pt;max-width:none}}
  .caja,.foto-card,#cab{{box-shadow:none;border:1px solid #bbb;break-inside:avoid}}
  .foto-img{{max-height:180px}}
}}
</style>
</head>
<body>
<h1>Informe final de misión · PiCar-X (H3)</h1>
<header id="cab" class="{header_cls}">
  <div class="mono peq">MISIÓN {mid_esc} · MODO {mode_badge}</div>
  <div class="valor">Resultado: {outcome_esc}</div>
  <div class="peq">Inicio: {start_esc} · Fin: {end_esc}</div>
  {model_line}
</header>
<div class="rejilla">
  <div class="caja"><h2>Rondas</h2><div class="valor">{summary["rounds_completed"]}/{summary["rounds_total"]}</div><div class="peq">Rondas completadas / previstas</div></div>
  <div class="caja"><h2>Fotos inspeccionadas</h2><div class="valor">{summary["photos_total"]}</div><div class="peq">Evidencias locales evaluadas</div></div>
  <div class="caja"><h2>Incidencias</h2><div class="valor">{summary["incidents_total"]}</div><div class="peq">Anotadas en la misión</div></div>
  <div class="caja"><h2>API externa</h2><div class="valor">{summary["api_calls_ok"]}/{summary["api_calls_total"]}</div><div class="peq">Fallidas: {summary["api_calls_failed"]} · Sin respuesta al cerrar: {summary["api_calls_pending"]}</div></div>
</div>
{stamp_html}
{intervals_html_block}
<section class="caja">
  <h2>Mapa esquemático del circuito de patrulla</h2>
  {svg_map}
</section>
{"".join(rounds_html_parts)}
<section class="caja">
  <h2>Registro de incidencias de la misión</h2>
  {incidents_html}
</section>
<footer class="aviso-seguridad">{html.escape(SAFETY_NOTICE)}</footer>
</body>
</html>
"""


def _atomic_write_text(path: Path, text: str, *, newline: str = "\n") -> None:
    """Escribe ``text`` en ``path`` mediante un temporal del mismo directorio y ``os.replace``."""
    tmp = path.with_name(path.name + ".tmp")
    try:
        tmp.write_text(text, encoding="utf-8", newline=newline)
        os.replace(tmp, path)
    except BaseException:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise


def write_report(
    data: Mapping[str, Any],
    reports_dir: Path | str = DEFAULT_REPORTS_DIR,
    *,
    max_photo_bytes: int = MAX_PHOTO_EMBED_BYTES,
    max_total_bytes: int = MAX_TOTAL_EMBED_BYTES,
    log: Callable[[str], None] = lambda message: None,
) -> ReportWriteResult:
    """Escribe ``informe.html`` y ``resumen.json`` en ``<reports_dir>/<mission_id>/``.

    Jamás lanza excepciones: cualquier fallo de formato o E/S se registra con ``log``
    y devuelve ``ReportWriteResult(ok=False, reason=...)``.
    """
    try:
        summary = build_summary(data, has_report_html=True)
        mission_id = summary.get("mission_id") or ""
        if not MISSION_ID_RE.fullmatch(mission_id):
            mission_id = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
            summary["mission_id"] = mission_id
        target_dir = Path(reports_dir) / mission_id
        target_dir.mkdir(parents=True, exist_ok=True)
        html_text = render_html(
            data,
            max_photo_bytes=max_photo_bytes,
            max_total_bytes=max_total_bytes,
        )
        html_path = target_dir / "informe.html"
        summary_path = target_dir / "resumen.json"
        # Escritura atómica (.tmp + os.replace): un corte de energía deja la versión anterior o la nueva, nunca a medias.
        events = data.get("events")
        if events:  # historial para tools/linea_tiempo.py (events[].t); junto a resumen.json
            _atomic_write_text(target_dir / "eventos.json",
                               json.dumps({"mission_id": mission_id, "events": list(events)},
                                          ensure_ascii=False, indent=2) + EOL, newline=EOL)
        _atomic_write_text(summary_path, json.dumps(summary, ensure_ascii=False, indent=2) + "\n", newline="\n")
        _atomic_write_text(html_path, html_text, newline="\n")
        return ReportWriteResult(
            ok=True,
            reason="OK",
            mission_id=mission_id,
            report_dir=target_dir,
            html_path=html_path,
            summary_path=summary_path,
        )
    except Exception as error:  # noqa: BLE001 - nunca debe alterar la salida de la misión
        reason = f"{type(error).__name__}: {str(error)[:120]}"
        try:
            log(f"aviso: no se pudo escribir el informe de la misión ({reason})")
        except Exception:
            pass
        return ReportWriteResult(ok=False, reason=reason)
