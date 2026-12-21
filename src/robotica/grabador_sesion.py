"""Registro comprimido y acotado de ciclos de búsqueda, sin hardware."""
from __future__ import annotations

import gzip
import json
import logging
from dataclasses import asdict, is_dataclass
from pathlib import Path


_LOG = logging.getLogger(__name__)


def _plain(value: object) -> object:
    if is_dataclass(value):
        return _plain(asdict(value))
    if isinstance(value, dict):
        return {str(k): _plain(v) for k, v in value.items() if k != "thumbnail"}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    return value if isinstance(value, (str, int, float, bool, type(None))) else repr(value)[:120]


def to_plain(value: object) -> object:
    """Forma JSON (la misma que se graba) de un dataclass/dict, para comparar."""
    return _plain(value)


class SessionRecorder:
    def __init__(self, directory: Path, *, max_bytes: int = 2_000_000, rotations: int = 3) -> None:
        if max_bytes < 100 or rotations < 1:
            raise ValueError("límites de grabación inválidos")
        self._directory, self._limit, self._rotations = Path(directory), max_bytes, rotations
        self._disabled = False

    @property
    def disabled(self) -> bool:
        return self._disabled

    @property
    def path(self) -> Path:
        return self._directory / "ciclos.jsonl.gz"

    def record(self, inputs: object, command: object) -> None:
        """Graba un ciclo. Nunca lanza OSError: ante fallo de disco se desactiva."""
        if self._disabled:
            return
        try:
            self._write(inputs, command)
        except OSError as error:
            self._disabled = True
            _LOG.warning("grabación de sesión desactivada por error de disco: %s", error)

    def _write(self, inputs: object, command: object) -> None:
        self._directory.mkdir(parents=True, exist_ok=True)
        line = json.dumps({"inputs": _plain(inputs), "command": _plain(command)}, ensure_ascii=False) + "\n"
        if self.path.exists() and self.path.stat().st_size + len(line) > self._limit:
            self._rotate()
        with gzip.open(self.path, "at", encoding="utf-8") as handle:
            handle.write(line)

    def _rotate(self) -> None:
        for index in range(self._rotations - 1, 0, -1):
            source, target = self.path.with_suffix(f".jsonl.{index}.gz"), self.path.with_suffix(f".jsonl.{index + 1}.gz")
            if source.exists(): source.replace(target)
        self.path.replace(self.path.with_suffix(".jsonl.1.gz"))


def read_records(directory: Path) -> list[dict]:
    records: list[dict] = []
    for path in sorted(Path(directory).glob("ciclos.jsonl*.gz")):
        with gzip.open(path, "rt", encoding="utf-8") as handle:
            for line in handle:
                try:
                    record = json.loads(line)
                    if isinstance(record, dict): records.append(record)
                except json.JSONDecodeError: continue
    return records
