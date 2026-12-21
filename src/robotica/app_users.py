"""Tokens de acceso por usuario de la app de incidencias.

``datos/app_usuarios.json`` guarda, por usuario, el sha256 del token (nunca el token):

* sin caducidad (formato antiguo, sigue valiendo): ``{"R1": "<sha256>"}``
* con caducidad (``nuevo --dias N``): ``{"R1": {"hash": "<sha256>", "expires": "<ISO UTC>"}}``

El token se muestra una sola vez al crearlo. Los identificadores coinciden con los
responsables de ``zones`` (R1, R2...) y con ``OPERADOR``. No hay contraseñas de personas ni
datos personales; el archivo no se versiona (``datos/`` y ``app_usuarios*.json`` están en
.gitignore).

Rotación: ``nuevo --usuario R1`` sobre un usuario existente ROTA su token (el anterior deja de
valer al instante). Para revocar sin sustituir, ``borrar``. Con ``--dias`` el token caduca solo.

    python -m robotica.app_users nuevo --usuario R1 [--dias 30]
    python -m robotica.app_users lista
    python -m robotica.app_users borrar --usuario R1
"""

from __future__ import annotations

import argparse
import hashlib
import hmac
import json
import os
import re
import secrets
import sys
import tempfile
import threading
from datetime import datetime, timedelta, timezone
from pathlib import Path

DEFAULT_PATH = Path("datos/app_usuarios.json")
OPERATOR = "OPERADOR"
_USER_PATTERN = re.compile(r"[A-Za-z0-9_-]{1,32}")
MAX_TOKEN_CHARS = 256
TOKEN_BYTES = 24
MAX_DAYS = 3650

# usuario -> (hash, caducidad UTC o None)
_Entries = dict[str, tuple[str, datetime | None]]


def hash_token(token: str) -> str:
    return hashlib.sha256(token.encode("utf-8")).hexdigest()


def _parse_entry(value: object) -> tuple[str, datetime | None]:
    if isinstance(value, str):
        return value, None
    if isinstance(value, dict) and isinstance(value.get("hash"), str):
        expires = value.get("expires")
        if expires is None:
            return value["hash"], None
        moment = datetime.fromisoformat(expires) if isinstance(expires, str) else None
        if moment is not None and moment.tzinfo is not None:
            return value["hash"], moment
    raise ValueError("entrada inválida")


class AppUsers:
    """Almacén de hashes de token; seguro para varios hilos. Cachea el archivo por (mtime, tamaño)."""

    def __init__(self, path: str | Path = DEFAULT_PATH) -> None:
        self.path = Path(path)
        self._cache_lock = threading.Lock()
        self._cache: tuple[tuple, _Entries] | None = None

    def _stat_key(self) -> tuple | None:
        try:
            info = self.path.stat()
        except OSError:
            return None
        return (info.st_mtime_ns, info.st_size, info.st_ino)

    def _load(self) -> _Entries:
        """Usuario -> (hash, caducidad). Ausente = vacío; corrupto = ValueError sin contenido."""
        key = self._stat_key()
        if key is None:
            return {}
        with self._cache_lock:
            cached = self._cache
        if cached is not None and cached[0] == key:
            return cached[1]
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            raise ValueError("app_usuarios.json ilegible o corrupto") from None
        if not isinstance(data, dict) or not all(isinstance(k, str) for k in data):
            raise ValueError("app_usuarios.json tiene un formato inválido")
        try:
            entries = {user: _parse_entry(value) for user, value in data.items()}
        except (ValueError, TypeError):
            raise ValueError("app_usuarios.json tiene un formato inválido") from None
        with self._cache_lock:
            self._cache = (key, entries)
        return entries

    def _invalidate(self) -> None:
        with self._cache_lock:
            self._cache = None

    def _save(self, users: _Entries) -> None:
        data: dict[str, object] = {}
        for user, (digest, expires) in users.items():
            data[user] = digest if expires is None else {"hash": digest, "expires": expires.isoformat()}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=self.path.parent, prefix=".app_usuarios.")
        try:
            with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as handle:
                json.dump(data, handle, indent=2, sort_keys=True)
                handle.flush()
                os.fsync(handle.fileno())
            try:
                os.chmod(tmp, 0o600)
            except OSError:
                pass  # Windows u otro SO sin permisos POSIX
            os.replace(tmp, self.path)
        except BaseException:
            Path(tmp).unlink(missing_ok=True)
            raise
        finally:
            self._invalidate()

    def create(self, user: str, *, days: int | None = None, now: datetime | None = None) -> str:
        """Crea (o rota) el token de ``user`` y lo devuelve; es la única vez que existe en claro.

        ``days`` (1..3650, opcional): el token caduca pasados esos días. Sin ``days`` no caduca.
        """
        if not isinstance(user, str) or not _USER_PATTERN.fullmatch(user):
            raise ValueError("el usuario debe tener 1-32 letras, números, _ o -")
        expires = None
        if days is not None:
            if isinstance(days, bool) or not isinstance(days, int) or not 1 <= days <= MAX_DAYS:
                raise ValueError(f"los días deben ser un entero entre 1 y {MAX_DAYS}")
            expires = (now or datetime.now(timezone.utc)).astimezone(timezone.utc) + timedelta(days=days)
        token = secrets.token_urlsafe(TOKEN_BYTES)
        users = dict(self._load())
        users[user] = (hash_token(token), expires)
        self._save(users)
        return token

    def delete(self, user: str) -> bool:
        users = dict(self._load())
        if user not in users:
            return False
        del users[user]
        self._save(users)
        return True

    def list_users(self) -> tuple[str, ...]:
        return tuple(sorted(self._load()))

    def expiry_of(self, user: str) -> datetime | None:
        """Caducidad del token de ``user`` (None: no caduca o no existe)."""
        entry = self._load().get(user)
        return None if entry is None else entry[1]

    def resolve(self, token: object, *, now: datetime | None = None) -> str | None:
        """Usuario del token o None (también si ha caducado). Compara todos los hashes en tiempo constante."""
        if not isinstance(token, str) or not token or len(token) > MAX_TOKEN_CHARS:
            return None
        try:
            users = self._load()
        except ValueError:
            return None
        moment = now or datetime.now(timezone.utc)
        digest = hash_token(token)
        found: str | None = None
        for user, (stored, expires) in users.items():
            if hmac.compare_digest(digest, stored) and (expires is None or moment < expires):
                found = user
        return found


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m robotica.app_users",
                                     description="Gestiona los tokens de la app de incidencias.")
    parser.add_argument("--archivo", type=Path, default=DEFAULT_PATH)
    sub = parser.add_subparsers(dest="orden", required=True)
    nuevo = sub.add_parser(
        "nuevo", help="crea o ROTA el token de un usuario",
        description="Crea el token de un usuario y lo muestra una sola vez. Si el usuario ya existe, "
                    "ROTA su token: el anterior deja de valer al instante (rótalo si se pierde un móvil "
                    "o cada cierto tiempo). Usa --dias para que caduque solo.")
    nuevo.add_argument("--usuario", required=True)
    nuevo.add_argument("--dias", type=int, default=None,
                       help=f"caduca a los N días (1-{MAX_DAYS}); sin él, no caduca")
    sub.add_parser("borrar", help="revoca el token de un usuario").add_argument("--usuario", required=True)
    sub.add_parser("lista", help="muestra los usuarios y su caducidad")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    users = AppUsers(args.archivo)
    try:
        if args.orden == "lista":
            lines = []
            for name in users.list_users():
                expires = users.expiry_of(name)
                lines.append(name if expires is None else f"{name} (caduca {expires:%Y-%m-%d %H:%M} UTC)")
            print("\n".join(lines) or "(sin usuarios)")
        elif args.orden == "nuevo":
            token = users.create(args.usuario, days=args.dias)
            print(f"Token de {args.usuario} (guárdalo, no se vuelve a mostrar): {token}")
        elif not users.delete(args.usuario):
            print("ese usuario no existe", file=sys.stderr)
            return 1
        else:
            print(f"usuario {args.usuario} borrado")
    except (ValueError, OSError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
