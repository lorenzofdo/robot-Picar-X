"""Comprobación de solo lectura antes de una sesión física."""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
from dataclasses import asdict, dataclass
from pathlib import Path

from robotica.zones import load_zones


@dataclass(frozen=True)
class Check:
    name: str
    status: str
    detail: str


def _exists(name: str, path: Path, remedy: str) -> Check:
    return Check(name, "OK" if path.is_file() else "FALLO", str(path) if path.is_file() else remedy)


# Misma carpeta que usa la búsqueda (--modelo-dir models/actual en SESION_ROBOT_H4.md).
DEFAULT_MODEL_DIR = Path("models/actual")


def collect(root: Path, *, disk_free: int | None = None,
            model_dir: Path = DEFAULT_MODEL_DIR) -> tuple[Check, ...]:
    """Comprueba archivos locales y zonas; no abre hardware ni secretos."""
    root = root.resolve(); free = disk_free if disk_free is not None else shutil.disk_usage(root).free
    models = model_dir if model_dir.is_absolute() else root / model_dir
    checks = [_exists("modelo", models / "model.tflite", f"falta {model_dir.as_posix()}/model.tflite"),
              _exists("etiquetas", models / "labels.txt", f"falta {model_dir.as_posix()}/labels.txt"),
              _exists("grises", root / "calibracion_grises.json", "calibra los grises"),
              _exists("velocidad", root / "datos/velocidad_robot.txt", "mide velocidad en banco")]
    try:
        load_zones(root / "config/zonas.json")
        checks.append(Check("zonas", "OK", "zonas locales válidas"))
    except ValueError:
        checks.append(Check("zonas", "AVISO", "usa ejemplo o crea config/zonas.json válida"))
    checks.append(Check("disco", "OK" if free >= 500 * 1024**2 else "FALLO", f"{free // 1024**2} MiB libres"))
    return tuple(checks)


def check_hora(returncode: int, salida: str) -> Check:
    """La Pi no tiene RTC: solo `NTPSynchronized=yes` da la hora por buena."""
    valor = salida.strip().split("=", 1)[-1].strip().lower()
    if returncode == 0 and valor == "yes":
        return Check("hora", "OK", "reloj sincronizado (NTP)")
    if returncode != 0:
        return Check("hora", "AVISO", f"no se pudo leer NTPSynchronized: {salida.strip()[:120]}")
    return Check("hora", "AVISO", "NTP NO sincronizado: la hora puede ser falsa (sudo date -s 'AAAA-MM-DD HH:MM:SS')")


def run_hora() -> Check:
    try:
        result = subprocess.run(["timedatectl", "show", "--property=NTPSynchronized"],
                                capture_output=True, text=True, timeout=5, check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        return Check("hora", "AVISO", f"no disponible: {type(error).__name__}")
    return check_hora(result.returncode, result.stdout or result.stderr)


def run_command(name: str, command: list[str]) -> Check:
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=5, check=False)
        return Check(name, "OK" if result.returncode == 0 else "AVISO", (result.stdout or result.stderr).strip()[:160])
    except (OSError, subprocess.TimeoutExpired) as error:
        return Check(name, "AVISO", f"no disponible: {type(error).__name__}")


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--raiz", type=Path, default=Path(".")); parser.add_argument("--salida", type=Path, required=True)
    parser.add_argument("--modelo-dir", type=Path, default=DEFAULT_MODEL_DIR,
                        help="carpeta con model.tflite y labels.txt (por defecto models/actual)")
    args = parser.parse_args(); checks = list(collect(args.raiz, model_dir=args.modelo_dir))
    checks += [run_hora(),
               run_command("audio", ["sh", "-c", "command -v espeak && command -v aplay"])]
    args.salida.parent.mkdir(parents=True, exist_ok=True); args.salida.write_text(json.dumps([asdict(c) for c in checks], ensure_ascii=False, indent=2), encoding="utf-8")
    for check in checks: print(f"{check.status}: {check.name} — {check.detail}")
    return 0 if not any(c.status == "FALLO" for c in checks) else 2


if __name__ == "__main__": raise SystemExit(main())
