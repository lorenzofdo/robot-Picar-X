"""Inventario local y de solo lectura de posibles arranques automáticos.

No inicia, detiene, habilita ni deshabilita servicios. Tampoco consulta la HAT,
GPIO, cámara ni actuadores. El informe enumera solo unas fuentes habituales y
no demuestra que no existan otras vías de arranque.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import subprocess
from typing import Callable


@dataclass(frozen=True)
class StartupCheck:
    key: str
    title: str
    command: tuple[str, ...]


@dataclass(frozen=True)
class CommandOutput:
    returncode: int
    stdout: str
    stderr: str


@dataclass(frozen=True)
class StartupAuditEntry:
    key: str
    title: str
    command: tuple[str, ...]
    status: str
    detail: str
    output: str


@dataclass(frozen=True)
class StartupAuditReport:
    entries: tuple[StartupAuditEntry, ...]


_home_autostart = str(Path.home() / ".config" / "autostart")

STARTUP_CHECKS = (
    StartupCheck("system_services", "Servicios de sistema habilitados", (
        "systemctl", "list-unit-files", "--state=enabled", "--no-pager",
    )),
    StartupCheck("user_services", "Servicios de usuario habilitados", (
        "systemctl", "--user", "list-unit-files", "--state=enabled", "--no-pager",
    )),
    StartupCheck("user_crontab", "Tareas cron del usuario actual", ("crontab", "-l")),
    StartupCheck("root_crontab", "Tareas cron de root sin pedir contraseña", (
        "sudo", "-n", "crontab", "-l",
    )),
    StartupCheck("system_cron", "Directorios cron del sistema", (
        "find", "/etc/cron.d", "/etc/cron.daily", "/etc/cron.hourly", "/etc/cron.monthly",
        "/etc/cron.weekly", "-maxdepth", "1", "-type", "f", "-print",
    )),
    StartupCheck("desktop_autostart", "Autoinicios de escritorio", (
        "find", "/etc/xdg/autostart", _home_autostart, "-maxdepth", "1", "-type", "f", "-print",
    )),
)

Runner = Callable[[tuple[str, ...]], CommandOutput]


def _run(command: tuple[str, ...]) -> CommandOutput:
    result = subprocess.run(
        command,
        capture_output=True,
        check=False,
        shell=False,
        text=True,
        timeout=15,
    )
    return CommandOutput(result.returncode, result.stdout, result.stderr)


def _entry(check: StartupCheck, runner: Runner) -> StartupAuditEntry:
    try:
        result = runner(check.command)
    except (OSError, UnicodeError, subprocess.TimeoutExpired) as error:
        return StartupAuditEntry(
            check.key, check.title, check.command, "UNKNOWN", type(error).__name__, "",
        )
    if not isinstance(result, CommandOutput):
        return StartupAuditEntry(check.key, check.title, check.command, "UNKNOWN", "RUNNER_INVALID", "")
    output = result.stdout.strip()
    error = result.stderr.strip()
    if result.returncode == 0:
        return StartupAuditEntry(check.key, check.title, check.command, "OBSERVED", "código 0", output)
    detail = f"código {result.returncode}"
    if error:
        detail = f"{detail}: {error}"
    return StartupAuditEntry(check.key, check.title, check.command, "UNAVAILABLE", detail, output)


def collect_startup_audit(runner: Runner = _run) -> StartupAuditReport:
    """Ejecuta la lista cerrada de consultas de solo lectura.

    Un fallo, falta de permiso o ausencia de un programa queda explícito por
    entrada y no aborta el resto del inventario.
    """
    return StartupAuditReport(tuple(_entry(check, runner) for check in STARTUP_CHECKS))


def render_report(report: StartupAuditReport) -> str:
    """Devuelve un informe legible para guardar localmente, no para publicar."""
    lines = [
        "Inventario de arranque potencial (solo lectura)",
        "No inicia, detiene ni modifica servicios, y no accede a la HAT ni a actuadores.",
        "No demuestra que no existan otras vías de arranque. No publicar esta salida: puede contener nombres locales.",
    ]
    for entry in report.entries:
        lines.extend((
            "",
            f"[{entry.status}] {entry.title}",
            f"Comando: {' '.join(entry.command)}",
            f"Resultado: {entry.detail}",
            entry.output if entry.output else "(sin salida)",
        ))
    return "\n".join(lines)


def main() -> int:
    print(render_report(collect_startup_audit()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
