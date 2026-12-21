"""Órdenes del panel que no mueven nada (PAUSA, EXAMINAR, SORTEAR, SEGUIR) y su validación por estado.

El bucle de la misión consume ``bus.take_commands()`` en todos los estados donde tiene sentido:
esperando INICIO y tras la misión (``IDLE``), en marcha (``RUN``), parado por una espera dentro del
tramo (``HELD``) y en pausa (``PAUSED``). Cada orden se acepta o se rechaza con un evento del historial:
``PAUSED:<id>``, ``EXAM_STARTED:<origen>:<id>``, ``COMMAND_ACCEPTED:<tipo>:<id>`` o
``COMMAND_REJECTED:<id>:<motivo>``.

Motivos de rechazo: MUST_BE_STOPPED (EXAMINAR en marcha), NOT_RUNNING (PAUSA sin tramo en curso),
ALREADY_PAUSED, MISSION_NOT_FINISHED y MOTORS_NOT_CONFIRMED_STOPPED (TERMINAR), STALE (orden con más de 3 s), PAUSE_UNAVAILABLE_IN_PATROL, EXAM_IN_PROGRESS, NO_OBSTACLE_PROMPT, AVOID_DISABLED y los
NOT_RUNNING, AVOID_UNAVAILABLE_IN_PATROL y AVOID_NOT_IMPLEMENTED (sin política de maniobra).
VISTAS_FRENTE y VISTAS_VARIAS (modo de fotos del PRÓXIMO examen) se aceptan en cualquier contexto
(``COMMAND_ACCEPTED:VISTAS_<X>:<id>``) y se rechazan con VIEWS_UNAVAILABLE si no hay ``--examen-vistas``.

Misión continua (``MissionConfig.continuous``): además REINICIAR, MODO (LINEA/RAMPA/RECTO) y VELOCIDAD, con los
eventos ``RESTARTED``, ``MODE_CHANGED:<modo>``, ``SPEED_CHANGED:<v>``; TERMINAR vale en cualquier estado. Fuera de ese
modo se rechazan con CONTINUOUS_OFF. Las órdenes que cierran el tramo en marcha dejan en ``_leg_exit`` el motivo.

La PAUSA manual NO enclava el árbitro ni toca el supervisor: el tramo termina con motores a 0 y el
robot espera en ``_wait_pause_resume`` (ver mission_link_resume). Sin límite de pausas.
"""

from __future__ import annotations

from typing import Any

CTX_RUN = "RUN"
CTX_HELD = "HELD"
CTX_PAUSED = "PAUSED"
CTX_IDLE = "IDLE"
MAX_DEFERRED_COMMANDS = 16
LEG_PAUSE_PREFIX = "PAUSE:"  # resultado de un tramo que termina en pausa reanudable (PAUSE:<MOTIVO>)
FINISH_REQUEST = "FINISH:REQUESTED"
RESTART_REQUEST = "RESTART:REQUESTED"
MODE_PAUSE_MOTIVE = "CAMBIO_MODO"
COMMAND_MAX_AGE_S = 3.0  # una orden más vieja ya no refleja lo que el operador ve: se descarta


class CommandsMixin:
    """Requiere de MissionRunner: _bus, _config, _live, _event, _drive_budget_used, ExamMixin."""

    def _commands_init(self) -> None:
        self._deferred_commands: list[Any] = []
        self._ended = False  # reposo final: la misión ya terminó (solo queda salir)
        self._finish_requested = False  # TERMINAR aceptada: salida ordenada
        self._carried_drive_s = 0.0  # tiempo de marcha ya gastado antes de una pausa manual
        self._leg_exit: str | None = None  # misión continua: motivo por el que el tramo en curso debe cerrarse

    def _take_commands(self) -> list[Any]:
        take = getattr(self._bus, "take_commands", None)
        fresh = list(take()) if callable(take) else []
        pending, self._deferred_commands = self._deferred_commands + fresh, []
        now = self._monotonic()
        current = []
        for command in pending:
            if now - command.received_monotonic > COMMAND_MAX_AGE_S:
                self._reject_command(command, "STALE")  # p. ej. PAUSA pulsada durante la inspección
            else:
                current.append(command)
        return current

    def _reject_command(self, command: Any, reason: str) -> None:
        self._event(f"COMMAND_REJECTED:{command.intent_id}:{reason}")

    def _handle_commands(self, context: str) -> bool:
        """Procesa la cola. True si se aceptó una PAUSA o un SORTEAR (solo en RUN/HELD); el resto queda para después."""
        # Plazo del examen en todos los estados; solo en marcha (RUN/HELD) pide además parada al árbitro.
        self._exam_check_timeout(stop_mission=context in (CTX_RUN, CTX_HELD))
        commands = self._take_commands()
        for index, command in enumerate(commands):
            if self._dispatch_command(command, context):
                self._deferred_commands = commands[index + 1:][:MAX_DEFERRED_COMMANDS]
                return True
        return False

    def _dispatch_command(self, command: Any, context: str) -> bool:
        kind = command.kind
        if kind == "PAUSA":
            return self._command_pause(command, context)
        if kind == "EXAMINAR":
            reason = self._command_examine(command, context)
        elif kind == "SEGUIR":
            reason = self._command_follow(command.intent_id)
        elif kind in ("VISTAS_FRENTE", "VISTAS_VARIAS"):
            reason = self._command_views(kind, command.intent_id)  # válida en cualquier contexto
        elif kind == "TERMINAR":
            reason = self._command_finish(command.intent_id, context)
            if reason is None and self._leg_exit == FINISH_REQUEST:
                return True  # en marcha: el bucle cierra el tramo
        elif kind in ("REINICIAR", "MODO", "VELOCIDAD"):
            reason = self._command_continuous(command, context)
            if reason is None and self._leg_exit is not None and context in (CTX_RUN, CTX_HELD):
                return True
        elif kind == "SORTEAR":
            reason = self._command_avoid(command.intent_id, context)
            if reason is None:
                return True  # aceptada: el bucle de conducción cierra el tramo y abre el de maniobra
        else:
            reason = "INVALID_COMMAND"
        if reason is not None:
            self._reject_command(command, reason)
        return False

    def _command_pause(self, command: Any, context: str) -> bool:
        if context == CTX_PAUSED:
            self._reject_command(command, "ALREADY_PAUSED")
            return False
        if context == CTX_IDLE:
            self._reject_command(command, "NOT_RUNNING")
            return False
        if self._config.patrol is not None:
            self._reject_command(command, "PAUSE_UNAVAILABLE_IN_PATROL")
            return False
        # Los motores se paran al cerrar el tramo; drive_s no se consume durante la pausa.
        self._carried_drive_s = self._drive_budget_used()
        self._live.paused = True
        self._exam_reset_for_new_leg()
        self._event(f"PAUSED:{command.intent_id}")
        return True

    def _command_examine(self, command: Any, context: str) -> str | None:
        if context == CTX_RUN:
            return "MUST_BE_STOPPED"
        if not self._start_exam("MANUAL", command.intent_id):
            return "EXAM_IN_PROGRESS"
        return None

    def _command_finish(self, intent_id: str, context: str = CTX_IDLE) -> str | None:
        """TERMINAR: con la misión ya terminada (reposo final) o, en misión continua, en cualquier estado.

        Pide la salida ordenada sin enclavar parada. En marcha (continua) el tramo se cierra con motores a 0.
        """
        running = self._config.continuous and context in (CTX_RUN, CTX_HELD)
        if not self._ended and not self._config.continuous:
            return "MISSION_NOT_FINISHED"
        if not running and self._motors_not_confirmed_stopped():
            return "MOTORS_NOT_CONFIRMED_STOPPED"  # que el supervisor dispare; no se sale como si nada
        if running and not self._finish_requested:
            self._leg_exit = FINISH_REQUEST
        if not self._finish_requested:
            self._finish_requested = True
            latched = self._arbiter.latched
            if latched is not None:  # PARADA en reposo: el supervisor enclava stop.latch como en marcha
                self._safe_external_stop(latched.source.value, confirmada=True)
            self._event(f"COMMAND_ACCEPTED:TERMINAR:{intent_id}")
        return None

    def _command_continuous(self, command: Any, context: str) -> str | None:
        """REINICIAR, MODO y VELOCIDAD (solo misión continua); None si se aceptó."""
        if not self._config.continuous:
            return "CONTINUOUS_OFF"
        if command.kind == "REINICIAR":
            return self._command_restart(command.intent_id)
        if command.kind == "MODO":
            return self._command_mode(command, context)
        return self._command_speed(command)

    def _command_restart(self, intent_id: str) -> str | None:
        """REINICIAR: cierra la ronda y deja la misión esperando un INICIO nuevo (si se mueve, para antes)."""
        if not self._started_once:
            return "NOT_STARTED"
        self._leg_exit = RESTART_REQUEST
        self._event(f"COMMAND_ACCEPTED:REINICIAR:{intent_id}")
        return None

    def _command_mode(self, command: Any, context: str) -> str | None:
        """MODO: el modo nuevo manda desde el tramo siguiente; en marcha, el tramo se corta (pausa CAMBIO_MODO)."""
        mode = command.value
        if mode not in self._mode_factories:
            return "MODE_UNAVAILABLE"
        if mode == self._mode:
            self._event(f"COMMAND_ACCEPTED:MODO:{command.intent_id}")
            return None
        self._mode = mode
        self._event(f"MODE_CHANGED:{mode}")
        if context in (CTX_RUN, CTX_HELD):
            self._carried_drive_s = self._drive_budget_used()  # el tramo cortado no consume más presupuesto
            self._leg_exit = f"{LEG_PAUSE_PREFIX}{MODE_PAUSE_MOTIVE}"
        return None

    def _command_speed(self, command: Any) -> str | None:
        """VELOCIDAD en caliente: política activa (si sabe) y todas las siguientes."""
        applied = self._set_cruise_speed(command.value)
        if applied is None:
            return "INVALID_SPEED"
        self._event(f"SPEED_CHANGED:{applied:g}")
        return None

    def _drive_commands(self) -> bool:
        """En el bucle de conducción: True si hay que pasar a pausa manual."""
        previous = self._live.command
        held = previous is not None and previous.speed <= 0
        return self._handle_commands(CTX_HELD if held else CTX_RUN)

    def _idle_commands(self) -> None:
        self._handle_commands(CTX_IDLE)
