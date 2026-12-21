"""Modo LINEA: seguir la línea con los grises sin perder la prioridad del obstáculo.

En cada ciclo, en este orden:

1. **Obstáculo** (``AutonomyPolicy`` en modo ``ESPERAR``): si pide parar, se para,
   sea cual sea la línea. Reanuda solo cuando la vía sigue libre el tiempo de
   confirmación; al reanudar se reinicia el seguimiento de línea para no arrastrar
   tiempos de la espera.
2. **Línea** (``LineFollowPolicy``): dirección según la posición de la línea y
   velocidad reducida en curva.
3. **Bahía**: si la línea indica ``STATION``, se para (estado ``STATION``) y la
   misión pasa a inspeccionar.

Si la línea se pierde más de lo permitido, el estado pasa a ``BLOCKED`` (la misión
enclava la parada; no busca girando). Una lectura de grises no válida para el robot
en ese ciclo. El tiempo sin ver la línea lo cuenta esta clase aparte, y solo se
reinicia cuando la línea se vuelve a ver de verdad: ni las lecturas inválidas ni las
esperas por obstáculo lo ponen a cero (la espera tampoco suma: al reanudar se descuenta), así que parpadeos del sensor fuera de la línea
no pueden alargar el avance a ciegas más allá de ``max_lost_s``. Es lógica pura: no lee sensores ni mueve motores.

Recuperación de línea (OPCIONAL, ``recover_line_s`` > 0; desactivada por defecto): al
agotarse ``max_lost_s`` sin ver la línea, en vez de bloquear avanza a velocidad mínima
girando hacia el último lado en que se vio la línea, como máximo ``recover_line_s``
(<= 3 s) y SOLO con ultrasonido válido y libre (más allá de ``avoid_cm``); si no, para
ese ciclo. El obstáculo sigue teniendo prioridad y el tiempo de espera cuenta. Si no la
recupera a tiempo (o no se sabe a qué lado giró) -> BLOQUEO enclavado como sin recuperación.
Al volver a verla, el seguimiento normal continúa (como mucho ``MAX_RECOVERIES`` veces
por recorrido).

Marcha atrás (OPCIONAL, ``reverse_search_s`` > 0; CLI ``--linea-marcha-atras``): al
bloquearse por pérdida de línea, en vez de enclavar busca con un K-turn conservador:
asentamiento → marcha atrás (dirección opuesta al último lado; Ackermann) → asentamiento
→ avance con confirmación. Con ``reverse_settle_s == 0`` (por defecto en el constructor,
compatible con las pruebas de marcha atrás simple) el asentamiento y el avance encadenado
se omiten: se comporta como la búsqueda marcha atrás corta original. Con
``reverse_settle_s > 0`` (0,15 s por defecto vía CLI) se activa el K-turn completo.
La bahía no se evalúa durante la recuperación (``station_allowed=False``) y ni la marcha
atrás ni el asentamiento suman a ``min_station_drive_s``.

El avance de búsqueda del K-turn gira ``SEARCH_STEER_FRACTION`` de max_steer (evita pasarse de la línea) y
el tiempo TOTAL de maniobra por recorrido no supera ``MAX_MANEUVER_S`` (después, BLOQUEO
``LINE_SEARCH_BUDGET_EXHAUSTED``). Las paradas dentro de la maniobra (grises inválidos, espera de ultrasonido)
usan el motivo ``LINE_RECOVERY_SETTLE`` para que el runner MANTENGA la dirección.

Modo «a pasos» (``step_move_s`` y ``step_check_s`` > 0): avanza ``step_move_s``, para ``step_check_s``
(``LINE_STEP_CHECK``, mantiene la dirección, no cuenta como tiempo sin línea) y solo avanza de nuevo si la
línea se ve; si no, actúa la búsqueda normal. ``set_cruise_speed`` cambia la velocidad en caliente.

Durante la recuperación la línea solo se da por recuperada tras ``RECOVERY_CONFIRM_S``
(0,2 s) CONTINUOS en seguimiento: una marca falsa de un ciclo no la termina ni reinicia
su tiempo. Además, el tiempo ACUMULADO sin línea real por recorrido (pérdidas + recuperaciones,
sin contar esperas por obstáculo) no puede superar ``blind_budget_s`` (4 s por defecto, solo
por constructor): al superarlo, BLOQUEO enclavado ``LINE_BLIND_BUDGET_EXHAUSTED``.

Velocidad adaptativa: además de la reducción en curva, al acercarse a un obstáculo la velocidad
baja de forma proporcional entre ``2*avoid_cm`` (velocidad de crucero) y ``avoid_cm`` (``MIN_SPEED``);
por debajo de ``avoid_cm`` se queda en ``MIN_SPEED`` hasta que la política de obstáculo pare en
``stop_cm``. Nunca supera la velocidad configurada. ``speed_reason`` dice por qué es la que es
(PARADO, CRUCERO, CURVA, OBSTACULO_CERCA, RECUPERACION) y ``classify_gray`` da la clase de cada gris.
"""

from __future__ import annotations

from dataclasses import replace

from robotica.autonomy import (
    MIN_SPEED, AutonomyConfig, AutonomyPolicy, DriveCommand, DriveMode, MotionState,
)
from robotica.grayscale_calibration import SURFACE_FLOOR, SURFACE_LINE, SURFACE_MARK
from robotica.line_follow import (
    ALL_LINE_REASON, DEFAULT_MAX_MARK_S, EARLY_STATION_REASON, GATE_BLIND_REASON, GATE_STUCK_REASON,
    GUIDE_NEAR_FRACTION, LineFollowPolicy, LineState,
)

GrayReadings = tuple[float | None, float | None, float | None]

LINE_MAX_SPEED = 1.0  # tope del modo línea (15-12-2026: el equipo pide 100 % para que gire en la pista)
MAX_RECOVER_LINE_S = 3.0
MAX_RECOVERIES = 3  # recuperaciones por recorrido: evita un bucle perder/recuperar sin fin
RECOVERY_CONFIRM_S = 0.2  # seguimiento continuo exigido para dar por recuperada la línea
MAX_BLIND_S = 4.0  # tope acumulado por recorrido de tiempo sin línea real (con recuperación activa)
MAX_REVERSE_S = 3.0  # tope de cada búsqueda marcha atrás
MAX_REVERSES = 5  # búsquedas marcha atrás por recorrido; después, bloqueo como siempre
DEFAULT_REVERSE_SETTLE_S = 0.0  # constructor: compatible con test_linea_marcha_atras
MAX_REVERSE_SETTLE_S = 0.5
# Fracción de max_steer del avance de búsqueda del K-turn: a tope se pasaba de la línea (sobregiro).
SEARCH_STEER_FRACTION = 0.85
# Tras seguir la línea este tiempo sin cortes, la pérdida está resuelta: los topes de búsqueda
# (MAX_REVERSES, MAX_MANEUVER_S) vuelven a cero. Son por pérdida, no por recorrido entero.
LINE_REGAINED_RESET_S = 1.5
MAX_MANEUVER_S = 30.0  # tiempo TOTAL acumulado de maniobra (K-turn) por recorrido; después, bloqueo
# Búsqueda a pulsos (con --linea-marcha-atras): mueve SEARCH_PULSE_MOVE_S, para SEARCH_PULSE_PAUSE_S
# leyendo los grises y vuelve a decidir. Más lenta pero no se pasa de la línea.
SEARCH_PULSE_MOVE_S = 0.45
SEARCH_PULSE_PAUSE_S = 0.3
SEARCH_REASONS = frozenset({"LINE_RECOVERING", "LINE_REVERSING"})
MAX_STEP_S = 2.0  # tope de step_move_s / step_check_s (modo «a pasos»)
# Bloqueos por línea perdida que, con la búsqueda marcha atrás activada, se cambian por esa búsqueda.
# Paradas breves de la maniobra (o del modo a pasos) en las que el runner MANTIENE la dirección en vez de
# centrarla. Contrato con MissionRunner._apply: solo estos motivos exactos.
HOLD_STEER_REASONS = frozenset({"LINE_RECOVERY_SETTLE", "LINE_FOUND_REVERSING", "LINE_STEP_CHECK"})
REVERSIBLE_REASONS = frozenset({"LINE_NOT_SEEN_TIMEOUT", "LINE_LOST_TIMEOUT", "LINE_LOST_CURVE_LOCK",
                                "LINE_RECOVERY_EXHAUSTED", "LINE_LOST", "LINE_LOST_HOLDING_STEER",
                                "LINE_LOST_SWEEP"})
SIDE_MIN_ERROR = 0.1  # |error| mínimo para recordar el lado en que se veía la línea
NEAR_OBSTACLE_SPAN = 2.0  # la reducción por obstáculo empieza a NEAR_OBSTACLE_SPAN * avoid_cm
# 17-dic: desactivada. A MIN_SPEED y en pasos el robot no se movía con algo lejos delante («no para pero
# no avanza»): ahora va a crucero hasta stop_cm, donde se para y el panel pregunta.
NEAR_OBSTACLE_SLOWDOWN = False
_PHASE_SETTLE_BACK = "SETTLE_BACK"
_PHASE_REVERSE = "REVERSE"
_PHASE_SETTLE_FWD = "SETTLE_FWD"
_PHASE_FORWARD = "FORWARD"
_GRAY_CLASS_NAMES = {SURFACE_LINE: "LINE", SURFACE_FLOOR: "FLOOR", SURFACE_MARK: "MARK"}


class LineDrivePolicy:
    def __init__(self, autonomy: AutonomyConfig, line: LineFollowPolicy, recover_line_s: float = 0.0,
                 blind_budget_s: float = MAX_BLIND_S, *, min_station_drive_s: float = 0.0,
                 reverse_search_s: float = 0.0,
                 reverse_settle_s: float = DEFAULT_REVERSE_SETTLE_S,
                 step_move_s: float = 0.0, step_check_s: float = 0.0, pulse_search: bool = True,
                 reverse_until_moved: bool = False, reverse_speed: float = MIN_SPEED,
                 alternate_search_side: bool = False, unlimited_search: bool = False) -> None:
        if not isinstance(autonomy, AutonomyConfig):
            raise ValueError("autonomy debe ser AutonomyConfig")
        if not isinstance(line, LineFollowPolicy):
            raise ValueError("line debe ser LineFollowPolicy")
        if (isinstance(min_station_drive_s, bool) or not isinstance(min_station_drive_s, (int, float))
                or not 0 <= min_station_drive_s <= 60):
            raise ValueError("min_station_drive_s debe estar en [0, 60]")
        if (isinstance(recover_line_s, bool) or not isinstance(recover_line_s, (int, float))
                or not 0.0 <= recover_line_s <= MAX_RECOVER_LINE_S):
            raise ValueError(f"recover_line_s debe estar en [0, {MAX_RECOVER_LINE_S:g}] (0 = desactivada)")
        if (isinstance(blind_budget_s, bool) or not isinstance(blind_budget_s, (int, float))
                or not 0.0 < blind_budget_s <= MAX_BLIND_S):
            raise ValueError(f"blind_budget_s debe estar en (0, {MAX_BLIND_S:g}]")
        if (isinstance(reverse_search_s, bool) or not isinstance(reverse_search_s, (int, float))
                or not 0.0 <= reverse_search_s <= MAX_REVERSE_S):
            raise ValueError(f"reverse_search_s debe estar en [0, {MAX_REVERSE_S:g}] (0 = desactivada)")
        if (isinstance(reverse_settle_s, bool) or not isinstance(reverse_settle_s, (int, float))
                or not 0.0 <= reverse_settle_s <= MAX_REVERSE_SETTLE_S):
            raise ValueError(f"reverse_settle_s debe estar en [0, {MAX_REVERSE_SETTLE_S:g}]")
        for name, value in (("step_move_s", step_move_s), ("step_check_s", step_check_s)):
            if (isinstance(value, bool) or not isinstance(value, (int, float)) or value != value
                    or not 0.0 <= value <= MAX_STEP_S):
                raise ValueError(f"{name} debe estar en [0, {MAX_STEP_S:g}] (0 = continuo)")
        # La espera ante obstáculo usa siempre ESPERAR: en la pista no se esquiva.
        # Tope del reto: nunca por encima de LINE_MAX_SPEED, pida lo que pida la configuración.
        autonomy = replace(autonomy, cruise_speed=min(autonomy.cruise_speed, LINE_MAX_SPEED),
                           avoid_speed=min(autonomy.avoid_speed, LINE_MAX_SPEED))
        self._obstacle = AutonomyPolicy(replace(autonomy, mode=DriveMode.ESPERAR, approach_to_stop=True))
        self._line = line
        self._cruise = autonomy.cruise_speed
        self._was_stopped = True
        self._blocked_reason: str | None = None
        # La bahía también queda enclavada: reanudar exige una política nueva.
        self._station_reason: str | None = None
        self._max_unseen_s = line.config.max_lost_s
        self._unseen_since_s: float | None = None
        self._recover_s = float(recover_line_s)
        self._avoid_cm = autonomy.avoid_cm
        self._recover_since_s: float | None = None
        self._recoveries = 0
        self._blind_budget_s = float(blind_budget_s)
        self._blind_total_s = 0.0
        self._last_now_s: float | None = None
        # Búsqueda marcha atrás / K-turn (CLI --linea-marcha-atras).
        if (isinstance(reverse_speed, bool) or not isinstance(reverse_speed, (int, float))
                or not MIN_SPEED <= reverse_speed <= LINE_MAX_SPEED):
            raise ValueError(f"reverse_speed debe estar en [{MIN_SPEED:g}, {LINE_MAX_SPEED:g}]")
        self._reverse_speed = float(reverse_speed)  # con la dirección a tope, a MIN_SPEED casi no se mueve
        self._reverse_until_moved = bool(reverse_until_moved)
        self._alternate_side = bool(alternate_search_side)
        # Sin topes de búsqueda (nº de ciclos, maniobra total, tiempo ciego): busca hasta encontrar la línea.
        self._unlimited = bool(unlimited_search)  # cada nuevo ciclo busca hacia el otro lado  # modo guía: ver _reverse_found_line
        self._pulse_search = bool(pulse_search)  # False (modo guía): marcha atrás continua leyendo cada tick
        self._reverse_s = float(reverse_search_s)
        self._reverse_settle_s = float(reverse_settle_s)
        self._kturn = self._reverse_s > 0 and self._reverse_settle_s > 0
        self._reverse_phase: str | None = None
        self._phase_since_s: float | None = None
        self._reverse_since_s: float | None = None  # True mientras hay maniobra marcha atrás/K-turn
        self._reverses = 0
        self._now_s: float | None = None
        self._follow_since_s: float | None = None  # inicio del seguimiento continuo durante la recuperación
        self._last_side = 0  # +1 línea vista a la derecha, -1 a la izquierda, 0 desconocido
        self._stopped_since_s: float | None = None  # inicio de la espera por obstáculo en curso
        self._min_station_drive_s = min_station_drive_s
        self._station_drive_s = 0.0
        self._drive_tick_s: float | None = None
        self._distance_cm: float | None = None
        self._moving_reason = "CRUCERO"
        # Tiempo total de maniobra por recorrido (M1).
        self._maneuver_total_s = 0.0
        self._maneuver_last_s: float | None = None
        self._steady_since_s: float | None = None  # inicio del seguimiento sin cortes (reinicia los topes)
        # Modo «a pasos»: avanza step_move_s y para step_check_s mirando la línea.
        self._step_move_s = float(step_move_s)
        self._step_check_s = float(step_check_s)
        self._step_mode = self._step_move_s > 0 and self._step_check_s > 0
        self._move_since_s: float | None = None
        self._check_since_s: float | None = None
        self._check_steer = 0.0
        self._pulse_since_s: float | None = None  # inicio del pulso de búsqueda en curso
        self.speed_reason = "PARADO"  # motivo de la velocidad del último ciclo (solo informa)

    @property
    def cruise_speed(self) -> float:
        return self._cruise

    def set_cruise_speed(self, speed: float) -> float:
        """Fija la velocidad de crucero en caliente, recortada a [MIN_SPEED, LINE_MAX_SPEED]; devuelve la aplicada.

        La maniobra de búsqueda sigue a MIN_SPEED sea cual sea.
        """
        if isinstance(speed, bool) or not isinstance(speed, (int, float)) or speed != speed or speed in (
                float("inf"), float("-inf")):
            raise ValueError("speed debe ser un número finito")
        self._cruise = min(LINE_MAX_SPEED, max(MIN_SPEED, float(speed)))
        return self._cruise

    def classify_gray(self, gray: GrayReadings | None) -> tuple[str, str, str] | None:
        """Clase de cada gris ("LINE", "FLOOR", "MARK" o "INVALID") con la calibración del seguimiento."""
        if gray is None or len(gray) != 3:
            return None
        try:
            channels = self._line._cal.channels  # noqa: SLF001 - misma clasificación que el seguimiento
            use_mark = self._line._uses_mark()  # noqa: SLF001
            result = []
            for channel, value in zip(channels, gray):
                if (isinstance(value, bool) or not isinstance(value, (int, float)) or value != value
                        or not 0.0 <= float(value) <= 4095.0):
                    result.append("INVALID")
                else:
                    result.append(_GRAY_CLASS_NAMES.get(channel.classify(float(value), use_mark), "INVALID"))
            return (result[0], result[1], result[2])
        except Exception:  # noqa: BLE001 - es solo informativo
            return None

    def leave_station(self, min_gap_s: float, clear_s: float = 0.3,
                      max_mark_s: float = DEFAULT_MAX_MARK_S) -> None:
        """Cierra la compuerta de estación de la línea para salir de la bahía.

        No-op si ya está en STATION o BLOCKED enclavado (reanudar exige política nueva).
        """
        if self._blocked_reason is not None or self._station_reason is not None:
            return
        self._line.leave_station(min_gap_s, clear_s, max_mark_s)

    def step(self, distance_cm: float | None, now_s: float, gray: GrayReadings | None = None) -> DriveCommand:
        if self._drive_tick_s is not None and isinstance(now_s, (int, float)) and now_s > self._drive_tick_s:
            self._station_drive_s += now_s - self._drive_tick_s
        self._distance_cm = distance_cm
        self._moving_reason = "CRUCERO"
        command = self._pulsed(self._step(distance_cm, now_s, gray), now_s)
        if command.speed <= 0:
            self.speed_reason = "PARADO"
        elif command.reason in ("LINE_RECOVERING", "LINE_REVERSING"):
            self.speed_reason = "RECUPERACION"
        else:
            self.speed_reason = self._moving_reason
        # Marcha atrás y asentamiento no suman al guardia de marca temprana.
        settling = command.reason == "LINE_RECOVERY_SETTLE"
        self._drive_tick_s = (now_s if (self._min_station_drive_s > 0 and command.speed > 0
                                        and not command.reverse and not settling) else None)
        return command

    def _pulsed(self, command: DriveCommand, now_s: float) -> DriveCommand:
        """Búsqueda a pulsos: mueve, para leyendo los grises (dirección mantenida) y repite."""
        if (not self._pulse_search or self._reverse_s <= 0 or command.speed <= 0
                or command.reason not in SEARCH_REASONS):
            self._pulse_since_s = None
            return command
        if self._pulse_since_s is None:
            self._pulse_since_s = now_s
        phase = (now_s - self._pulse_since_s) % (SEARCH_PULSE_MOVE_S + SEARCH_PULSE_PAUSE_S)
        if phase < SEARCH_PULSE_MOVE_S:
            return command
        return DriveCommand(0.0, command.steer_deg, MotionState.HOLD, "LINE_RECOVERY_SETTLE")

    def _step(self, distance_cm: float | None, now_s: float, gray: GrayReadings | None) -> DriveCommand:
        if self._blocked_reason is not None:
            return DriveCommand(0.0, 0.0, MotionState.BLOCKED, self._blocked_reason)
        if self._station_reason is not None:
            return DriveCommand(0.0, 0.0, MotionState.STATION, self._station_reason)
        self._now_s = now_s
        obstacle = self._obstacle.step(distance_cm, now_s)
        if obstacle.speed <= 0:
            self._was_stopped = True
            self._last_now_s = None  # parado por obstáculo: no cuenta como tiempo sin línea
            self._maneuver_last_s = None  # ni como tiempo de maniobra
            if self._stopped_since_s is None:
                self._stopped_since_s = now_s
            return DriveCommand(0.0, 0.0, obstacle.state, obstacle.reason)
        if self._reverse_since_s is not None:
            return self._kturn_step(gray, distance_cm, now_s)
        if self._was_stopped:
            self._line.reset()
            self._was_stopped = False
            self._shift_unseen_by_wait(now_s)
        if self._check_since_s is not None:
            held = self._step_check_hold(now_s)
            if held is not None:
                return held
        left, center, right = gray if gray is not None else (None, None, None)
        recovering = self._recover_since_s is not None
        if recovering:
            self._line.reset()  # sin enclavar: se decide aquí si se sigue buscando
        station_ok = (not recovering) and self._station_drive_s >= self._min_station_drive_s
        line = self._line.step(left, center, right, now_s, station_allowed=station_ok)
        if line.reason in (GATE_STUCK_REASON, ALL_LINE_REASON, EARLY_STATION_REASON):
            # Una marca prematura confirmada queda bloqueada igual que las otras condiciones de parada.
            return self._block(line.reason, line)
        if self._recover_s > 0 and self._blind_budget_exhausted(line, recovering, now_s) and not self._unlimited:
            return self._block("LINE_BLIND_BUDGET_EXHAUSTED", line)
        if recovering:
            return self._recovery_step(line, distance_cm, now_s)
        self._note_side(line)
        lost_for_good = line.state is LineState.LINE_LOST and line.speed_factor <= 0
        unseen_too_long = self._line_unseen_too_long(line, now_s)
        if unseen_too_long or lost_for_good:
            if self._can_recover(line, distance_cm):
                self._recover_since_s, self._unseen_since_s = now_s, None
                self._recoveries += 1
                self._line.reset()
                return self._recovery_command()
            return self._block("LINE_NOT_SEEN_TIMEOUT" if unseen_too_long else None, line)
        self._reset_search_budget_if_steady(line, now_s)
        return self._stepped(self._from_line(line), line, now_s)

    def _reset_search_budget_if_steady(self, line, now_s: float) -> None:
        """Línea seguida LINE_REGAINED_RESET_S sin cortes: la siguiente pérdida tiene todos los intentos."""
        if line.state is not LineState.FOLLOWING:
            self._steady_since_s = None
            return
        if self._steady_since_s is None:
            self._steady_since_s = now_s
        elif now_s - self._steady_since_s >= LINE_REGAINED_RESET_S and (self._reverses or self._maneuver_total_s):
            self._reverses = 0
            self._maneuver_total_s = 0.0
            self._maneuver_last_s = None

    def _step_check_hold(self, now_s: float) -> DriveCommand | None:
        """Parada de comprobación del modo «a pasos»: mantiene la dirección y no cuenta como tiempo sin línea."""
        if now_s - self._check_since_s < self._step_check_s:
            self._last_now_s = None
            return DriveCommand(0.0, self._check_steer, MotionState.HOLD, "LINE_STEP_CHECK")
        self._check_since_s = None
        # La lectura de la parada no arrastra estado, salvo el lado de la línea: si justo ahora no se ve,
        # se mantiene el giro (curva) en vez de ir recto, salirse y acabar en marcha atrás.
        self._line.resume_after_hold()
        return None

    def _stepped(self, command: DriveCommand, line, now_s: float) -> DriveCommand:
        if not self._step_mode or line.state is not LineState.FOLLOWING or command.speed <= 0:
            self._move_since_s = None
            return command
        if self._move_since_s is None:
            self._move_since_s = now_s
            return command
        if now_s - self._move_since_s < self._step_move_s:
            return command
        self._move_since_s, self._check_since_s, self._check_steer = None, now_s, command.steer_deg
        return DriveCommand(0.0, command.steer_deg, MotionState.HOLD, "LINE_STEP_CHECK")

    def _blind_budget_exhausted(self, line, recovering: bool, now_s: float) -> bool:
        previous, self._last_now_s = self._last_now_s, now_s
        if previous is not None and now_s > previous and (recovering or line.state is not LineState.FOLLOWING
                                                     or line.reason == GATE_BLIND_REASON):
            self._blind_total_s += now_s - previous
        return self._blind_total_s > self._blind_budget_s

    def _note_side(self, line) -> None:
        if line.state is LineState.FOLLOWING and line.error is not None and abs(line.error) >= SIDE_MIN_ERROR:
            self._last_side = 1 if line.error > 0 else -1

    def _block(self, reason: str | None, line) -> DriveCommand:
        final = reason or line.reason or "LINE_LOST"
        if (self._reverse_s > 0 and final in REVERSIBLE_REASONS and self._cycles_left()
                and self._now_s is not None):
            return self._start_reverse(self._now_s)
        self._blocked_reason = final
        return DriveCommand(0.0, 0.0, MotionState.BLOCKED, self._blocked_reason)

    def _steer_forward(self) -> float:
        return self._last_side * self._line.config.max_steer_deg

    def _steer_back(self) -> float:
        # Ackermann: al ir atrás el yaw se invierte → dirección opuesta al avance.
        return -self._last_side * self._line.config.max_steer_deg

    def _search_steer(self) -> float:
        # Avance de búsqueda: solo una fracción del giro máximo para no pasarse de la línea (M2).
        return self._steer_forward() * SEARCH_STEER_FRACTION

    def _start_reverse(self, now_s: float) -> DriveCommand:
        if self._alternate_side and self._reverses > 0 and self._reverse_phase is not None:
            self._last_side = -self._last_side if self._last_side else 1  # ciclo siguiente: el otro lado
        self._reverses += 1
        self._reverse_since_s = now_s
        self._phase_since_s = now_s
        self._maneuver_last_s = now_s
        self._recover_since_s = self._follow_since_s = self._unseen_since_s = None
        self._line.reset()
        if self._kturn:
            self._reverse_phase = _PHASE_SETTLE_BACK
            return self._settle_command(back=True)
        self._reverse_phase = _PHASE_REVERSE
        return self._reverse_command()

    def _clear_reverse(self) -> None:
        self._reverse_since_s = self._phase_since_s = self._follow_since_s = None
        self._reverse_phase = None
        self._maneuver_last_s = None

    def _enter_phase(self, phase: str, now_s: float) -> None:
        self._reverse_phase = phase
        self._phase_since_s = now_s
        self._follow_since_s = None

    def _reverse_command(self) -> DriveCommand:
        return DriveCommand(self._reverse_speed, self._steer_back(), MotionState.CRUISE, "LINE_REVERSING",
                            reverse=True)

    def _forward_search_command(self) -> DriveCommand:
        return DriveCommand(MIN_SPEED, self._search_steer(), MotionState.CRUISE, "LINE_RECOVERING")

    def _settle_command(self, *, back: bool) -> DriveCommand:
        steer = self._steer_back() if back else self._search_steer()
        return DriveCommand(0.0, steer, MotionState.HOLD, "LINE_RECOVERY_SETTLE")

    def _kturn_step(self, gray: GrayReadings | None, distance_cm: float | None,
                    now_s: float) -> DriveCommand:
        if self._maneuver_budget_exhausted(now_s):
            self._clear_reverse()
            self._blocked_reason = "LINE_SEARCH_BUDGET_EXHAUSTED"
            return DriveCommand(0.0, 0.0, MotionState.BLOCKED, self._blocked_reason)
        left, center, right = gray if gray is not None else (None, None, None)
        self._line.reset()
        line = self._line.step(left, center, right, now_s, station_allowed=False)
        phase = self._reverse_phase or _PHASE_REVERSE
        if phase == _PHASE_SETTLE_BACK:
            return self._settle_back_step(now_s)
        if phase == _PHASE_REVERSE:
            return self._reverse_phase_step(line, now_s)
        if phase == _PHASE_SETTLE_FWD:
            return self._settle_fwd_step(now_s)
        return self._forward_phase_step(line, distance_cm, now_s)

    def _cycles_left(self) -> bool:
        return self._unlimited or self._reverses < MAX_REVERSES

    def _maneuver_budget_exhausted(self, now_s: float) -> bool:
        previous, self._maneuver_last_s = self._maneuver_last_s, now_s
        if previous is not None and now_s > previous:
            self._maneuver_total_s += now_s - previous
        return not self._unlimited and self._maneuver_total_s > MAX_MANEUVER_S

    def _settle_back_step(self, now_s: float) -> DriveCommand:
        if self._phase_since_s is not None and now_s - self._phase_since_s >= self._reverse_settle_s:
            self._enter_phase(_PHASE_REVERSE, now_s)
            return self._reverse_command()
        return self._settle_command(back=True)

    def _reverse_found_line(self, line) -> bool:
        """Línea encontrada marcha atrás. Modo guía: solo cuenta si ya no está en el lateral por el que se perdió
        (central o el otro lado), como el outHandle de la guía: si no, retrocede apenas un par de cm."""
        if line.state is not LineState.FOLLOWING:
            return False
        if not self._reverse_until_moved or self._last_side == 0 or line.error is None:
            return True
        # El central ya ve la línea (error pequeño) o la línea pasó al otro lado: encontrada.
        return abs(line.error) <= GUIDE_NEAR_FRACTION or (line.error > 0) != (self._last_side > 0)

    def _reverse_phase_step(self, line, now_s: float) -> DriveCommand:
        if self._reverse_found_line(line):
            if not self._kturn:
                # Modo simple (settle=0): un ciclo parado y el seguimiento normal sigue.
                self._clear_reverse()
                self._unseen_since_s = None
                self._line.reset()
                return DriveCommand(0.0, 0.0, MotionState.HOLD, "LINE_FOUND_REVERSING")
            self._enter_phase(_PHASE_SETTLE_FWD, now_s)
            return self._settle_command(back=False)
        started = self._phase_since_s if self._phase_since_s is not None else self._reverse_since_s
        if started is not None and now_s - started > self._reverse_s:
            if not self._kturn:
                self._clear_reverse()
                self._blocked_reason = "LINE_REVERSE_EXHAUSTED"
                return DriveCommand(0.0, 0.0, MotionState.BLOCKED, self._blocked_reason)
            self._enter_phase(_PHASE_SETTLE_FWD, now_s)
            return self._settle_command(back=False)
        if line.state is LineState.SENSOR_INVALID:
            # B2: grises inválidos en marcha atrás: parada que MANTIENE la dirección (motivo de HOLD_STEER_REASONS).
            return self._settle_command(back=True)
        return self._reverse_command()

    def _settle_fwd_step(self, now_s: float) -> DriveCommand:
        if self._phase_since_s is not None and now_s - self._phase_since_s >= self._reverse_settle_s:
            self._enter_phase(_PHASE_FORWARD, now_s)
            return self._forward_search_command()
        return self._settle_command(back=False)

    def _forward_phase_step(self, line, distance_cm: float | None, now_s: float) -> DriveCommand:
        if line.state is LineState.FOLLOWING:
            if self._follow_since_s is None:
                self._follow_since_s = now_s
            if now_s - self._follow_since_s >= RECOVERY_CONFIRM_S:
                self._clear_reverse()
                self._unseen_since_s = None
                self._note_side(line)
                return self._from_line(line)
        else:
            self._follow_since_s = None
        started = self._phase_since_s if self._phase_since_s is not None else now_s
        if now_s - started > self._reverse_s:
            if self._cycles_left() and self._is_free(distance_cm):
                return self._start_reverse(now_s)
            self._clear_reverse()
            self._blocked_reason = "LINE_REVERSE_EXHAUSTED"
            return DriveCommand(0.0, 0.0, MotionState.BLOCKED, self._blocked_reason)
        if line.state not in (LineState.LINE_LOST, LineState.FOLLOWING):
            return self._settle_command(back=False)  # B2: mantiene la dirección
        if not self._is_free(distance_cm):
            return self._settle_command(back=False)  # B2: espera de ultrasonido sin centrar
        return self._forward_search_command()

    def _is_free(self, distance_cm: float | None) -> bool:
        return (isinstance(distance_cm, (int, float)) and not isinstance(distance_cm, bool)
                and distance_cm == distance_cm and distance_cm > self._avoid_cm)

    def _can_recover(self, line, distance_cm: float | None) -> bool:
        return (self._recover_s > 0 and line.state is LineState.LINE_LOST and self._last_side != 0
                and self._recoveries < MAX_RECOVERIES and self._is_free(distance_cm))

    def _recovery_command(self) -> DriveCommand:
        steer = self._last_side * self._line.config.max_steer_deg
        return DriveCommand(MIN_SPEED, steer, MotionState.CRUISE, "LINE_RECOVERING")

    def _recovery_step(self, line, distance_cm: float | None, now_s: float) -> DriveCommand:
        if line.state is LineState.STATION:
            self._recover_since_s = self._unseen_since_s = self._follow_since_s = None
            return self._from_line(line)
        if line.state is LineState.FOLLOWING:
            if self._follow_since_s is None:
                self._follow_since_s = now_s
            if now_s - self._follow_since_s >= RECOVERY_CONFIRM_S:
                self._recover_since_s = self._unseen_since_s = self._follow_since_s = None
                self._note_side(line)
                return self._from_line(line)
        else:
            self._follow_since_s = None
        if now_s - self._recover_since_s > self._recover_s:
            return self._block("LINE_RECOVERY_EXHAUSTED", line)
        if line.state not in (LineState.LINE_LOST, LineState.FOLLOWING):
            return DriveCommand(0.0, 0.0, MotionState.HOLD, line.reason or "GRAYSCALE_INVALID")
        if not self._is_free(distance_cm):
            return DriveCommand(0.0, 0.0, MotionState.HOLD, "RECOVERY_NEEDS_CLEAR_ULTRASOUND")
        return self._recovery_command()

    def _shift_unseen_by_wait(self, now_s: float) -> None:
        """Al reanudar, la espera por obstáculo no cuenta como tiempo sin ver la línea.

        Se desplaza el inicio del tiempo sin línea lo que duró la espera: conserva lo que
        ya se llevaba sin verla antes de parar (no se pone a cero), pero no se bloquea
        con LINE_NOT_SEEN_TIMEOUT nada más reanudar por haber esperado.
        """
        stopped, self._stopped_since_s = self._stopped_since_s, None
        if stopped is not None and self._unseen_since_s is not None and now_s > stopped:
            self._unseen_since_s += now_s - stopped

    def _line_unseen_too_long(self, line, now_s: float) -> bool:
        if line.state is LineState.FOLLOWING:
            self._unseen_since_s = None
            return False
        if self._unseen_since_s is None:
            self._unseen_since_s = now_s
        return now_s - self._unseen_since_s > self._max_unseen_s

    def _from_line(self, line) -> DriveCommand:
        if line.state is LineState.STATION:
            self._station_reason = line.reason or "STATION_REACHED"
            return DriveCommand(0.0, 0.0, MotionState.STATION, self._station_reason)
        if line.speed_factor <= 0:
            if line.state is LineState.LINE_LOST:
                return self._block(None, line)
            return DriveCommand(0.0, 0.0, MotionState.HOLD, line.reason or "GRAYSCALE_INVALID")
        # Por debajo de MIN_SPEED los motores no vencen la carga: no se baja de ahí.
        speed = min(max(MIN_SPEED, self._cruise * line.speed_factor), self._cruise)
        self._moving_reason = "CURVA" if speed < self._cruise - 1e-9 else "CRUCERO"
        near = self._near_obstacle_speed() if NEAR_OBSTACLE_SLOWDOWN else speed
        if near < speed - 1e-9:
            speed, self._moving_reason = near, "OBSTACULO_CERCA"
        return DriveCommand(speed, line.steer_deg, MotionState.CRUISE, line.reason)

    def _near_obstacle_speed(self) -> float:
        """Tope de velocidad por cercanía: crucero a 2*avoid_cm, MIN_SPEED a avoid_cm (lineal)."""
        distance = self._distance_cm
        if (isinstance(distance, bool) or not isinstance(distance, (int, float)) or distance != distance
                or self._cruise <= MIN_SPEED):
            return self._cruise
        span = (NEAR_OBSTACLE_SPAN - 1.0) * self._avoid_cm
        fraction = (float(distance) - self._avoid_cm) / span if span > 0 else 1.0
        fraction = min(1.0, max(0.0, fraction))
        return MIN_SPEED + (self._cruise - MIN_SPEED) * fraction
