"""Opciones, validación y montaje de la vigilancia del suelo para ``mission_cli``.

Con ``--vigilancia-camara off`` (por defecto) y ``--precipicio-grises off`` no se crea
nada: ni servo, ni cámara, ni hilo. El precipicio por grises es independiente de la
cámara (solo necesita el modo línea y su calibración).

Si el precipicio se pide y NO se puede activar (modo distinto de línea, calibración
ilegible, o sin un 20 % de margen entre el umbral y el mínimo medido de suelo, línea y
marca): con ``parar`` el programa no arranca (código 2, ``CLIFF_UNAVAILABLE:<motivo>``);
con ``avisar`` sigue, pero lo avisa en el log y el panel muestra «precipicio: NO DISPONIBLE».

Con la cámara real (no simulado) hace falta la verificación en banco de cada canal
(``--verificacion-camara``, por defecto ``registros/verificacion_servo_camara.json``): el eje
medido debe coincidir con el que se asigna (pan/tilt) y se aplican el signo y el rango medidos.
"""

from __future__ import annotations

import argparse
import re
from dataclasses import dataclass, field
from typing import Any, Callable

from robotica.camera_verification import DEFAULT_VERIFICATION_PATH, CameraVerificationError, load_camera_verification
from robotica.mission_floor import (CLIFF_MODES, DEFAULT_CLIFF_READINGS, DEFAULT_STARTUP_S, WATCH_MODES, FloorConfig,
                                    MotionGate, SpeedProbe, make_cliff_detector)

CAMERA_PIN = re.compile(r"P(?:[0-9]|1[01])")
STEERING_PIN = "P1"  # medido el 24 nov: P1 es la dirección; P0 y P2 mueven la cámara
MAX_PAN_SWEEP_DEG = 35.0
TILT_RANGE_DEG = (-35.0, 20.0)
DEFAULT_TILT_DEG = -30.0
DEFAULT_PAN_DEG = 0.0
DEFAULT_PAN_SWEEP_DEG = 30.0
DEFAULT_GRACE_S = 2.0
DEFAULT_RESIDUE_CONF = 0.75
DEFAULT_CONFIRMATIONS = 2
MAX_REASON_CHARS = 120
VIEWS_API_MODES = ("frente_y_sospechosa", "todas")
VIEWS_API_DEFAULT = "frente_y_sospechosa"
NO_PROTECTION_NOTE = "la cámara no protege ante bordes ni agua; solo los grises (precipicio) paran"


def _pin(text: str) -> str:
    value = text.strip().upper()
    if not CAMERA_PIN.fullmatch(value):
        raise argparse.ArgumentTypeError("debe ser un canal PWM P0..P11")
    return value


def add_floor_options(p: argparse.ArgumentParser, bounded: Callable[[float, float], Callable[[str], float]]) -> None:
    g = p.add_argument_group(
        "vigilancia del suelo con la cámara",
        "mientras el robot anda la cámara barre el suelo buscando residuos y peligros; "
        "off (por defecto) no crea nada")
    g.add_argument("--vigilancia-camara", choices=WATCH_MODES, default="off",
                   help="observar: solo registra; avisar: además avisa y va más despacio; "
                        "exigir: no se mueve hasta la primera observación fresca (--vigilancia-arranque-s) y, "
                        "si luego la vigilancia se pierde más de --vigilancia-gracia-s, PARA (FLOOR_WATCH_LOST). "
                        "OJO: " + NO_PROTECTION_NOTE)
    g.add_argument("--pan-pin", type=_pin, default=None, metavar="P0|P2",
                   help="canal del servo de giro de la cámara (medido con scripts/check_camera_servo.sh); "
                        "exige --camara-verificada; nunca P1 (dirección)")
    g.add_argument("--tilt-pin", type=_pin, default=None, metavar="P0|P2",
                   help="canal del servo de inclinación de la cámara; distinto de --pan-pin; exige --camara-verificada")
    g.add_argument("--camara-verificada", action="store_true",
                   help="declara que canales, signo y límites de los servos de la cámara se midieron en banco")
    g.add_argument("--verificacion-camara", default=DEFAULT_VERIFICATION_PATH, metavar="RUTA",
                   help="JSON de scripts/check_camera_servo.sh: con la cámara real exige la última verificación OK "
                        "de cada canal con su eje (pan/tilt) y aplica el signo y el rango medidos "
                        f"(por defecto {DEFAULT_VERIFICATION_PATH}; no se exige en simulado)")
    g.add_argument("--camara-suelo", action="store_true",
                   help="al empezar, con el robot parado y antes de armar, orienta la cámara al suelo (--pan-suelo, "
                        "--tilt-suelo) para la foto de la bahía, SIN activar la vigilancia por cámara; exige "
                        "--pan-pin, --tilt-pin y --camara-verificada")
    g.add_argument("--pan-suelo", type=bounded(-MAX_PAN_SWEEP_DEG, MAX_PAN_SWEEP_DEG), default=DEFAULT_PAN_DEG,
                   metavar="GRADOS", help=f"giro de la cámara con --camara-suelo (por defecto {DEFAULT_PAN_DEG:g}: al frente)")
    g.add_argument("--tilt-suelo", type=bounded(*TILT_RANGE_DEG), default=DEFAULT_TILT_DEG, metavar="GRADOS",
                   help=f"inclinación de la cámara hacia el suelo ({TILT_RANGE_DEG[0]:g} a {TILT_RANGE_DEG[1]:g}; "
                        f"por defecto {DEFAULT_TILT_DEG:g}); también con --camara-suelo")
    g.add_argument("--examen-vistas", action="store_true",
                   help="hace DISPONIBLE el examen con varias vistas (frente, izquierda, derecha, arriba, abajo; solo se "
                        "mueven los servos de la cámara, con el robot parado; el panel elige Frente/Varias, por defecto "
                        "Frente); exige --camara-suelo y --vigilancia-camara off")
    g.add_argument("--vistas-api", choices=VIEWS_API_MODES, default=VIEWS_API_DEFAULT,
                   help="qué vistas se envían a la API: frente_y_sospechosa (la de frente y la más sospechosa, máx. 2; "
                        "por defecto) o todas")
    g.add_argument("--barrido-pan", type=bounded(0, MAX_PAN_SWEEP_DEG), default=DEFAULT_PAN_SWEEP_DEG,
                   metavar="GRADOS", help="amplitud del barrido lateral (0 = fija al frente; por defecto 30)")
    g.add_argument("--umbral-residuo-ruta", type=bounded(0.5, 0.99), default=DEFAULT_RESIDUE_CONF, metavar="CONF",
                   help="confianza mínima para dar un residuo en la ruta por visto (por defecto 0,75)")
    g.add_argument("--confirmaciones-residuo", type=int, choices=range(1, 6), default=DEFAULT_CONFIRMATIONS,
                   metavar="1-5", help="observaciones seguidas que confirman un residuo en la ruta (por defecto 2)")
    g.add_argument("--precipicio-grises", choices=CLIFF_MODES, default="off",
                   help="hueco/borde por los tres sensores de grises (solo --modo linea con calibración válida y "
                        "un 20 %% de margen): avisar: evento y velocidad reducida; parar: PARA (CLIFF_DETECTED) y "
                        "el programa no arranca (código 2, CLIFF_UNAVAILABLE) si no se puede activar. "
                        "Es la ÚNICA protección ante huecos: " + NO_PROTECTION_NOTE)
    g.add_argument("--precipicio-lecturas", type=int, choices=(1, 2), default=DEFAULT_CLIFF_READINGS,
                   help="lecturas seguidas con los tres sensores sin suelo para dar el precipicio por confirmado "
                        "(1: reacciona antes, más falsos positivos; 2: por defecto)")
    g.add_argument("--vigilancia-arranque-s", type=bounded(1, 30), default=DEFAULT_STARTUP_S, metavar="S",
                   help="exigir: tiempo máximo parado esperando la primera observación de la cámara antes de "
                        f"enclavar FLOOR_WATCH_LOST (por defecto {DEFAULT_STARTUP_S:g})")
    g.add_argument("--vigilancia-gracia-s", type=bounded(0.5, 10), default=DEFAULT_GRACE_S, metavar="S",
                   help="margen de arranque y tiempo sin vigilancia sana tolerado antes de actuar (por defecto 2)")


def add_floor_sim_options(g: Any, bounded: Callable[[float, float], Callable[[str], float]]) -> None:
    g.add_argument("--sim-hueco-cm", type=bounded(0, 1000), action="append", default=None, metavar="CM",
                   help="hueco simulado (15 cm de largo) a esta distancia recorrida; repetible")
    g.add_argument("--sim-residuo-ruta-cm", type=bounded(0, 1000), action="append", default=None, metavar="CM",
                   help="residuo simulado en la ruta, visible por la cámara del suelo cerca de esta distancia; repetible")
    g.add_argument("--sim-fallo-camara-s", type=bounded(0, 600), default=None, metavar="S",
                   help="la cámara del suelo simulada deja de dar imagen S s después de la primera captura")


def check_views(args: argparse.Namespace) -> str | None:
    """``--examen-vistas`` usa el servo de ``--camara-suelo``: no puede convivir con la vigilancia por cámara."""
    if not getattr(args, "examen_vistas", False):
        return None
    if getattr(args, "vigilancia_camara", "off") != "off":
        return "VIEWS_REQUIRE_FLOOR_WATCH_OFF"
    if not getattr(args, "camara_suelo", False):
        return "VIEWS_REQUIRE_CAMERA_AIM"
    return None


def check_floor(args: argparse.Namespace) -> str | None:
    """Motivo (código) si las opciones de vigilancia no son válidas; None si lo son."""
    problem = check_views(args)
    if problem:
        return problem
    pins = [pin for pin in (args.pan_pin, args.tilt_pin) if pin is not None]
    mode = args.vigilancia_camara
    aim = bool(getattr(args, "camara_suelo", False))
    if pins and mode == "off" and not aim:
        return "CAMERA_PINS_REQUIRE_FLOOR_WATCH"
    if aim and len(pins) != 2:
        return "CAMERA_FLOOR_REQUIRES_PAN_AND_TILT_PINS"
    if pins and not args.camara_verificada:
        return "CAMERA_PINS_REQUIRE_CAMERA_VERIFIED"
    steering = {STEERING_PIN, str(args.servo_direccion).upper()}
    if any(pin in steering for pin in pins):
        return "CAMERA_PIN_IS_STEERING"
    if len(pins) == 2 and args.pan_pin == args.tilt_pin:
        return "CAMERA_PINS_MUST_DIFFER"
    if aim and mode == "off" and not args.simulado:
        try:
            load_camera_verification(args.verificacion_camara, args.pan_pin, args.tilt_pin)
        except CameraVerificationError as error:
            return error.code
    if mode != "off" and not args.simulado:
        if len(pins) != 2:
            return "FLOOR_WATCH_REQUIRES_PAN_AND_TILT_PINS"
        if args.modelo_dir is None:
            return "FLOOR_WATCH_REQUIRES_LOCAL_MODEL"
        try:
            load_camera_verification(args.verificacion_camara, args.pan_pin, args.tilt_pin)
        except CameraVerificationError as error:
            return error.code
    if mode != "off":
        try:
            scan_pattern(args)
            FloorConfig(mode=mode, grace_s=args.vigilancia_gracia_s, min_conf=args.umbral_residuo_ruta,
                        confirmations=args.confirmaciones_residuo, startup_s=args.vigilancia_arranque_s)
        except ValueError:
            return "FLOOR_WATCH_CONFIG_INVALID"
    if args.precipicio_grises == "parar":
        detector, text = _cliff_detector(args)
        if detector is None:
            return f"CLIFF_UNAVAILABLE:{text}"
    return None


def scan_pattern(args: argparse.Namespace) -> Any:
    from robotica.floor_scan import ScanConfig, ScanPattern

    sweep = float(args.barrido_pan)
    return ScanPattern(ScanConfig(tilt_deg=float(args.tilt_suelo), pan_positions=(-sweep, 0.0, sweep, 0.0)))


@dataclass(frozen=True)
class FloorSetup:
    watch: Any
    cliff: Any
    config: FloorConfig | None
    probe: SpeedProbe
    gate: MotionGate = field(default_factory=MotionGate)


def build_floor(args: argparse.Namespace, sim_world: Any, log: Callable[[str], None]) -> FloorSetup:
    """Piezas de la vigilancia según las opciones; con todo en off no se crea nada."""
    probe, gate = SpeedProbe(), MotionGate()
    cliff = _build_cliff(args, log) if args.precipicio_grises != "off" else None
    watch = _build_watch(args, sim_world, probe, gate, log) if args.vigilancia_camara != "off" else None
    if watch is None and args.precipicio_grises == "off":
        return FloorSetup(None, None, None, probe, gate)
    config = FloorConfig(
        mode=args.vigilancia_camara if watch is not None else "off",
        cliff_mode=args.precipicio_grises,  # pedido y no disponible: el runner lo muestra o no arranca
        grace_s=args.vigilancia_gracia_s, min_conf=args.umbral_residuo_ruta,
        confirmations=args.confirmaciones_residuo, startup_s=args.vigilancia_arranque_s)
    return FloorSetup(watch, cliff, config, probe, gate)


def _cliff_detector(args: argparse.Namespace) -> tuple[Any, str]:
    """(detector, mensaje de arranque) si el precipicio por grises se puede activar; (None, motivo) si no."""
    if args.modo != "linea":
        return None, "solo funciona con --modo linea (necesita la calibración de grises)"
    from robotica.grayscale_calibration import load_calibration

    try:
        calibration = load_calibration(args.calibracion_grises)
    except Exception as error:  # noqa: BLE001 - se informa el tipo, no el contenido
        return None, f"calibración ilegible ({type(error).__name__})"
    detector, message = make_cliff_detector(calibration, args.precipicio_lecturas)
    if detector is None:
        return None, " ".join(f"la calibración no separa suelo, línea y hueco ({message})".split())[:MAX_REASON_CHARS]
    return detector, message


def _build_cliff(args: argparse.Namespace, log: Callable[[str], None]) -> Any:
    detector, text = _cliff_detector(args)
    if detector is None:
        log(f"AVISO: --precipicio-grises {args.precipicio_grises}: precipicio NO DISPONIBLE: {text}")
        return None
    log(text)
    return detector


def _build_watch(args: argparse.Namespace, sim_world: Any, probe: SpeedProbe, gate: MotionGate,
                 log: Callable[[str], None]) -> Any:
    from robotica.floor_watch import FloorWatch, WatchConfig

    if sim_world is not None:
        from robotica.camera_servo import NullCameraServo
        from robotica.simulation import SimFloorGrabber, sim_floor_classify

        servo, grabber, classify = NullCameraServo(), SimFloorGrabber(sim_world), sim_floor_classify
    else:
        from robotica.camera_grabber import PersistentCamera
        from robotica.floor_classifier import frame_classifier

        servo = _real_servo(args, log)
        grabber, classify = PersistentCamera(), frame_classifier(args.modelo_dir)
    return FloorWatch(servo, grabber, classify, scan_pattern(args),
                      WatchConfig(dark_threshold=float(args.umbral_oscuridad)), speed_source=probe,
                      motion_allowed=gate)


def _real_servo(args: argparse.Namespace, log: Callable[[str], None]) -> Any:
    """Servo de la cámara con el signo y el rango medidos en banco (la validación ya los exigió)."""
    from robotica.camera_servo import RobotHatCameraServo

    try:
        measured = load_camera_verification(args.verificacion_camara, args.pan_pin, args.tilt_pin)
    except CameraVerificationError as error:
        raise ValueError(error.code) from error
    log(f"cámara: límites medidos pan {measured.pan.limits[0]:g}..{measured.pan.limits[1]:g}° "
        f"(invertido: {measured.pan.invert}), tilt {measured.tilt.limits[0]:g}..{measured.tilt.limits[1]:g}° "
        f"(invertido: {measured.tilt.invert}) según {args.verificacion_camara}")
    pattern = scan_pattern(args).config
    pan_low, pan_high = measured.pan.limits
    tilt_low, tilt_high = measured.tilt.limits
    if any(not pan_low <= pan <= pan_high for pan in pattern.pan_positions) or not tilt_low <= pattern.tilt_deg <= tilt_high:
        log("AVISO: el barrido pedido (--barrido-pan/--tilt-suelo) sale de los límites medidos en banco; "
            "las poses se verán recortadas a ellos (ajustad las opciones o repetid la verificación con más rango: repite check_camera_servo.sh con --rango-amplio)")
    return RobotHatCameraServo(
        args.pan_pin, args.tilt_pin, steering_channel=args.servo_direccion,
        invert_pan=measured.pan.invert, invert_tilt=measured.tilt.invert,
        pan_limits=measured.pan.limits, tilt_limits=measured.tilt.limits)
