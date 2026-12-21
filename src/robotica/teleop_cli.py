"""Lanzador del modo MANDO: conducir y ver la cámara desde el móvil (no convive con la misión).

    export UAX_PANEL_TOKEN='una-clave-larga'          # opcional: si falta se genera una al azar
    sh scripts/mando.sh --ultrasonido D2:D3
    sh scripts/mando.sh --simulado                    # sin hardware, para probar en el PC

La URL con ``?clave=`` se imprime SOLO si stderr es una terminal; nunca se escribe en archivos ni
en un pipe (si no, se imprime la URL sin la clave y se explica de dónde sacarla).

SEGURIDAD DE RED: el servidor habla HTTP sin cifrar y la clave viaja en cada petición. Úsalo solo en
una wifi privada con WPA2 (nunca en una red abierta, de invitados o compartida con desconocidos).

El precipicio (grises) está ACTIVADO por defecto en hardware; desactivarlo exige
``--sin-precipicio-autorizado-por NOMBRE`` y deja un aviso en stderr.

Ctrl+C, SIGTERM, SIGHUP o SIGQUIT cierran de forma ordenada: primero PARADA y motores (controlador),
después el servidor y el vídeo.
"""

from __future__ import annotations

import argparse
import os
import re
import secrets
import signal
import socket
import sys
import threading
from pathlib import Path
from typing import Any, Callable

TOKEN_ENV = "UAX_PANEL_TOKEN"
MIN_TOKEN_LENGTH = 16
DEFAULT_PORT = 8090
DEFAULT_SPEED_MAX = 0.6
DEFAULT_SPEED_MIN = 0.18  # potencia mínima a la que arrancan los motores con el joystick movido
REVERSE_SPEED_MAX = 0.35
PROJECT_ROOT = Path(__file__).resolve().parents[2]
_CHANNEL = re.compile(r"P([0-9]|1[01])")
EXIT_OK, EXIT_ERROR, EXIT_USAGE = 0, 1, 2


def _log(message: str) -> None:
    print(message, file=sys.stderr, flush=True)


def _bounded(minimum: float, maximum: float, *, open_low: bool = False) -> Callable[[str], float]:
    def parse(text: str) -> float:
        try:
            number = float(text)
        except ValueError as exc:
            raise argparse.ArgumentTypeError("debe ser un número") from exc
        low_ok = number > minimum if open_low else number >= minimum
        if number != number or not (low_ok and number <= maximum):
            raise argparse.ArgumentTypeError(f"debe estar entre {minimum:g} y {maximum:g}"
                                             + (" (sin incluir el mínimo)" if open_low else ""))
        return number
    return parse


def _pins(value: str) -> tuple[str, str]:
    from robotica.robot_hat_backend import ultrasonic_key  # noqa: PLC0415

    trigger, separator, echo = value.partition(":")
    if not separator:
        raise argparse.ArgumentTypeError("usar TRIGGER:ECHO, por ejemplo D2:D3")
    try:
        ultrasonic_key(trigger, echo)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None
    return trigger, echo


def _channel(value: str) -> str:
    text = value.strip().upper()
    if not _CHANNEL.fullmatch(text):
        raise argparse.ArgumentTypeError("debe ser un canal PWM P0..P11 (la cámara usa P0 y P2)")
    return text


def _gray_channels(value: str) -> tuple[str, str, str]:
    channels = tuple(part.strip().upper() for part in value.split(","))
    if len(channels) != 3 or len(set(channels)) != 3 or not all(re.fullmatch(r"A[0-7]", c) for c in channels):
        raise argparse.ArgumentTypeError("deben ser tres canales distintos A0-A7, p. ej. A0,A1,A2")
    return channels  # type: ignore[return-value]


def _port(value: str) -> int:
    try:
        number = int(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("debe ser un entero") from exc
    if not 1 <= number <= 65535:
        raise argparse.ArgumentTypeError("debe estar entre 1 y 65535")
    return number


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="mando.sh", description="Modo MANDO: control remoto desde el móvil.")
    p.add_argument("--simulado", action="store_true", help="sin hardware: mundo y cámara simulados")
    p.add_argument("--ultrasonido", type=_pins, metavar="TRIGGER:ECHO",
                   help="pines del ultrasonido frontal (obligatorio salvo con --simulado)")
    p.add_argument("--servo-direccion", type=_channel, default="P1",
                   help="canal del servo de dirección (medido el 24 nov: P1)")
    p.add_argument("--offset-direccion", type=_bounded(-15, 15), default=0.0, metavar="GRADOS")
    p.add_argument("--camara-pan", type=_channel, default=None, metavar="P0|P2",
                   help="canal del servo de giro de la cámara (sin valor por defecto: medirlo con check_camera_servo.sh)")
    p.add_argument("--camara-tilt", type=_channel, default=None, metavar="P0|P2",
                   help="canal del servo de inclinación de la cámara (distinto de --camara-pan)")
    p.add_argument("--velocidad-min", type=_bounded(0.0, 1.0), default=DEFAULT_SPEED_MIN, metavar="0-1",
                   help="potencia mínima con el joystick movido (por defecto %(default)s; 0 = lineal desde cero)")
    p.add_argument("--musica", default=os.environ.get("UAX_MUSICA") or None, metavar="RUTA",
                   help="música (.mp3 o .wav) mientras se mueve; por defecto UAX_MUSICA de datos/sesion.env")
    p.add_argument("--invertir-pan", action="store_true", help="invierte el sentido del giro de la cámara")
    p.add_argument("--invertir-tilt", action="store_true", help="invierte el sentido de la inclinación de la cámara")
    p.add_argument("--velocidad-max", type=_bounded(0.0, 1.0, open_low=True), default=DEFAULT_SPEED_MAX, metavar="0-1",
                   help="tope de velocidad (0,6 por defecto; por encima de 0,6 se avisa)")
    p.add_argument("--precipicio", action="store_true",
                   help="(compatibilidad) el precipicio ya está activado por defecto en hardware")
    p.add_argument("--sin-precipicio-autorizado-por", metavar="NOMBRE", default=None,
                   help="desactiva la detección de precipicio en hardware; quien lo autoriza queda registrado")
    p.add_argument("--sin-supervisor-autorizado-por", metavar="NOMBRE", default=None,
                   help="permite conducir sin supervisor externo; quien lo autoriza queda registrado")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--puerto", type=_port, default=DEFAULT_PORT, help="distinto del panel de la misión (8080)")
    p.add_argument("--calibracion-grises", type=Path, default=Path("calibracion_grises.json"),
                   help="calibración de los grises para --precipicio (relativa a la raíz del proyecto)")
    p.add_argument("--grises", type=_gray_channels, default=("A0", "A1", "A2"), metavar="IZQ,CEN,DER",
                   help="canales ADC de los grises izquierdo, central y derecho")
    p.add_argument("--invertir-direccion", dest="invertir_direccion", action="store_true", default=True,
                   help="dirección invertida (por defecto, como la misión: medido en el robot)")
    p.add_argument("--no-invertir-direccion", dest="invertir_direccion", action="store_false",
                   help="desactiva la inversión de la dirección")
    p.add_argument("--sin-camara", action="store_true", help="no abrir la cámara (solo conducción)")
    p.add_argument("--run-dir", type=Path, help="directorio de latidos (por defecto UAX_RUN_DIR o /run/uax-robot)")
    p.add_argument("--modelo-dir", type=Path, default=None, help="carpeta con model.tflite y labels.txt")
    p.add_argument("--capturas-dir", type=Path, default=Path("capturas/mando"))
    p.add_argument("--registro-api", type=Path, default=Path("datos/informes_api.jsonl"))
    return p


def validate_args(args: argparse.Namespace) -> str | None:
    """Mensaje de error de uso o None si los argumentos son coherentes."""
    if not args.simulado and args.ultrasonido is None:
        return "falta --ultrasonido TRIGGER:ECHO (obligatorio salvo con --simulado)"
    pan, tilt = args.camara_pan, args.camara_tilt
    if (pan is None) != (tilt is None):
        return "--camara-pan y --camara-tilt se dan juntos"
    if pan is not None and (pan == tilt or args.servo_direccion in (pan, tilt)):
        return "los canales de dirección, pan y tilt deben ser distintos"
    if args.sin_supervisor_autorizado_por is not None and not args.sin_supervisor_autorizado_por.strip():
        return "--sin-supervisor-autorizado-por necesita un nombre"
    no_cliff = args.sin_precipicio_autorizado_por
    if no_cliff is not None and not no_cliff.strip():
        return "--sin-precipicio-autorizado-por necesita un nombre"
    if no_cliff is not None and args.precipicio:
        return "--precipicio y --sin-precipicio-autorizado-por se contradicen"
    return None


def resolve_token() -> tuple[str | None, str | None]:
    """(token, error). Usa UAX_PANEL_TOKEN si existe; si no, genera uno aleatorio."""
    given = os.environ.get(TOKEN_ENV, "").strip()
    if not given:
        return secrets.token_urlsafe(18), None
    if len(given) < MIN_TOKEN_LENGTH:
        return None, f"{TOKEN_ENV} debe tener al menos {MIN_TOKEN_LENGTH} caracteres"
    return given, None


def _lan_ip() -> str:
    """IP local de salida (un socket UDP conectado no envía nada)."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.connect(("10.255.255.255", 1))
            return str(probe.getsockname()[0])
    except OSError:
        return "<IP-de-la-Pi>"


def _resolve(path: Path) -> Path:
    return path if path.is_absolute() else PROJECT_ROOT / path


def _make_limits(args: argparse.Namespace) -> Any:
    from robotica.teleop import TeleopLimits  # noqa: PLC0415

    top = float(args.velocidad_max)
    return TeleopLimits(max_speed=top, max_reverse_speed=min(REVERSE_SPEED_MAX, top),
                        min_moving_speed=min(float(args.velocidad_min), top))


def _default_simulated(args: argparse.Namespace, limits: Any) -> tuple[Any, Callable[[], None]]:
    from robotica.teleop_hardware import build_simulated_controller  # noqa: PLC0415

    return build_simulated_controller(limits=limits), _noop


def _noop() -> None:
    return None


def _default_hardware(args: argparse.Namespace, limits: Any) -> tuple[Any, Callable[[], None]]:
    from robotica.heartbeat import default_run_dir  # noqa: PLC0415
    from robotica.teleop_hardware import build_hardware_controller  # noqa: PLC0415

    return build_hardware_controller(
        ultrasonido=args.ultrasonido, servo_direccion=args.servo_direccion,
        offset_direccion=args.offset_direccion, pan_channel=args.camara_pan, tilt_channel=args.camara_tilt,
        run_dir=args.run_dir or default_run_dir(), sin_supervisor_autorizado_por=args.sin_supervisor_autorizado_por,
        limits=limits, cliff=args.sin_precipicio_autorizado_por is None, calibracion_grises=_resolve(args.calibracion_grises),
        grises=args.grises, invertir_direccion=args.invertir_direccion,
        invertir_pan=args.invertir_pan, invertir_tilt=args.invertir_tilt, musica=args.musica)


def _make_hub(args: argparse.Namespace) -> Any:
    if args.sin_camara:
        return None
    from robotica.teleop_video import FrameHub, SyntheticGrabber  # noqa: PLC0415

    if args.simulado:
        grabber: Any = SyntheticGrabber()
    else:
        from robotica.camera_grabber import PersistentCamera  # noqa: PLC0415

        grabber = PersistentCamera()
    hub = FrameHub(grabber)
    hub.start()
    return hub


def _make_inspector(args: argparse.Namespace, hub: Any, controller: Any) -> Any:
    if hub is None:
        return None
    from robotica.external_client import ApiReportLog  # noqa: PLC0415
    from robotica.teleop_inspect import Inspector  # noqa: PLC0415

    model = args.modelo_dir
    if model is None and (PROJECT_ROOT / "models" / "actual").is_dir():
        model = PROJECT_ROOT / "models" / "actual"
    return Inspector(hub.latest, read_distance=lambda: controller.snapshot().get("distancia_cm"),
                     out_dir=_resolve(args.capturas_dir), model_dir=model,
                     api_log=ApiReportLog(_resolve(args.registro_api)).record)


def _wait_for_exit(stop_event: threading.Event) -> None:
    try:
        while not stop_event.wait(0.25):
            pass
    except KeyboardInterrupt:
        _log("Ctrl+C: cerrando el modo mando...")


def _stderr_is_tty() -> bool:
    try:
        return bool(sys.stderr.isatty())
    except (AttributeError, ValueError):
        return False


def _install_signals(stop_event: threading.Event) -> None:
    """Mismo manejador para SIGTERM, SIGHUP y SIGQUIT (los que existan), como la misión."""
    if threading.current_thread() is not threading.main_thread():
        return
    for name in ("SIGTERM", "SIGHUP", "SIGQUIT"):
        number = getattr(signal, name, None)
        if number is None:
            continue
        try:
            signal.signal(number, lambda *_: stop_event.set())
        except (ValueError, OSError):
            pass


def _shutdown_controller(controller: Any) -> None:
    """PARADA y cierre del controlador: lo primero que se hace al salir (antes de servidor y vídeo)."""
    for action, what in ((lambda: controller.request_stop("CIERRE"), "parar"), (controller.close, "cerrar")):
        try:
            action()
        except Exception as exc:  # noqa: BLE001 - cada paso se intenta aunque falle el otro
            _log(f"Aviso: no se pudo {what} el controlador: {type(exc).__name__}")


def _announce(server: Any, args: argparse.Namespace, token: str) -> None:
    shown = _lan_ip() if args.host in ("0.0.0.0", "") else args.host
    base = f"http://{shown}:{server.address[1]}/"
    from robotica.incident_app_cli import lan_warning  # noqa: PLC0415 - mismo aviso que la app

    warning = lan_warning(args.host)  # 0.0.0.0 por defecto: el móvil entra por la wifi
    if warning:
        _log(warning)
    if _stderr_is_tty():
        _log(f"MANDO listo: {base}?clave={token}  (Ctrl+C para salir)")
        return
    _log(f"MANDO listo: {base}  (Ctrl+C para salir)")
    _log(f"La clave no se imprime porque stderr no es una terminal. Abre {base}?clave=<clave>; la clave es "
         f"el valor de {TOKEN_ENV} (si no la definiste se generó al azar: defínela con 16+ caracteres).")


def _serve(args: argparse.Namespace, token: str, controller: Any, stop_event: threading.Event) -> int:
    from robotica.teleop_server import TeleopServer  # noqa: PLC0415

    hub = server = None
    try:
        hub = _make_hub(args)
        inspector = _make_inspector(args, hub, controller)
        try:
            server = TeleopServer(controller, host=args.host, port=args.puerto, token=token,
                                  hub=hub, inspector=inspector)
        except OSError as error:
            _log(f"No se pudo abrir el puerto {args.puerto}: {type(error).__name__} (¿otro mando o la misión?)")
            return EXIT_ERROR
        server.start()
        controller.start()
        _announce(server, args, token)
        _wait_for_exit(stop_event)
        return EXIT_OK
    finally:
        _shutdown_controller(controller)  # primero parada y motores; el servidor y el vídeo después
        if server is not None:
            server.stop()
        if hub is not None:
            hub.close()


def _explain(reason: str) -> str:
    if reason.startswith("ARM_FAILED"):
        return "no se pudo armar el robot (¿supervisor externo activo? usa --sin-supervisor-autorizado-por NOMBRE si procede)"
    if reason.startswith("CLIFF_CALIBRATION_INVALID"):
        return (f"calibración de grises inválida para el precipicio ({reason[:120]}); revisa --calibracion-grises "
                "(o usa --sin-precipicio-autorizado-por NOMBRE si procede)")
    return reason[:160]


def main(argv: list[str] | None = None, *, build_simulated: Callable[..., Any] | None = None,
         build_hardware: Callable[..., Any] | None = None, stop_event: threading.Event | None = None) -> int:
    """``build_*(args, limits)`` devuelven ``(controlador, cerrar)``; inyectables para pruebas."""
    args = build_parser().parse_args(argv)
    error = validate_args(args)
    if error is not None:
        _log(f"Error: {error}")
        return EXIT_USAGE
    token, token_error = resolve_token()
    if token is None:
        _log(f"Error: {token_error}")
        return EXIT_USAGE
    if args.velocidad_max > DEFAULT_SPEED_MAX:
        _log(f"AVISO: --velocidad-max {args.velocidad_max:g} supera el tope seguro de {DEFAULT_SPEED_MAX:g}.")
    if args.sin_precipicio_autorizado_por is not None and not args.simulado:
        _log(f"AVISO: detección de precipicio DESACTIVADA, autorizado por {args.sin_precipicio_autorizado_por.strip()}. "
             "El robot puede caer por un borde.")
    stop = stop_event or threading.Event()
    _install_signals(stop)
    limits = _make_limits(args)
    hat_lock = None
    if not args.simulado and build_hardware is None:  # hardware real: una sola instancia sobre la HAT
        from robotica.hat_lock import acquire_or_report

        hat_lock = acquire_or_report("mando", _log)  # antes de importar/abrir robot_hat
        if hat_lock is None:
            return EXIT_USAGE
    try:
        try:
            factory = (build_simulated or _default_simulated) if args.simulado else (build_hardware or _default_hardware)
            controller, closer = factory(args, limits)
        except RuntimeError as exc:
            _log(f"No se pudo preparar el robot: {_explain(str(exc))}")
            return EXIT_ERROR
        except Exception as exc:  # noqa: BLE001 - mensaje sin detalles internos
            _log(f"No se pudo preparar el robot: {type(exc).__name__}: {str(exc)[:160]}")
            return EXIT_ERROR
        try:
            return _serve(args, token, controller, stop)
        except KeyboardInterrupt:
            return EXIT_OK
        finally:
            controller.close()
            closer()
    finally:
        if hat_lock is not None:
            hat_lock.release()


if __name__ == "__main__":
    raise SystemExit(main())
