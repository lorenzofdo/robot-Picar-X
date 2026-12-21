"""Orientación inicial de la cámara al suelo (``--camara-suelo``) para la foto de la bahía.

Solo mueve los dos servos de la cámara (nunca dirección ni motores), una vez, con el robot parado y
antes de armar. Reutiliza ``RobotHatCameraServo`` con el signo y los límites medidos en banco
(``--verificacion-camara``). Sin la opción no se crea nada.
"""

from __future__ import annotations

import argparse
from typing import Any, Callable

from robotica.camera_servo import CameraServoError, NullCameraServo
from robotica.camera_verification import CameraVerificationError, load_camera_verification


class CameraAimError(RuntimeError):
    """No se pudo orientar la cámara (servo, SDK o verificación en banco)."""


def _real_servo(args: argparse.Namespace) -> Any:
    from robotica.camera_servo import RobotHatCameraServo

    try:
        measured = load_camera_verification(args.verificacion_camara, args.pan_pin, args.tilt_pin)
        return RobotHatCameraServo(
            args.pan_pin, args.tilt_pin, steering_channel=args.servo_direccion,
            invert_pan=measured.pan.invert, invert_tilt=measured.tilt.invert,
            pan_limits=measured.pan.limits, tilt_limits=measured.tilt.limits)
    except (CameraVerificationError, ValueError) as error:
        raise CameraAimError(str(getattr(error, "code", error))) from error


FRONT_PAN_PIN, FRONT_TILT_PIN = "P0", "P2"  # medido el 24-nov: P0 y P2 mueven la cámara (P1 es la dirección)
FRONT_TILT_DEG = -30.0  # 16-dic: P2 (inclinación) a 0° miraba al suelo; en este robot negativo = hacia arriba
FRONT_MAX_DEG = 45.0  # tope de --camara-frente-p0/-p2 (ángulo directo del servo, sin signo ni eje)


def aim_front(args: argparse.Namespace, log: Callable[[str], None], *,
              servo_factory: Callable[[argparse.Namespace], Any] | None = None) -> dict[str, Any] | None:
    """``--camara-frente``: al empezar, parado y sin armar, pone la cámara mirando al frente.

    Ángulo directo de cada servo: P0 = ``--camara-frente-p0`` y P2 = ``--camara-frente-p2`` (0 = centro
    mecánico; 16-dic: con 0 el robot miraba al suelo, así que el ángulo bueno se mide en la Pi). No hace
    falta la verificación en banco. Si falla, solo avisa: la misión sigue (la cámara se queda donde esté).
    """
    if not getattr(args, "camara_frente", False) or getattr(args, "camara_suelo", False):
        return None
    pan_pin, tilt_pin = FRONT_PAN_PIN, FRONT_TILT_PIN
    p0 = float(getattr(args, "camara_frente_p0", 0.0) or 0.0)
    p2 = float(getattr(args, "camara_frente_p2", FRONT_TILT_DEG))
    wide = (-FRONT_MAX_DEG, FRONT_MAX_DEG)
    try:
        if servo_factory is not None:
            servo = servo_factory(args)
        elif args.simulado:
            servo = NullCameraServo()
        else:
            from robotica.camera_servo import RobotHatCameraServo
            servo = RobotHatCameraServo(pan_pin, tilt_pin, steering_channel=args.servo_direccion,
                                        pan_limits=wide, tilt_limits=wide)
        servo.set_pan(p0)
        servo.set_tilt(p2)
    except Exception as error:  # noqa: BLE001 - nunca impide la misión
        log(f"AVISO: no se pudo centrar la cámara al frente ({type(error).__name__}: {str(error)[:80]}); "
            "la misión sigue con la cámara donde esté")
        return None
    log(f"cámara al frente: {pan_pin} a {p0:g}° y {tilt_pin} a {p2:g}°; robot parado, sin armar")
    return {"pan_deg": p0, "tilt_deg": p2, "pan_pin": pan_pin, "tilt_pin": tilt_pin}


def aim_camera(args: argparse.Namespace, log: Callable[[str], None], *,
               servo_factory: Callable[[argparse.Namespace], Any] | None = None,
               servo_out: list[Any] | None = None) -> dict[str, Any] | None:
    """Fija pan y tilt; devuelve la orientación aplicada (para el log y el sello) o None si no se pidió.

    ``servo_out``: si se pasa una lista, se le añade el servo ya construido y orientado, para que el
    examen con varias vistas lo reutilice (el servo se crea UNA sola vez).
    """
    if not getattr(args, "camara_suelo", False):
        return None
    pan, tilt = float(args.pan_suelo), float(args.tilt_suelo)
    if servo_factory is not None:
        servo = servo_factory(args)
    elif args.simulado:
        servo = NullCameraServo()
    else:
        servo = _real_servo(args)
    try:
        servo.set_pan(pan)
        servo.set_tilt(tilt)
    except (CameraServoError, ValueError) as error:
        raise CameraAimError(f"{type(error).__name__}: {str(error)[:80]}") from error
    if servo_out is not None:
        servo_out.append(servo)
    log(f"cámara al suelo: pan {pan:g}°, tilt {tilt:g}° ({args.pan_pin}/{args.tilt_pin}); robot parado, sin armar")
    return {"pan_deg": pan, "tilt_deg": tilt, "pan_pin": args.pan_pin, "tilt_pin": args.tilt_pin}
