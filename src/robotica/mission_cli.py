"""Lanzador de la misión H3: panel web, conducción autónoma, parada e IA local.

Uso típico en la Pi (con el supervisor instalado y el token en el entorno)::

    export UAX_PANEL_TOKEN='una-clave-larga'
    sh scripts/mission.sh --ultrasonido D2:D3 --modo esperar --duracion-s 8 \\
        --modelo-dir models/actual --cableado-verificado --zona-despejada-confirmada \\
        --interruptor-hat-accesible --avance-fisico-supervisado

Después se abre ``http://<IP-de-la-Pi>:8080/?clave=<token>`` en el móvil y se
pulsa INICIO. PARADA, la pérdida del latido del móvil o Ctrl+C detienen el
robot. Es control lógico: la parada que no depende de este proceso es el
supervisor externo y la física es el interruptor de la HAT.
"""

from __future__ import annotations

import argparse
from dataclasses import replace
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import signal
import socket
import sys
import tempfile
import threading
import warnings
import time
from typing import Any, Sequence

from robotica.autonomy import DEFAULT_SPEED, AutonomyConfig, DriveMode, MAX_SPEED, MIN_SPEED
from robotica.control_bus import ControlBus
from robotica.mission_camera_aim import FRONT_TILT_DEG, CameraAimError, aim_camera, aim_front
from robotica.mission_floor_cli import add_floor_options, add_floor_sim_options, build_floor, check_floor
from robotica.mission_model import model_version, resolve_min_confidence
from robotica.mission_runner import MissionConfig, MissionHooks, MissionRunner
from robotica.sensor_timeout import SENSOR_FIRST_READ_TIMEOUT_S, SENSOR_READ_TIMEOUT_S, bounded
from robotica.stop_arbiter import StopArbiter, StopSource
from robotica.stop_sources import start_stop_sources, stop_all
from robotica.telemetry import TelemetryRecorder

TOKEN_ENV = "UAX_PANEL_TOKEN"
MIN_TOKEN_LENGTH = 16
CLEAN_OUTCOMES = {"ROUTE_COMPLETED", "EXITED_BEFORE_START"}
MISSION_PHOTO_RESOLUTION = (1296, 972)  # igual que el dataset por defecto


def _pins(value: str) -> tuple[str, str]:
    from robotica.robot_hat_backend import ultrasonic_key

    trigger, separator, echo = value.partition(":")
    if not separator:
        raise argparse.ArgumentTypeError("usar TRIGGER:ECHO, por ejemplo D2:D3")
    try:
        ultrasonic_key(trigger, echo)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None
    return trigger, echo


def _bounded(minimum: float, maximum: float):
    def parse(text: str) -> float:
        try:
            number = float(text)
        except ValueError as exc:
            raise argparse.ArgumentTypeError("debe ser un número") from exc
        if number != number or not minimum <= number <= maximum:
            raise argparse.ArgumentTypeError(f"debe estar entre {minimum:g} y {maximum:g}")
        return number
    return parse


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="mission.sh", description="Misión H3 supervisada desde el panel web.")
    p.add_argument("--ultrasonido", default=None, type=_pins, metavar="TRIGGER:ECHO",
                   help="pines del ultrasonido (obligatorio salvo con --simulado)")
    p.add_argument("--modo", choices=("esperar", "sortear", "linea", "busqueda"), default="esperar",
                   help="esperar: recto, para ante el obstáculo y reanuda al retirarlo; sortear: lo rodea; "
                        "linea: sigue la línea con los grises, espera ante el obstáculo y termina en la bahía; "
                        "busqueda: exploración autónoma de basura (delega en search_cli, que tiene sus propias "
                        "opciones: sh scripts/busqueda.sh --help)")
    p.add_argument("--calibracion-grises", type=Path, default=Path("calibracion_grises.json"),
                   help="JSON de scripts/calibrate_grayscale.sh (modo linea)")
    p.add_argument("--grises", default="A0,A1,A2", metavar="IZQ,CEN,DER",
                   help="canales ADC de los grises izquierdo, central y derecho (orientación verificada en banco)")
    p.add_argument("--duracion-s", type=_bounded(1, MAX_DURATION_LINE_S), default=8.0,
                   help=f"tiempo de recorrido (1-{MAX_DURATION_S:g} s; hasta {MAX_DURATION_LINE_S:g} s solo en "
                        "--modo linea, donde la pista acota el recorrido); a ~7 cm/s, 30 s son ~2 m")
    p.add_argument("--estacion-por-obstaculo", type=_bounded(1, 30), default=None, metavar="SEGUNDOS",
                   help="solo --modo esperar: si el robot espera ante un obstáculo (dentro del umbral de parada, "
                        "con sensor válido) SEGUNDOS seguidos (1-30), se da por alcanzada la bahía e inspecciona")
    p.add_argument("--sortear-obstaculos", action="store_true", default=False,
                   help="solo --modo linea: habilita el botón SORTEAR del panel ante un obstáculo (por defecto "
                        "desactivado: el robot espera a que lo retiren). SORTEAR cierra el tramo de línea y "
                        "ejecuta una maniobra temporizada (salida, paralelo, vuelta buscando la línea; sin marcha "
                        "atrás); ver --sortear-lado, --sortear-giro-grados y --sortear-tiempos (calibrar en el previo)")
    p.add_argument("--exigir-estacion", action="store_true",
                   help="si se agota --duracion-s sin llegar a la bahía, para sin inspeccionar (STATION_NOT_REACHED)")
    p.add_argument("--max-espera-obstaculo-s", type=_bounded(1, 3600), default=None, metavar="S",
                   help=f"con bahía exigida (--modo linea, --exigir-estacion, --patrulla) la espera ante el "
                        f"obstáculo no consume --duracion-s; este es su tope acumulado por tramo (1-3600; por "
                        f"defecto {DEFAULT_MAX_OBSTACLE_HOLD_S:g}); al agotarlo, parada OBSTACLE_HOLD_TIMEOUT")
    p.add_argument("--rondas", type=int, choices=range(1, 11), default=1, metavar="1-10",
                   help="rondas en el mismo proceso; cada una exige un INICIO nuevo del panel y solo se encadenan "
                        "tras una parada limpia (una parada enclavada termina todo). Desde la ronda 2 hay que "
                        "recolocar el robot y pulsar R en esta terminal antes del INICIO (exige teclado activo)")
    p.add_argument("--velocidad", type=_bounded(MIN_SPEED, MAX_SPEED), default=DEFAULT_SPEED,
                   help=f"fracción de potencia ({MIN_SPEED:g}-{MAX_SPEED:g}; por defecto {DEFAULT_SPEED:g}). Por encima de "
                        f"{DEFAULT_SPEED:g} el umbral de parada sube solo si no se indica (frena antes)")
    p.add_argument("--umbral-parada-cm", type=_bounded(10, 100), default=None,
                   help="distancia de parada (cm); por defecto 25 a 0,30 y más a mayor velocidad")
    p.add_argument("--umbral-esquiva-cm", type=_bounded(15, 150), default=45.0)
    p.add_argument("--umbral-libre-cm", type=_bounded(15, 300), default=60.0)
    p.add_argument("--via-libre-s", type=_bounded(0.3, 5), default=None, metavar="0.3-5",
                   help="segundos con la vía libre antes de reanudar tras una parada por obstáculo "
                        "(clear_confirm_s; por defecto 2,0; 0,5 en --modo linea)")
    p.add_argument("--lado-esquiva", choices=("izquierda", "derecha"), default="izquierda")
    p.add_argument("--angulo-esquiva", type=_bounded(5, 25), default=20.0)
    p.add_argument("--servo-direccion", default="P1",
                   help="canal del servo de dirección (medido el 24 nov: P1; P0 y P2 mueven la cámara)")
    p.add_argument("--offset-direccion", type=_bounded(-15, 15), default=0.0)
    p.add_argument("--invertir-direccion", dest="invertir_direccion", action="store_true", default=False,
                   help="invierte la dirección (16 dic: en el robot va bien SIN invertir)")
    p.add_argument("--no-invertir-direccion", dest="invertir_direccion", action="store_false",
                   help="dirección sin invertir (por defecto)")
    p.add_argument("--servo-verificado", action="store_true",
                   help="declara que canal, signo y centrado del servo de dirección se midieron en banco; "
                        "sin esta opción la dirección no se usa y solo se admite --modo esperar")
    p.add_argument("--camara-frente", action="store_true",
                   help="al empezar, con el robot parado y antes de armar, centra la cámara mirando al frente "
                        "(P0 y P2 a los ángulos de abajo); si falla solo avisa. --camara-suelo la sustituye")
    p.add_argument("--camara-frente-p0", type=_bounded(-45, 45), default=0.0, metavar="GRADOS",
                   help="ángulo del servo P0 con --camara-frente (0 = centro; medir en la Pi)")
    p.add_argument("--camara-frente-p2", type=_bounded(-45, 45), default=FRONT_TILT_DEG, metavar="GRADOS",
                   help=f"ángulo del servo P2 (inclinación) con --camara-frente (por defecto {FRONT_TILT_DEG:g}: "
                        "con 0 miraba al suelo y el signo va al revés, negativo = arriba)")
    p.add_argument("--panel-host", default="0.0.0.0")
    p.add_argument("--panel-puerto", type=int, default=8080)
    p.add_argument("--modelo-dir", type=Path, help="carpeta con model.tflite y labels.txt")
    p.add_argument("--referencia-suelo", type=Path, default=None, metavar="DIR",
                   help="carpeta con referencia.json de la bahía LIMPIA (scripts/referencia_suelo.sh): "
                        "combina el parecido con el suelo y la inferencia local. "
                        "Un fallo de cualquiera impide confirmar OK")
    p.add_argument("--fotos-dir", type=Path, default=Path("capturas/mision"))
    p.add_argument("--confianza-minima", type=_bounded(0.5, 0.99), default=None, metavar="0.5-0.99",
                   help="confianza mínima de la IA local; sin ella se usa umbral_validado de "
                        "<modelo-dir>/metadata.json si existe y, si no, 0,7")
    ramp = p.add_argument_group("modo rampa (subida confirmada desde el panel; probar antes en banco)")
    ramp.add_argument("--rampa", action="store_true",
                      help="parado ante algo, el panel ofrece «ES UNA RAMPA: SUBIR»; solo si una persona "
                           "lo confirma, sube recto con más potencia y tiempo acotado (no en --modo linea)")
    ramp.add_argument("--rampa-potencia", type=float, choices=(0.40, 0.45, 0.50, 0.60, 0.70), default=0.40,
                      help="potencia durante la subida (0,40 por defecto; la normal es 0,30)")
    ramp.add_argument("--rampa-max-s", type=_bounded(0.5, 5), default=3.0, metavar="0.5-5",
                      help="tiempo máximo con la potencia de rampa (3 s por defecto); después, potencia normal")
    ramp.add_argument("--rampa-probada-en-banco", action="store_true",
                      help="confirma que la potencia elegida se probó en banco con terminal_drive "
                           "--potencia-rampa (obligatorio en el robot real)")
    ramp.add_argument("--rampa-parada-cm", type=_bounded(8, 25), default=10.0, metavar="8-25",
                      help="durante la subida, parar si el ultrasonido ve algo a esta distancia o menos")
    p.add_argument("--mision-continua", action="store_true", default=False,
                   help="misión continua (modos linea y esperar): solo termina con TERMINAR o Ctrl+C; línea perdida, "
                        "atasco, tope de tramo, bahía, enlace y PARADA dejan una pausa que se reanuda con CONTINUAR; "
                        "el panel puede REINICIAR, cambiar de MODO (LINEA/RAMPA/RECTO) y de VELOCIDAD en caliente")
    p.add_argument("--umbral-oscuridad", type=_bounded(0, 128), default=35.0, metavar="0-128",
                   help="brillo medio (0-255) por debajo del cual la foto es IMAGEN_OSCURA y el "
                        "panel avisa de poca luz antes de inspeccionar (35 por defecto; 0 lo desactiva)")
    p.add_argument("--fotos-estacion", type=int, choices=range(1, 6), default=3, metavar="1-5",
                   help="fotos en la bahía; OK solo si todas salen limpias (3 por defecto)")
    p.add_argument("--estacion", default="BAHIA-1", help="identificador de la bahía para el registro")
    p.add_argument("--pista", type=Path, default=None, metavar="pista.json",
                   help="plano de la pista para el mapa de residuos (/mapa); por defecto, la del simulador")
    p.add_argument("--incidencias", type=Path, default=Path("datos/incidencias.jsonl"),
                   help="registro de incidencias (JSON Lines; datos/ no se sube a Git)")
    p.add_argument("--musica", default=os.environ.get("UAX_MUSICA") or None, metavar="RUTA",
                   help="música (.mp3 o .wav) mientras se mueve; por defecto UAX_MUSICA de datos/sesion.env")
    p.add_argument("--voz", choices=("auto", "robot_hat", "espeak", "log", "off"), default="auto",
                   help="voz de la misión por el altavoz (en marcha, obstáculo, bahía, decisión, fin); "
                        "auto = altavoz de la HAT si está, si no espeak o log; en simulación, log")
    p.add_argument("--api-externa", action="store_true",
                   help="tras la inspección envía el informe a la API multimodal externa en segundo plano "
                        "(configuración y clave por variables de entorno; desactivada por defecto)")
    p.add_argument("--api-fallo-forzado", choices=("timeout", "error"), default=None,
                   help="ENSAYO: la API externa falla a propósito (timeout o HTTP 500) sin abrir ninguna conexión; "
                        "solo afecta al cliente externo, no al movimiento ni a la decisión local. Exige "
                        "--api-externa y no se admite con --sin-supervisor-autorizado-por ni --rampa")
    p.add_argument("--sin-comprobar-linea-inicio", action="store_true",
                   help="modo línea: NO exige ver la cinta bajo el robot para aceptar INICIO/REANUDAR "
                        "(por defecto se rechaza con NO_LINE_UNDER_ROBOT si ningún canal ve la línea)")
    p.add_argument("--sin-eco-es-libre", action="store_true",
                   help="modo línea: una lectura del ultrasonido SIN eco cuenta como vía libre y el robot avanza "
                        "(por defecto espera parado). Una lectura válida cercana sigue parando. OJO: con el "
                        "sensor suelto el robot no verá obstáculos")
    p.add_argument("--registro-api", type=Path, default=Path("datos/informes_api.jsonl"),
                   help="registro de informes de la API (JSON Lines; datos/ no se sube a Git)")
    p.add_argument("--api-reintento-s", type=_bounded(5, 120), default=15.0, metavar="5-120",
                   help="segundos entre reintentos del informe a la API tras TIMEOUT, NETWORK_ERROR o HTTP 5xx")
    p.add_argument("--api-reintentos-min", type=int, choices=range(0, 31), default=10, metavar="0-30",
                   help="minutos que se reintenta el informe en segundo plano (0 desactiva los reintentos)")
    p.add_argument("--telemetria-dir", type=Path, default=Path("datos/telemetria"),
                   help="registro de telemetría por ronda (JSON Lines, >= 2 Hz; datos/ no se sube a Git)")
    p.add_argument("--informes-dir", type=Path, default=Path("datos/misiones"),
                   help="carpeta donde se guardan y sirven <mission_id>/informe.html y resumen.json")
    p.add_argument("--bateria-baja-v", type=_bounded(3, 12), default=7.0, metavar="VOLTIOS",
                   help="por debajo de esta tensión el panel avisa de batería baja (en marcha solo avisa) y, "
                        "confirmada con 3 lecturas, se rechaza el INICIO (BATTERY_LOW)")
    p.add_argument("--permitir-bateria-baja", action="store_true",
                   help="acepta el INICIO aunque la batería esté baja (riesgo: reinicio de la Pi con la HAT "
                        "manteniendo el último PWM; mano en el interruptor)")
    p.add_argument("--run-dir", type=Path, help="directorio de latidos (por defecto UAX_RUN_DIR o /run/uax-robot)")
    p.add_argument("--sin-supervisor-autorizado-por", metavar="NOMBRE",
                   help="no exige el supervisor externo (la parada dependerá solo de este proceso y del "
                        "interruptor de la HAT); hay que nombrar a quien lo autoriza")
    p.add_argument("--sin-parada-teclado", dest="parada_teclado", action="store_false",
                   help="desactiva la parada con ESPACIO, P o S en la terminal (activa por defecto)")
    p.add_argument("--parada-boton-hat", action="store_true",
                   help="el botón USR de la HAT (GPIO25, solo lectura con pinctrl) también para el robot")
    p.add_argument("--nivel-activo-boton-hat", choices=("lo", "hi"), default="lo",
                   help="nivel del botón USR al pulsarlo (sin verificar en banco: comprobar con pinctrl get 25)")
    p.add_argument("--parada-boton-hat-estricta", action="store_true",
                   help="si el botón no se puede leer, el robot no se mueve (fail_closed)")
    _add_line_tuning_options(p)
    _add_patrol_options(p)
    _add_odometry_options(p)
    add_floor_options(p, _bounded)
    _add_simulation_options(p)
    for flag in ("--cableado-verificado", "--zona-despejada-confirmada",
                 "--interruptor-hat-accesible", "--avance-fisico-supervisado"):
        p.add_argument(flag, action="store_true")
    return p


LINE_TUNING_OPTIONS = (("linea_kp", "--linea-kp"), ("linea_kd", "--linea-kd"),
                       ("linea_velocidad", "--linea-velocidad"), ("recuperar_linea", "--recuperar-linea"),
                       ("recuperar_linea_s", "--recuperar-linea-s"),
                       ("max_ciego_s", "--max-ciego-s"), ("linea_perdida_max_s", "--linea-perdida-max-s"),
                       ("linea_tres_max_s", "--linea-tres-max-s"), ("atasco_s", "--atasco-s"),
                       ("reanudar_tras_enlace", "--reanudar-tras-enlace"),
                       ("bahia_min_marcha_s", "--bahia-min-marcha-s"),
                       ("bahia_modo", "--bahia-modo"), ("bahia_confirmacion_s", "--bahia-confirmacion-s"),
                       ("linea_maniobra_curva", "--linea-maniobra-curva"),
                       ("linea_factor_curva", "--linea-factor-curva"),
                       ("linea_solo_negro", "--linea-solo-negro"),
                       ("linea_marcha_atras", "--linea-marcha-atras"),
                       ("linea_barrido", "--linea-barrido"), ("linea_guia", "--linea-guia"),
                       ("linea_marcha_atras_vel", "--linea-marcha-atras-vel"),
                       ("linea_marcha_atras_s", "--linea-marcha-atras-s"),
                       ("linea_settle_s", "--linea-settle-s"),
                       ("linea_pasos", "--linea-pasos"), ("linea_pasos_check_s", "--linea-pasos-check-s"),
                       ("sortear_lado", "--sortear-lado"), ("sortear_giro_grados", "--sortear-giro-grados"),
                       ("sortear_tiempos", "--sortear-tiempos"))
DEFAULT_RECOVER_LINE_S = 1.5
DEFAULT_STEP_CHECK_S = 0.3  # parada de comprobación del modo a pasos
DEFAULT_REVERSE_SEARCH_S = 1.5
DEFAULT_REVERSE_SETTLE_S = 0.15  # asentamiento en pista real con --linea-marcha-atras
DEFAULT_LINE_STALL_S = 2.5
DEFAULT_LINE_LINK_RESUMES = 3
MAX_RECOVER_LINE_ARG_S = 3.0
# Modo línea: hueco tolerado del ultrasonido (lecturas -1 sin eco sueltas). Con 0 cada -1
# paraba y exigía 2 s de vía libre. 0,5 s cubre UNA lectura fallida (tick 0,1 s + lectura sin
# eco ~0,2 s, tope 0,3 s); a 0,30 son ~4 cm recorridos sin distancia. Más seguidas: parada.
# Una lectura válida REPETIDA (hilo del sensor congelado) caduca a los 0,3 s en este modo
# (mission_runner.MAX_DISTANCE_AGE_WITH_BLIND_S): como mucho ≈0,8 s sin distancia nueva.
DEFAULT_LINE_MAX_BLIND_S = 0.5
# Modo línea: tiempo máximo con la línea perdida antes del bloqueo. 0,5 s no cruzaba un hueco
# de 4 cm (a 0,21 de potencia, ~5 cm/s, son ~0,8 s); 1,0 s son ~5 cm a ciegas manteniendo la
# dirección, con el ultrasonido vigilando cada ciclo.
DEFAULT_LINE_LOST_MAX_S = 1.0
# 16-dic: con 0,5 s (dos latidos de 250 ms) un bache normal del wifi del móvil paraba el robot. Pero
# NO 1,0: el supervisor externo dispara a PANEL_MAX_AGE (1,0 s) con el robot armado; la misión debe
# parar y DESARMAR antes (pausa de enlace reanudable) o el supervisor enclava y el rearme se complica.
LINK_TIMEOUT_S = 0.6
# --linea-guia (guía de clase, robot.py): sleep(0.02) por vuelta, marcha atrás hasta ver la línea.
GUIDE_TICK_S = 0.02
GUIDE_LOST_S = 0.1
GUIDE_REVERSE_S = 1.5  # cada tramo (atrás / adelante) de un ciclo de búsqueda
GUIDE_SEARCH_SETTLE_S = 0.15  # pausa entre tramos: activa los ciclos atrás-adelante (hasta MAX_REVERSES)
GUIDE_REVERSE_SPEED = 0.4
GUIDE_ALL_LINE_S = 0.5  # modo guía: tres grises en negro más de esto (robot levantado) -> parada
DEFAULT_STATION_MODE = "marca"
STATION_MODES = {"marca": "MARK", "cruce": "CROSS", "ninguna": "OFF"}  # ninguna: sin bahía; se para desde el panel
DEFAULT_STATION_CONFIRM_S = 0.3
# Curvas cerradas (15-12): al perder la línea por un lateral (|error| >= 0,5) gira a tope hacia ese
# lado durante --linea-perdida-max-s. Simulación, arco de 75°: radio 20 cm pasa de 0/4 a 4/4 a 0,3-0,4.
DEFAULT_CURVE_LOCK_ERROR = 0.5
DEFAULT_MAX_OBSTACLE_HOLD_S = 3600.0  # 16 dic: sin límite práctico; espera lo que haga falta
DEFAULT_CLEAR_CONFIRM_S = 2.0
LINE_CLEAR_CONFIRM_S = 0.5  # modo línea: al quitar la mano/obstáculo sigue enseguida, sin preguntar


def _avoid_times(text: str) -> tuple[float, float, float]:
    """SALIDA,PARALELO,VUELTA_MAX en segundos (rangos y suma en avoid_maneuver)."""
    from robotica.avoid_maneuver import AvoidConfig

    parts = text.split(",")
    try:
        exit_s, parallel_s, return_s = (float(part) for part in parts) if len(parts) == 3 else (None,) * 3
        AvoidConfig(exit_s=exit_s, parallel_s=parallel_s, return_max_s=return_s)
    except (TypeError, ValueError) as exc:
        raise argparse.ArgumentTypeError(
            "formato SALIDA,PARALELO,VUELTA_MAX en segundos, p. ej. 1.0,1.2,3.0 (rangos 0,3-3 / 0-4 / 0,5-6; "
            f"suma <= 8): {str(exc)[:80]}") from exc
    return exit_s, parallel_s, return_s


def _add_avoid_options(g: argparse._ArgumentGroup) -> None:
    from robotica.avoid_maneuver import DEFAULT_STEER_DEG, DEFAULT_TIMES_S, STEER_RANGE_DEG

    g.add_argument("--sortear-lado", choices=("izquierda", "derecha"), default=None,
                   help="lado por el que se rodea el bloque con SORTEAR (por defecto izquierda); exige "
                        "--sortear-obstaculos. Calibrar en el previo")
    g.add_argument("--sortear-giro-grados", type=_bounded(*STEER_RANGE_DEG), default=None, metavar="GRADOS",
                   help=f"giro de la salida y de la vuelta ({STEER_RANGE_DEG[0]:g}-{STEER_RANGE_DEG[1]:g}; por "
                        f"defecto {DEFAULT_STEER_DEG:g}; el servo recorta a 25). Calibrar en el previo")
    g.add_argument("--sortear-tiempos", type=_avoid_times, default=None, metavar="SALIDA,PARALELO,VUELTA_MAX",
                   help="segundos de cada fase de la maniobra (por defecto "
                        f"{','.join(f'{t:g}' for t in DEFAULT_TIMES_S)}; la VUELTA acaba antes si ve la línea; "
                        "suma <= 8 s). Calibrar en el previo con el bloque")


def _add_line_tuning_options(p: argparse.ArgumentParser) -> None:
    g = p.add_argument_group("ajuste del modo línea", "solo válidas con --modo linea; sin ellas se usan los valores por defecto")
    _add_avoid_options(g)
    g.add_argument("--linea-kp", type=_bounded(1, 100), default=None, metavar="GRADOS",
                   help="ganancia proporcional de la dirección (1-100; por defecto la de LineFollowConfig)")
    g.add_argument("--linea-kd", type=_bounded(0, 20), default=None, metavar="GRADOS_S",
                   help="ganancia derivativa de la dirección (0-20; por defecto la de LineFollowConfig)")
    g.add_argument("--linea-velocidad", type=_bounded(MIN_SPEED, MAX_SPEED), default=None, metavar="FRACCION",
                   help=f"velocidad de crucero en la línea ({MIN_SPEED:g}-{MAX_SPEED:g}); sustituye a --velocidad. "
                        "Sin --umbral-parada-cm, el umbral de parada sube solo con la velocidad")
    g.add_argument("--bahia-min-marcha-s", type=_bounded(0, MAX_DURATION_LINE_S), default=None, metavar="S",
                   help="bloquea al confirmar una marca demasiado pronto (s de marcha mandada, sin espera ante el "
                        "bloque; 0 desactiva). Elegir en los previos. Se reinicia si se reanuda el tramo")
    g.add_argument("--bahia-modo", choices=tuple(STATION_MODES), default=None,
                   help="cómo se reconoce la bahía: marca (por defecto; marca de otro color, exige calibrar con "
                        "--con-marca) o cruce (banda negra transversal: los tres grises en LÍNEA; calibración "
                        "sin --con-marca). En cruce la bahía solo cuenta tras haber visto la línea normal")
    g.add_argument("--bahia-confirmacion-s", type=_bounded(0.05, 1), default=None, metavar="S",
                   help=f"tiempo seguido sobre la bahía antes de darla por alcanzada (0,05-1; por defecto "
                        f"{DEFAULT_STATION_CONFIRM_S:g}); recto y despacio mientras confirma. Con una banda "
                        f"de ~2 cm a ~8 cm/s, unos 0,1")
    g.add_argument("--linea-maniobra-curva", type=_bounded(0, 1), default=None, metavar="ERROR",
                   help=f"curvas cerradas: si la línea se pierde con el error lateral >= ERROR (salió por un "
                        f"lado), gira a tope hacia ese lado mientras dura --linea-perdida-max-s en vez de "
                        f"mantener el último giro (0-1; por defecto {DEFAULT_CURVE_LOCK_ERROR:g}; 0 desactiva). "
                        f"Nunca marcha atrás; pasado el tiempo sin línea, para igual")
    g.add_argument("--linea-guia", action="store_true",
                   help="seguimiento como la guía de clase: central -> recto, lateral -> giro a tope hacia él, "
                        "lectura cada 0,02 s; al perder la línea, marcha atrás continua con la dirección al lado "
                        "contrario hasta volver a verla y sigue (sin barrido ni K-turn)")
    g.add_argument("--linea-marcha-atras-vel", type=_bounded(0.2, 1), default=None, metavar="V",
                   help="velocidad de la marcha atrás al buscar la línea (0,2-1; por defecto 0,2, y 0,4 con "
                        "--linea-guia): con la dirección a tope a 0,2 casi no se mueve")
    g.add_argument("--linea-barrido", action="store_true",
                   help="al dejar de ver el negro, mientras dura --linea-perdida-max-s y avanzando despacio, gira "
                        "primero hacia el lado en que lo vio por última vez y luego hacia el otro; en cuanto un "
                        "gris ve negro sigue la línea normal. Si no la encuentra, sigue como siempre "
                        "(--linea-marcha-atras o parada)")
    g.add_argument("--linea-factor-curva", type=_bounded(0.5, 1), default=None, metavar="F",
                   help="fracción de la velocidad con la dirección al máximo (0,5-1; por defecto 0,7): más bajo "
                        "frena más en las curvas. Nunca baja de la velocidad mínima de los motores (0,20)")
    g.add_argument("--recuperar-linea", action="store_true",
                   help="al perder la línea, avanzar despacio girando hacia el último lado en que se vio (solo con "
                        "ultrasonido válido y libre) antes de bloquear; nunca marcha atrás; desactivada por defecto; "
                        "experimental: no usar en pista hasta medir velocidad al 20 %%, radio de giro y frenado; "
                        "necesita >=1 m libre a los lados; no admite --duracion-s > 30")
    g.add_argument("--recuperar-linea-s", type=_bounded(0.1, MAX_RECOVER_LINE_ARG_S), default=None, metavar="S",
                   help=f"tiempo máximo de recuperación (0,1-{MAX_RECOVER_LINE_ARG_S:g}; por defecto "
                        f"{DEFAULT_RECOVER_LINE_S:g}); exige --recuperar-linea")
    g.add_argument("--max-ciego-s", type=_bounded(0, 1), default=None, metavar="S",
                   help=f"hueco máximo tolerado sin lectura válida del ultrasonido (lecturas -1 sueltas) "
                        f"antes de parar (0-1; por defecto {DEFAULT_LINE_MAX_BLIND_S:g}; 0 = para en el mismo ciclo)")
    g.add_argument("--linea-solo-negro", type=_bounded(0.1, 0.5), default=None, metavar="FRACCION",
                   help="suelo de varios colores: solo cuenta como línea lo muy parecido al negro de la cinta. "
                        "El umbral pasa de la mitad (0,5) a esta fracción del camino cinta→suelo calibrado; "
                        "0,25 recomendado. Calibrar el suelo sobre su parte más clara")
    g.add_argument("--linea-marcha-atras", action="store_true",
                   help="al perder la línea NO se para: K-turn conservador (asentamiento → marcha atrás con dirección "
                        "opuesta al último lado → asentamiento → avance) hasta verla de nuevo (como mucho "
                        "--linea-marcha-atras-s por fase y 3 ciclos por recorrido). Marcha atrás no hay ultrasonido: "
                        "mano en el interruptor de la HAT")
    g.add_argument("--foto-obstaculo", action="store_true",
                   help="hace foto al parar ante un obstáculo (por defecto no: solo pregunta SEGUIR/SORTEAR; "
                        "la foto se hace con EXAMINAR)")
    g.add_argument("--sin-foto-enlace", action="store_true",
                   help="no hace la foto automática al perderse el enlace con el móvil")
    g.add_argument("--tick-s", type=_bounded(0.02, 0.2), default=None, metavar="S",
                   help="cada cuánto lee los grises y decide el bucle de la misión (0,02-0,2; por defecto 0,1). "
                        "Más bajo = comprueba más a menudo dónde está la línea (el ejemplo oficial lee sin pausa)")
    g.add_argument("--linea-pasos", type=_bounded(0.05, 2), default=None, metavar="MOVER_S",
                   help="modo a pasos: avanza MOVER_S, para a comprobar con los grises que sigue sobre la línea "
                        "(--linea-pasos-check-s, 0,3 por defecto) y sigue solo si la ve; si no, la busca")
    g.add_argument("--linea-pasos-check-s", type=_bounded(0.05, 2), default=None, metavar="S",
                   help="duración de cada parada de comprobación del modo a pasos (exige --linea-pasos)")
    g.add_argument("--linea-marcha-atras-s", type=_bounded(0.3, 3), default=None, metavar="S",
                   help="tiempo máximo de cada fase marcha atrás / avance del K-turn (0,3-3; por defecto 1,5)")
    g.add_argument("--linea-settle-s", type=_bounded(0, 0.5), default=None, metavar="S",
                   help=f"pausa de asentamiento (tracción 0, sin centrar el servo) antes/después de la marcha atrás "
                        f"(0-0,5; por defecto {DEFAULT_REVERSE_SETTLE_S:g} con --linea-marcha-atras; 0 = búsqueda "
                        f"corta sin K-turn encadenado). Exige --linea-marcha-atras")
    g.add_argument("--linea-perdida-max-s", type=_bounded(0.1, 1), default=None, metavar="S",
                   help=f"tiempo máximo con la línea perdida antes del bloqueo (0,1-1; por defecto "
                        f"{DEFAULT_LINE_LOST_MAX_S:g})")
    g.add_argument("--reanudar-tras-enlace", type=int, choices=range(0, 11), default=None, metavar="N",
                   help=f"si se pierde el enlace con el móvil el robot para igual; al volver el latido, INICIO "
                        f"en el panel reanuda la misma ronda sin terminal ni sudo, hasta N veces por ronda "
                        f"(por defecto {DEFAULT_LINE_LINK_RESUMES}; 0 = la pérdida de enlace termina la misión)")
    g.add_argument("--atasco-s", type=_bounded(0, 30), default=None, metavar="S",
                   help=f"parada STALL_DETECTED si mandando avanzar la distancia del ultrasonido (<150 cm) no "
                        f"cambia 3 cm en S segundos: ruedas bloqueadas, empujando algo o robot levantado "
                        f"(por defecto {DEFAULT_LINE_STALL_S:g}; 0 = desactivado)")
    g.add_argument("--linea-tres-max-s", type=_bounded(0.5, 10), default=None, metavar="S",
                   help="tiempo máximo con los TRES sensores en línea (robot levantado, sombra, suelo oscuro) "
                        "antes de bloquear con ALL_LINE_TIMEOUT (0,5-10; por defecto 2). Súbelo solo si la "
                        "cinta es tan ancha que los tres la ven a la vez en recta")


PATROL_OPTIONS = (("patrulla_volver", "--patrulla-volver"), ("patrulla_esperar_ack", "--patrulla-esperar-ack"),
                  ("patrulla_min_marca_s", "--patrulla-min-marca-s"), ("patrulla_max_s", "--patrulla-max-s"),
                  ("patrulla_pausa_s", "--patrulla-pausa-s"))
DEFAULT_PATROL_MIN_GAP_S = 2.0
DEFAULT_PATROL_MAX_TOTAL_S = 300.0
DEFAULT_PATROL_RESUME_DELAY_S = 3.0
DEFAULT_STATION_PREFIX = "BAHIA"


def _add_patrol_options(p: argparse.ArgumentParser) -> None:
    g = p.add_argument_group("patrulla de bahías", "solo válidas con --modo linea y --patrulla N")
    g.add_argument("--patrulla", type=int, choices=range(1, 10), default=None, metavar="1-9",
                   help="inspecciona N bahías seguidas (una marca de estación cada una); --duracion-s pasa a ser "
                        "el límite de cada tramo y se exige llegar a cada bahía")
    g.add_argument("--patrulla-volver", action="store_true",
                   help="tras la última bahía, sigue la línea hasta la marca de salida")
    g.add_argument("--patrulla-esperar-ack", action="store_true",
                   help="ante una incidencia espera el reconocimiento (panel o tecla A) antes de continuar")
    g.add_argument("--patrulla-min-marca-s", type=_bounded(0.5, 30), default=None, metavar="S",
                   help=f"segundos mínimos tras una bahía antes de aceptar otra marca (0,5-30; por defecto "
                        f"{DEFAULT_PATROL_MIN_GAP_S:g})")
    g.add_argument("--patrulla-max-s", type=_bounded(30, 1800), default=None, metavar="S",
                   help=f"tiempo total máximo de la patrulla (30-1800; por defecto {DEFAULT_PATROL_MAX_TOTAL_S:g})")
    g.add_argument("--patrulla-pausa-s", type=_bounded(0, 30), default=None, metavar="S",
                   help="cuenta atrás con el robot parado antes de seguir a la bahía siguiente "
                        f"(0-30; por defecto {DEFAULT_PATROL_RESUME_DELAY_S:g}; se ve como REANUDA EN N s)")


def _station_prefix(station: str) -> str:
    """BAHIA-1 -> BAHIA (quita el sufijo -<dígitos>); si no queda nada, BAHIA."""
    return re.sub(r"-\d+$", "", station.strip()) or DEFAULT_STATION_PREFIX


def _patrol_config(args: argparse.Namespace):
    """PatrolConfig de los flags, o None sin --patrulla; ValueError si algún valor es inválido."""
    if getattr(args, "patrulla", None) is None:
        return None
    from robotica.patrol import PatrolConfig

    return PatrolConfig(
        bays=args.patrulla, return_to_exit=args.patrulla_volver, wait_ack_on_incident=args.patrulla_esperar_ack,
        min_gap_s=DEFAULT_PATROL_MIN_GAP_S if args.patrulla_min_marca_s is None else args.patrulla_min_marca_s,
        max_total_s=DEFAULT_PATROL_MAX_TOTAL_S if args.patrulla_max_s is None else args.patrulla_max_s,
        resume_delay_s=DEFAULT_PATROL_RESUME_DELAY_S if args.patrulla_pausa_s is None else args.patrulla_pausa_s,
        station_prefix=_station_prefix(args.estacion))


def _check_patrol(args: argparse.Namespace) -> str | None:
    used = [flag for attribute, flag in PATROL_OPTIONS if getattr(args, attribute) not in (None, False)]
    if args.patrulla is None:
        if used:
            print(f"{', '.join(used)} exige --patrulla N", file=sys.stderr, flush=True)
            return "PATROL_OPTIONS_REQUIRE_PATROL"
        return None
    if args.modo != "linea":
        print("--patrulla solo se admite con --modo linea", file=sys.stderr, flush=True)
        return "PATROL_REQUIRES_LINE_MODE"
    if args.estacion_por_obstaculo is not None:
        print("--patrulla no se combina con --estacion-por-obstaculo", file=sys.stderr, flush=True)
        return "PATROL_INCOMPATIBLE_WITH_STATION_BY_OBSTACLE"
    try:
        _patrol_config(args)
    except ValueError as error:
        print(f"--patrulla: configuración inválida: {str(error)[:120]}", file=sys.stderr, flush=True)
        return "PATROL_CONFIG_INVALID"
    return None


def _check_line_tuning(args: argparse.Namespace) -> str | None:
    used = [flag for attribute, flag in LINE_TUNING_OPTIONS
            if getattr(args, attribute, None) is not None and getattr(args, attribute) is not False]
    if used and args.modo != "linea":
        print(f"{', '.join(used)} solo se admiten con --modo linea", file=sys.stderr, flush=True)
        return "LINE_TUNING_REQUIRES_LINE_MODE"
    if args.recuperar_linea_s is not None and not args.recuperar_linea:
        print("--recuperar-linea-s exige --recuperar-linea", file=sys.stderr, flush=True)
        return "RECOVER_LINE_S_REQUIRES_RECOVER_LINE"
    if getattr(args, "linea_settle_s", None) is not None and not getattr(args, "linea_marcha_atras", False):
        print("--linea-settle-s exige --linea-marcha-atras", file=sys.stderr, flush=True)
        return "LINEA_SETTLE_REQUIRES_MARCHA_ATRAS"
    if getattr(args, "linea_pasos_check_s", None) is not None and getattr(args, "linea_pasos", None) is None:
        print("--linea-pasos-check-s exige --linea-pasos", file=sys.stderr, flush=True)
        return "LINEA_PASOS_CHECK_REQUIRES_PASOS"
    if getattr(args, "linea_marcha_atras_s", None) is not None and not getattr(args, "linea_marcha_atras", False):
        print("--linea-marcha-atras-s exige --linea-marcha-atras", file=sys.stderr, flush=True)
        return "LINEA_MARCHA_ATRAS_S_REQUIRES_FLAG"
    if args.recuperar_linea and args.duracion_s > MAX_DURATION_S:
        print(f"--recuperar-linea no admite --duracion-s > {MAX_DURATION_S:g}", file=sys.stderr, flush=True)
        return f"RECOVER_LINE_MAX_DURATION_{MAX_DURATION_S:g}_S"
    minimum = getattr(args, "bahia_min_marcha_s", None) or 0.0
    if minimum and (args.duracion_s <= minimum or getattr(args, "patrulla", None) is not None):
        print("--bahia-min-marcha-s debe ser menor que --duracion-s y se usa en línea sin patrulla",
              file=sys.stderr, flush=True)
        return "STATION_MIN_DRIVE_INVALID"
    if getattr(args, "bahia_modo", None) == "cruce" and getattr(args, "patrulla", None) is not None:
        print("--bahia-modo cruce no se admite con --patrulla (la patrulla usa marcas)", file=sys.stderr, flush=True)
        return "STATION_CROSS_NOT_WITH_PATROL"
    return None


ODOMETRY_FILE_NAME = "velocidad_robot.txt"


def _add_odometry_options(p: argparse.ArgumentParser) -> None:
    g = p.add_argument_group("odometría", "posición ESTIMADA en cm (sin encoders: la deriva crece con el recorrido)")
    g.add_argument("--odometria", action="store_true",
                   help="estima distancia recorrida y posición x/y con la velocidad y la dirección mandadas")
    g.add_argument("--velocidad-cm-s", type=_bounded(0.5, 100), default=None, metavar="V",
                   help="calibración medida: cm/s reales a la velocidad de --a-velocidad (escalado lineal)")
    g.add_argument("--a-velocidad", type=_bounded(0.05, 1.0), default=0.3, metavar="S",
                   help="velocidad (fracción 0,05-1) a la que se midió --velocidad-cm-s (por defecto 0,3)")
    g.add_argument("--odometria-calibracion", type=Path, default=None, metavar="RUTA",
                   help="fichero de scripts/calibrar_velocidad.sh (cm/s al 30 %%); sin él ni --velocidad-cm-s se "
                        "busca datos/velocidad_robot.txt o ./velocidad_robot.txt y, si no, se usa una estimación")


def _check_odometry(args: argparse.Namespace) -> str | None:
    used = [flag for flag, active in (("--velocidad-cm-s", args.velocidad_cm_s is not None),
                                      ("--odometria-calibracion", args.odometria_calibracion is not None)) if active]
    if used and not args.odometria:
        print(f"{', '.join(used)} exige --odometria", file=sys.stderr, flush=True)
        return "ODOMETRY_OPTIONS_REQUIRE_ODOMETRIA"
    if len(used) == 2:
        print("--velocidad-cm-s y --odometria-calibracion son excluyentes", file=sys.stderr, flush=True)
        return "ODOMETRY_CALIBRATION_AMBIGUOUS"
    if args.a_velocidad != 0.3 and args.velocidad_cm_s is None:
        print("--a-velocidad solo tiene sentido con --velocidad-cm-s", file=sys.stderr, flush=True)
        return "A_VELOCIDAD_REQUIRES_VELOCIDAD_CM_S"
    if args.odometria_calibracion is not None:
        from robotica.odometry_tracker import read_calibration_file

        try:
            read_calibration_file(args.odometria_calibracion)
        except ValueError as error:
            print(str(error), file=sys.stderr, flush=True)
            return "ODOMETRY_CALIBRATION_INVALID"
    return None


def _odometry_calibration(args: argparse.Namespace) -> tuple[Any, str]:
    """(modelo cm/s, texto de origen). Simulado: la velocidad simulada real; si no, medida o estimada."""
    from robotica.odometry_tracker import (DEFAULT_REFERENCE_CM_S, DEFAULT_REFERENCE_SPEED, LinearCalibration,
                                           read_calibration_file)

    if args.simulado:
        full_speed = args.sim_cm_s * args.sim_acelerar
        return (lambda speed: speed * full_speed), f"simulada ({full_speed:g} cm/s a velocidad 1,0)"
    if args.velocidad_cm_s is not None:
        return (LinearCalibration(args.velocidad_cm_s, args.a_velocidad),
                f"medida ({args.velocidad_cm_s:g} cm/s a {args.a_velocidad:g})")
    candidates = ([args.odometria_calibracion] if args.odometria_calibracion is not None
                  else [Path("datos") / ODOMETRY_FILE_NAME, Path(ODOMETRY_FILE_NAME)])
    for path in candidates:
        if path.is_file():
            try:
                value = read_calibration_file(path)
            except ValueError:
                continue
            return LinearCalibration(value, 0.3), f"medida en {path} ({value:g} cm/s a 0,3)"
    return (LinearCalibration(DEFAULT_REFERENCE_CM_S, DEFAULT_REFERENCE_SPEED),
            f"ESTIMACIÓN SIN MEDIR ({DEFAULT_REFERENCE_CM_S:g} cm/s a 0,3): calibrar con scripts/calibrar_velocidad.sh")


def _build_odometry(args: argparse.Namespace) -> Any:
    """OdometryTracker listo para ``hooks.odometry`` o None sin --odometria."""
    if not args.odometria:
        return None
    from robotica.odometry_tracker import OdometryTracker

    model, origin = _odometry_calibration(args)
    _log(f"ODOMETRÍA estimada (sin encoders, la deriva crece): velocidad {origin}")
    return OdometryTracker(cm_per_s_at_speed=model, monotonic=time.monotonic)


def _add_simulation_options(p: argparse.ArgumentParser) -> None:
    g = p.add_argument_group("simulación", "--simulado: ensayo sin robot (no importa robot_hat ni toca GPIO)")
    g.add_argument("--simulado", action="store_true",
                   help="usa un mundo simulado en vez del hardware; no exige supervisor ni confirmaciones físicas")
    g.add_argument("--sim-cm-s", type=_bounded(5, 200), default=25.0, metavar="CM_S",
                   help="cm/s del robot simulado a velocidad 1,0 (25 => ~7,5 cm/s al 30 %%)")
    g.add_argument("--sim-rampa-cm", type=_bounded(0, 400), default=0.0, metavar="CM",
                   help="pie de una rampa simulada (0 = sin rampa); por debajo del 40 %% no se sube")
    g.add_argument("--sim-caja-cm", type=_bounded(0, 400), default=100.0, metavar="CM",
                   help="distancia de la caja delante de la salida (0 = sin caja)")
    g.add_argument("--sim-pared-cm", type=_bounded(0, 400), default=None, metavar="CM",
                   help="distancia de la pared (0 = sin pared; por defecto 250, o detrás del final de la "
                        "pista en patrulla)")
    g.add_argument("--sim-retirar-caja-s", type=_bounded(0, 600), default=None, metavar="S",
                   help="la caja desaparece S s después de que el robot se pare ante ella")
    g.add_argument("--sim-acelerar", type=_bounded(1, 10), default=1.0, metavar="F",
                   help="multiplica la velocidad del robot simulado (1-10); el reloj sigue siendo real")
    g.add_argument("--sim-fotos", type=Path, metavar="DIR",
                   help="carpeta con subcarpetas limpio/ y residuo/ con JPEG reales para las fotos")
    g.add_argument("--sim-residuo", choices=("si", "no"), default="no",
                   help="la cámara simulada muestra residuo (si) o la bahía limpia (no)")
    g.add_argument("--sim-ia", choices=("ok", "incidencia", "alterna", "oscura"), default=None,
                   help="resultado de la IA simulada (por defecto, según --sim-residuo); "
                        "alterna: OK, INCIDENCIA, OK... por ronda; oscura: sin luz (IMAGEN_OSCURA)")
    g.add_argument("--sim-semilla", type=int, default=1, help="semilla del ruido simulado")
    add_floor_sim_options(g, _bounded)


# Límite de recorrido: 30 s (≈2 m a ~7 cm/s) en recta; en modo línea la pista del reto
# (2–2,5 m con curva y paradas ante el bloque) necesita más, y la propia línea acota el
# recorrido (sin línea >0,5 s el robot se bloquea).
MAX_DURATION_S = 30.0
MAX_DURATION_LINE_S = 3600.0  # 16 dic: sin límite práctico; que tarde lo que tenga que tardar


def _validate(args: argparse.Namespace) -> str | None:
    if getattr(args, "referencia_suelo", None):
        if not args.modelo_dir:
            return "FLOOR_REFERENCE_NEEDS_MODEL_DIR"
        from robotica.floor_reference import FloorReferenceError, load_reference

        try:
            load_reference(args.referencia_suelo)
        except FloorReferenceError as error:
            print(f"Referencia de suelo no válida: {error}", file=sys.stderr)
            return "FLOOR_REFERENCE_INVALID"
    if not args.simulado and not all((args.cableado_verificado, args.zona_despejada_confirmada,
                                      args.interruptor_hat_accesible, args.avance_fisico_supervisado)):
        return "SUPERVISED_PHYSICAL_CONFIRMATION_REQUIRED"
    if args.duracion_s > MAX_DURATION_S and args.modo != "linea":
        return f"DURATION_MAX_{MAX_DURATION_S:g}_S_EXCEPT_LINE_MODE"
    if args.modo in ("sortear", "linea") and not args.servo_verificado:
        return f"{args.modo.upper()}_REQUIRES_VERIFIED_STEERING_SERVO"
    if args.estacion_por_obstaculo is not None and args.modo != "esperar":
        return "STATION_BY_OBSTACLE_REQUIRES_WAIT_MODE"
    if getattr(args, "sortear_obstaculos", False) and args.modo != "linea":
        return "AVOID_OBSTACLES_REQUIRES_LINE_MODE"
    if not getattr(args, "sortear_obstaculos", False) and any(
            getattr(args, name, None) is not None for name in ("sortear_lado", "sortear_giro_grados", "sortear_tiempos")):
        print("--sortear-lado/--sortear-giro-grados/--sortear-tiempos exigen --sortear-obstaculos", file=sys.stderr,
              flush=True)
        return "AVOID_OPTIONS_REQUIRE_AVOID_OBSTACLES"
    if args.exigir_estacion and args.estacion_por_obstaculo is None and args.modo != "linea":
        return "REQUIRE_STATION_NEEDS_STATION_SOURCE"
    problem = _check_ramp(args) or _check_continuous(args)
    if problem:
        return problem
    if args.rondas > 1 and not args.parada_teclado:
        return "RONDAS_REQUIRE_KEYBOARD"  # la confirmación de cada ronda nueva es la tecla R
    problem = _check_line_tuning(args) or _check_patrol(args) or _check_odometry(args) or check_floor(args)
    if problem:
        return problem
    if args.modo == "linea":
        problem = _check_line_setup(args)
        if problem:
            return problem
    if args.sin_supervisor_autorizado_por is not None and not is_valid_authorizer_name(
            args.sin_supervisor_autorizado_por):
        return "INVALID_AUTHORIZER_NAME"
    if not 1 <= args.panel_puerto <= 65535:
        return "INVALID_PANEL_PORT"
    token = os.environ.get(TOKEN_ENV, "")
    if len(token.strip()) < MIN_TOKEN_LENGTH:
        return f"{TOKEN_ENV}_MISSING_OR_SHORT"
    try:
        _autonomy(args)
    except ValueError:
        return "INCOHERENT_THRESHOLDS"
    problem = _check_forced_api_failure(args)
    if problem:
        return problem
    if args.api_externa:
        if args.modelo_dir is None and not args.simulado:
            return "API_REQUIRES_LOCAL_MODEL"  # el informe sale de la foto de la inspección
        problem = None if args.api_fallo_forzado else _check_api_config()
        if problem:
            return problem
    if args.modelo_dir is not None and not args.simulado:  # simulado: si no carga, se usa la IA simulada
        return _check_model(args.modelo_dir)
    return None


def _check_forced_api_failure(args: argparse.Namespace) -> str | None:
    if args.api_fallo_forzado is None:
        return None
    if not args.api_externa:
        return "API_FORCED_FAILURE_REQUIRES_API"
    # Sin supervisor SI se permite: el fallo forzado no toca el movimiento y el supervisor sigue
    # bloqueado hasta pasar el banco (incidente del 30-nov); sin esto no se podría ensayar H3-04.
    if args.rampa:
        return "API_FORCED_FAILURE_FORBIDDEN_WITH_REDUCED_SAFETY"
    return None


def _load_api_config():
    """ApiConfig del entorno; ValueError si es inválida, None si falta."""
    from robotica.external_client import load_api_config

    return load_api_config()


def _check_api_config() -> str | None:
    try:
        config = _load_api_config()
    except ValueError as error:
        # Los mensajes de load_api_config nunca contienen la clave.
        print(f"--api-externa: configuración inválida: {str(error)[:200]}. Revisa UAX_API_PROVIDER, "
              "UAX_API_MODEL y UAX_API_KEY (y UAX_API_URL si la usas)", file=sys.stderr, flush=True)
        return "API_CONFIG_INVALID"
    except ImportError:
        print("--api-externa: no se pudo cargar el cliente de la API", file=sys.stderr, flush=True)
        return "API_NOT_CONFIGURED"
    if config is None:
        missing = [name for name in ("UAX_API_PROVIDER", "UAX_API_MODEL", "UAX_API_KEY")
                   if not os.environ.get(name, "").strip()]
        print(f"--api-externa necesita UAX_API_PROVIDER, UAX_API_MODEL y UAX_API_KEY "
              f"(falta: {', '.join(missing) or 'configuración'})", file=sys.stderr, flush=True)
        return "API_NOT_CONFIGURED"
    return None


def _api_hooks(args: argparse.Namespace) -> dict:
    """send_report y log_api; la clave vive solo dentro de ApiConfig, nunca se imprime."""
    from functools import partial

    from robotica.external_client import (DEFAULT_TIMEOUT_S, ApiReportLog, cap_mission_timeout, forced_failure_sender,
                                          send_report)

    log = ApiReportLog(args.registro_api)
    if args.api_fallo_forzado:  # ensayo: sin configuración ni clave reales, sin red
        return {
            "send_report": forced_failure_sender(args.api_fallo_forzado, timeout_s=DEFAULT_TIMEOUT_S),
            "log_api": partial(log.record, provider="ensayo", model="fallo-forzado"),
            "api_timeout_s": DEFAULT_TIMEOUT_S,
        }
    config = cap_mission_timeout(_load_api_config(), _log)
    return {
        "send_report": partial(send_report, config=config),
        "log_api": partial(log.record, provider=config.provider, model=config.model),
        "api_timeout_s": config.timeout_s,
    }


def _check_model(model_dir: Path) -> str | None:
    """Carga el modelo antes de arrancar: un error se ve ahora, no al final de la misión."""
    from robotica.local_inference import load_classifier

    try:
        load_classifier(model_dir)
    except Exception as error:
        detail = f"{type(error).__name__}: {str(error)[:80]}"
        print(f"Modelo no cargable: {detail} (¿UAX_PYTHON=~/uax-venv/bin/python? ¿models/model.tflite?)",
              file=sys.stderr, flush=True)
        return f"LOCAL_MODEL_NOT_LOADABLE:{detail}"
    return None


def _gray_channels(args: argparse.Namespace) -> tuple[str, str, str]:
    channels = tuple(part.strip().upper() for part in args.grises.split(","))
    if len(channels) != 3 or len(set(channels)) != 3 or not all(re.fullmatch(r"A[0-7]", c) for c in channels):
        raise ValueError("--grises debe ser tres canales distintos A0-A7, p. ej. A0,A1,A2")
    return channels  # type: ignore[return-value]


def _check_line_setup(args: argparse.Namespace) -> str | None:
    """Calibración y canales válidos antes de construir nada de hardware."""
    from robotica.grayscale_calibration import load_calibration
    from robotica.line_follow import LineFollowPolicy

    try:
        _gray_channels(args)
    except ValueError:
        return "INVALID_GRAYSCALE_CHANNELS"
    try:
        calibration = _line_calibration(args, load_calibration)
    except Exception as error:
        return f"GRAYSCALE_CALIBRATION_INVALID:{type(error).__name__}"
    try:
        LineFollowPolicy(calibration, _line_follow_config(args))
    except ValueError as error:
        if _station_mode_name(args) == "marca" and not calibration.has_mark:
            print("--bahia-modo marca necesita calibrar con --con-marca; con una banda negra transversal "
                  "usa --bahia-modo cruce", file=sys.stderr, flush=True)
            return "STATION_MARK_REQUIRES_MARK_CALIBRATION"
        return f"GRAYSCALE_CALIBRATION_INVALID:{type(error).__name__}"
    # Calibrar con unos canales y leer otros invertiría la dirección.
    if tuple(c.channel.upper() for c in calibration.channels) != _gray_channels(args):
        return "GRAYSCALE_CHANNELS_MISMATCH"
    if getattr(args, "patrulla", None) is not None and not calibration.has_mark:
        print("--patrulla necesita una calibración con la marca de estación (calibrate_grayscale.sh)",
              file=sys.stderr, flush=True)
        return "PATROL_REQUIRES_MARK_CALIBRATION"
    return None


def _line_calibration(args: argparse.Namespace, load_calibration):
    """Calibración de grises de la misión; con --linea-solo-negro, centrada en el negro de la cinta."""
    from robotica.grayscale_calibration import focus_on_black

    calibration = load_calibration(args.calibracion_grises)
    fraction = getattr(args, "linea_solo_negro", None)
    return focus_on_black(calibration, fraction) if fraction is not None else calibration


def _line_policy_factory(args: argparse.Namespace):
    from robotica.grayscale_calibration import load_calibration
    from robotica.line_drive import LineDrivePolicy
    from robotica.line_follow import LineFollowPolicy

    calibration = _line_calibration(args, load_calibration)
    config = _line_follow_config(args)
    recover_s = (args.recuperar_linea_s or DEFAULT_RECOVER_LINE_S) if args.recuperar_linea else 0.0
    minimum = getattr(args, "bahia_min_marcha_s", None) or 0.0
    marcha_atras = bool(getattr(args, "linea_marcha_atras", False))
    reverse_s = (getattr(args, "linea_marcha_atras_s", None) or DEFAULT_REVERSE_SEARCH_S) if marcha_atras else 0.0
    settle_arg = getattr(args, "linea_settle_s", None)
    reverse_settle = (DEFAULT_REVERSE_SETTLE_S if settle_arg is None else float(settle_arg)) if marcha_atras else 0.0
    guide = bool(getattr(args, "linea_guia", False))
    if guide:  # la guía: marcha atrás en cuanto la pierde (a pulsos, sin asentamientos) hasta verla en otro sensor
        reverse_s = getattr(args, "linea_marcha_atras_s", None) or GUIDE_REVERSE_S
        reverse_settle = GUIDE_SEARCH_SETTLE_S
    step_move = float(getattr(args, "linea_pasos", None) or 0.0)
    step_check = float(getattr(args, "linea_pasos_check_s", None) or DEFAULT_STEP_CHECK_S) if step_move else 0.0
    return lambda speed=None: LineDrivePolicy(
        _autonomy_for_speed(args, speed), LineFollowPolicy(calibration, config), recover_s,
        min_station_drive_s=minimum, reverse_search_s=reverse_s, reverse_settle_s=reverse_settle,
        step_move_s=step_move, step_check_s=step_check, reverse_until_moved=guide, alternate_search_side=guide, unlimited_search=guide,
        reverse_speed=getattr(args, "linea_marcha_atras_vel", None) or (GUIDE_REVERSE_SPEED if guide else 0.2))


def _recto_policy_factory(args: argparse.Namespace):
    """Modo RECTO: avanza recto y para ante obstáculos (política ESPERAR); la velocidad del panel cuenta."""
    from robotica.autonomy import AutonomyPolicy

    return lambda speed=None: AutonomyPolicy(replace(_autonomy_for_speed(args, speed), mode=DriveMode.ESPERAR,
                                                     approach_to_stop=True))


def _sortear_policy_factory(args: argparse.Namespace):
    """Modo SORTEAR: recto; rodea lo que tiene delante con el ultrasonido y, si se encaja, retrocede y reintenta."""
    from robotica.avoid_drive import SortearDrive, sortear_config

    return lambda speed=None: SortearDrive(sortear_config(_autonomy_for_speed(args, speed)))


def _ramp_policy_factory(args: argparse.Namespace, ramp: Any):
    from robotica.autonomy import AutonomyPolicy
    from robotica.ramp import RampAssist

    return lambda speed=None: RampAssist(
        AutonomyPolicy(replace(_autonomy_for_speed(args, speed), mode=DriveMode.ESPERAR)), ramp)


def _mode_policy_factories(args: argparse.Namespace, ramp: Any) -> dict[str, Any]:
    """Fábricas de los modos de la misión continua; LINEA solo si hay calibración y dirección verificada."""
    factories: dict[str, Any] = {"RECTO": _recto_policy_factory(args), "SORTEAR": _sortear_policy_factory(args)}
    if ramp is not None:
        factories["RAMPA"] = _ramp_policy_factory(args, ramp)
    if args.modo == "linea":
        factories["LINEA"] = _line_policy_factory(args)
    elif args.servo_verificado and _check_line_setup(args) is None:
        factories["LINEA"] = _line_policy_factory(args)
    else:
        _log("AVISO: modo LINEA no disponible en el panel (sin --servo-verificado o calibración de grises válida)")
    return factories


def _avoid_config(args: argparse.Namespace):
    from robotica.avoid_maneuver import DEFAULT_STEER_DEG, DEFAULT_TIMES_S, SIDE_RIGHT, SIDE_LEFT, AvoidConfig

    times = getattr(args, "sortear_tiempos", None) or DEFAULT_TIMES_S
    giro = getattr(args, "sortear_giro_grados", None)
    return AvoidConfig(side=SIDE_RIGHT if getattr(args, "sortear_lado", None) == "derecha" else SIDE_LEFT,
                       steer_deg=DEFAULT_STEER_DEG if giro is None else giro,
                       exit_s=times[0], parallel_s=times[1], return_max_s=times[2])


def _avoid_policy_factory(args: argparse.Namespace):
    """Fábrica de la política de sorteo (solo modo línea con --sortear-obstaculos); None si no está habilitado."""
    if args.modo != "linea" or not getattr(args, "sortear_obstaculos", False):
        return None
    from robotica.avoid_maneuver import AvoidManeuverPolicy
    from robotica.grayscale_calibration import load_calibration
    from robotica.line_drive import LineDrivePolicy
    from robotica.line_follow import LineFollowPolicy

    autonomy = _autonomy(args)
    config = _avoid_config(args)
    # Misma clasificación suelo/línea/marca que el seguimiento (la política solo la consulta, no la mueve).
    classifier = LineDrivePolicy(autonomy, LineFollowPolicy(_line_calibration(args, load_calibration),
                                                            _line_follow_config(args))).classify_gray
    return lambda: AvoidManeuverPolicy(config, stop_cm=autonomy.stop_cm, avoid_speed=autonomy.avoid_speed,
                                       classify_gray=classifier)


def _line_follow_config(args: argparse.Namespace):
    from dataclasses import replace

    from robotica.line_follow import LineFollowConfig, StationMode

    changes = {name: value for name, value in (("kp_deg", args.linea_kp), ("kd_deg_s", args.linea_kd))
               if value is not None}
    lost = getattr(args, "linea_perdida_max_s", None)
    changes["max_lost_s"] = DEFAULT_LINE_LOST_MAX_S if lost is None else lost
    all_line = getattr(args, "linea_tres_max_s", None)
    if all_line is not None:
        changes["max_all_line_s"] = all_line
    lock = getattr(args, "linea_maniobra_curva", None)
    changes["curve_lock_error"] = DEFAULT_CURVE_LOCK_ERROR if lock is None else lock
    guide = bool(getattr(args, "linea_guia", False))
    if guide:
        changes["guide_steer"] = True
        if lost is None:
            changes["max_lost_s"] = GUIDE_LOST_S
        if all_line is None:
            changes["max_all_line_s"] = GUIDE_ALL_LINE_S  # levantado: los tres ven "negro"; para enseguida
    elif getattr(args, "linea_barrido", False):
        changes["lost_sweep"] = True
    curve_factor = getattr(args, "linea_factor_curva", None)
    if curve_factor is not None:
        changes["min_speed_factor"] = curve_factor
    changes["station_mode"] = StationMode(STATION_MODES[_station_mode_name(args)])
    changes["station_confirm_s"] = _station_confirm_s(args)
    return replace(LineFollowConfig(), **changes)


def _station_mode_name(args: argparse.Namespace) -> str:
    return getattr(args, "bahia_modo", None) or DEFAULT_STATION_MODE


def _station_confirm_s(args: argparse.Namespace) -> float:
    value = getattr(args, "bahia_confirmacion_s", None)
    return DEFAULT_STATION_CONFIRM_S if value is None else value


def _gray_reader(args: argparse.Namespace):
    return bounded(_raw_gray_reader(args), SENSOR_READ_TIMEOUT_S, first_timeout_s=SENSOR_FIRST_READ_TIMEOUT_S)


def _raw_gray_reader(args: argparse.Namespace):
    from robotica.contracts import ObservationQuality
    from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, SensorBinding
    from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, adc_key
    from robotica.sensor_ids import GRAYSCALE_CENTER, GRAYSCALE_LEFT, GRAYSCALE_RIGHT

    ids = (GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT)
    bindings = [SensorBinding(sensor_id, adc_key(channel), "adc_raw", True)
                for sensor_id, channel in zip(ids, _gray_channels(args))]
    reader = ReadOnlyHardwareSensorReader(RobotHatV4ReadOnlyBackend(), bindings,
                                          clock=lambda: datetime.now(timezone.utc))

    def read() -> tuple:
        values = []
        for sensor_id in ids:
            observation = reader.read(sensor_id)
            valid = observation.quality is ObservationQuality.VALID and observation.value is not None
            values.append(float(observation.value) if valid else None)
        return tuple(values)
    return read


def _without_supervisor(args: argparse.Namespace) -> bool:
    return args.sin_supervisor_autorizado_por is not None


AUTHORIZER_NAME_PATTERN = r"[^\W\d_][\w .'-]{1,40}"


def is_valid_authorizer_name(name: object) -> bool:
    """Nombre de quien autoriza desactivar una protección (el mismo criterio en misión y búsqueda)."""
    return isinstance(name, str) and re.fullmatch(AUTHORIZER_NAME_PATTERN, name.strip()) is not None


def _check_ramp(args: argparse.Namespace) -> str | None:
    if not args.rampa:
        return None
    if args.modo != "esperar":
        return "RAMP_REQUIRES_WAIT_MODE"  # recto y parando ante obstáculos; no en sortear ni línea
    if args.estacion_por_obstaculo is not None and args.estacion_por_obstaculo < 10:
        return "RAMP_NEEDS_STATION_BY_OBSTACLE_AT_LEAST_10_S"  # tiempo para confirmar la rampa
    if not args.simulado and not args.rampa_probada_en_banco:
        return "RAMP_REQUIRES_BENCH_TEST"  # ver «Modo rampa» en el README
    return None


def _check_continuous(args: argparse.Namespace) -> str | None:
    if not getattr(args, "mision_continua", False):
        return None
    if args.modo not in ("linea", "esperar"):
        return "CONTINUOUS_REQUIRES_LINE_OR_WAIT_MODE"
    if getattr(args, "patrulla", None) is not None:
        return "CONTINUOUS_INCOMPATIBLE_WITH_PATROL"
    if args.rondas > 1:
        return "CONTINUOUS_INCOMPATIBLE_WITH_ROUNDS"  # REINICIAR hace de ronda nueva
    return None


def _ramp_config(args: argparse.Namespace):
    if not getattr(args, "rampa", False):
        return None
    from robotica.ramp import RampConfig

    return RampConfig(speed=args.rampa_potencia, max_s=args.rampa_max_s, stop_cm=args.rampa_parada_cm)


def _mode_ramp_config(args: argparse.Namespace):
    """Rampa del modo RAMPA de la misión continua: la de --rampa o, probada en banco (o simulada), la de por defecto."""
    if not getattr(args, "mision_continua", False):
        return _ramp_config(args)
    station = getattr(args, "estacion_por_obstaculo", None)
    if station is not None and station < 10 and not getattr(args, "rampa", False):
        return None  # la rampa exige >= 10 s de espera ante algo para confirmarla
    if getattr(args, "rampa", False) or args.simulado or getattr(args, "rampa_probada_en_banco", False):
        from robotica.ramp import RampConfig

        return RampConfig(speed=args.rampa_potencia, max_s=args.rampa_max_s, stop_cm=args.rampa_parada_cm)
    return None


BASE_STOP_CM = 25.0
STOP_CM_PER_SPEED = 75.0  # +7,5 cm por cada 0,10 por encima de 0,30 (0,70 → 55 cm); sin medir aún


def stop_distance_cm(speed: float, explicit: float | None) -> float:
    """Umbral de parada: el indicado o, si no, 25 cm a 0,30 y más a mayor velocidad."""
    if explicit is not None:
        return float(explicit)
    return round(BASE_STOP_CM + max(0.0, speed - DEFAULT_SPEED) * STOP_CM_PER_SPEED, 1)


def _min_confidence(args: argparse.Namespace) -> float:
    """Umbral de confianza efectivo (única fuente): explícito, umbral_validado del modelo o 0,7."""
    return resolve_min_confidence(args.confianza_minima, args.modelo_dir)[0]


def _autonomy_for_speed(args: argparse.Namespace, speed: float | None) -> AutonomyConfig:
    """Configuración para una velocidad del panel: el umbral de parada sube con ella y NUNCA baja del de arranque."""
    base = _autonomy(args)
    if speed is None:
        return base
    faster = _autonomy(args, cruise_override=speed)
    return faster if faster.stop_cm > base.stop_cm else replace(base, cruise_speed=speed)


def _autonomy(args: argparse.Namespace, cruise_override: float | None = None) -> AutonomyConfig:
    line_speed = getattr(args, "linea_velocidad", None) if args.modo == "linea" else None
    cruise = cruise_override or (line_speed if line_speed is not None else args.velocidad)
    stop_cm = stop_distance_cm(cruise, args.umbral_parada_cm)
    # La vía libre debe quedar por encima del umbral de parada y del de esquiva.
    # Solo se ajustan solos si el umbral de parada es automático; uno explícito incoherente se rechaza.
    avoid_cm, clear_cm = args.umbral_esquiva_cm, args.umbral_libre_cm
    if args.umbral_parada_cm is None:
        avoid_cm = max(avoid_cm, stop_cm + 5.0)
        clear_cm = max(clear_cm, avoid_cm + 15.0)
    return AutonomyConfig(
        mode={"sortear": DriveMode.SORTEAR, "linea": DriveMode.LINEA}.get(args.modo, DriveMode.ESPERAR),
        stop_cm=stop_cm, avoid_cm=avoid_cm, clear_cm=clear_cm,
        cruise_speed=cruise, avoid_speed=args.velocidad, clear_confirm_s=(args.via_libre_s if args.via_libre_s is not None
                                                                 else LINE_CLEAR_CONFIRM_S if args.modo == "linea"
                                                                 else DEFAULT_CLEAR_CONFIRM_S),
        avoid_side="LEFT" if args.lado_esquiva == "izquierda" else "RIGHT",
        avoid_steer_deg=args.angulo_esquiva,
        # Misión: sensor inválido = parada en el mismo ciclo; en línea se toleran huecos breves (--max-ciego-s).
        max_blind_s=_line_option(args, "max_ciego_s", DEFAULT_LINE_MAX_BLIND_S, 0.0),
    )


def _line_option(args: argparse.Namespace, name: str, line_default: float, other_default: float) -> float:
    """Valor de un flag del modo línea: el indicado, su valor por defecto en línea o el del resto de modos."""
    if args.modo != "linea":
        return other_default
    value = getattr(args, name, None)
    return line_default if value is None else float(value)


def _max_obstacle_hold_s(args: argparse.Namespace) -> float:
    value = getattr(args, "max_espera_obstaculo_s", None)
    return DEFAULT_MAX_OBSTACLE_HOLD_S if value is None else float(value)


class _SystemdNotifier:
    """sd_notify mínimo: READY=1 al arrancar y WATCHDOG=1 en cada ciclo."""

    def __init__(self) -> None:
        address = os.environ.get("NOTIFY_SOCKET", "")
        self._address = ("\0" + address[1:]) if address.startswith("@") else address

    def send(self, message: str) -> None:
        if not self._address or not hasattr(socket, "AF_UNIX"):
            return
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
                sock.sendto(message.encode("ascii"), self._address)
        except OSError:
            pass


def _log(text: str) -> None:
    stamp = datetime.now(timezone.utc).strftime("%H:%M:%S.%f")[:-3]
    print(f"[{stamp}] {text}", file=sys.stderr, flush=True)


BATTERY_READ_TIMEOUT_S = 0.5
BATTERY_MIN_PLAUSIBLE_V = 5.0  # batería 2S del PiCar-X: fuera de 5,0-9,0 V se descarta
BATTERY_MAX_PLAUSIBLE_V = 9.0


def _battery_reader(log=_log):
    """Lectura perezosa de la tensión de la batería; None si no se puede (se avisa una sola vez)."""
    state: dict[str, Any] = {"fn": None, "resolved": False, "warned": False}

    def warn(text: str) -> None:
        if not state["warned"]:
            state["warned"] = True
            log(text)

    def resolve():
        for module_name in ("robot_hat.utils", "robot_hat"):
            try:
                module = __import__(module_name, fromlist=["get_battery_voltage"])
                function = getattr(module, "get_battery_voltage", None)
            except Exception:
                continue
            if callable(function):
                return function
        return None

    def read() -> float | None:
        if not state["resolved"]:
            state["resolved"], state["fn"] = True, resolve()
            if state["fn"] is None:
                warn("batería: robot_hat no ofrece get_battery_voltage; no se mostrará la tensión")
        if state["fn"] is None:
            return None
        # La lectura (I2C) se hace con el robot parado, pero si robot_hat se colgara
        # bloquearía la espera de INICIO: se limita a BATTERY_READ_TIMEOUT_S y, si
        # vence, la lectura de batería se desactiva para el resto de la ejecución.
        box: dict[str, Any] = {}

        def call() -> None:
            try:
                # robot-hat 2.5.x marca get_battery_voltage como obsoleta (DeprecationWarning):
                # funciona igual; se silencia para no confundir en la terminal.
                with warnings.catch_warnings():
                    warnings.simplefilter("ignore", DeprecationWarning)
                    box["value"] = float(state["fn"]())
            except Exception as error:  # noqa: BLE001 - se informa una vez
                box["error"] = error

        worker = threading.Thread(target=call, name="bateria", daemon=True)
        worker.start()
        worker.join(BATTERY_READ_TIMEOUT_S)
        if worker.is_alive():
            state["fn"] = None
            warn("batería: la lectura no respondió a tiempo; se desactiva la lectura de batería")
            return None
        if "error" in box:
            warn(f"batería: lectura fallida ({type(box['error']).__name__}); no se mostrará la tensión")
            return None
        value = box.get("value")
        if value is None or not BATTERY_MIN_PLAUSIBLE_V <= value <= BATTERY_MAX_PLAUSIBLE_V:
            # NaN también cae aquí. 0,0 V = MCU de la HAT en reset: no es una lectura.
            return None
        return value
    return read


def _build_hooks(args: argparse.Namespace, notifier: _SystemdNotifier) -> tuple[MissionHooks, Any]:
    if getattr(args, "simulado", False):
        return _build_simulated_hooks(args, notifier)
    from robotica.heartbeat import HeartbeatWriter, default_run_dir
    from robotica.supervisor_link import check_supervisor

    run_dir = args.run_dir or default_run_dir()
    control = HeartbeatWriter("control", run_dir=run_dir, mode="mision")
    panel_beat = HeartbeatWriter("panel", run_dir=run_dir)

    def supervisor_ready() -> tuple[bool, str]:
        state = check_supervisor(run_dir)
        return state.ready, state.reason

    def set_armed(armed: bool) -> None:
        ok = (control.arm if armed else control.disarm)()
        if ok:
            return
        if armed and not _without_supervisor(args):
            # Sin "armed" el supervisor no vigilaría la marcha: no se arranca.
            raise RuntimeError("ARM_FAILED")
        _log(f"aviso: no se pudo {'armar' if armed else 'desarmar'} (directorio de latidos)")

    hooks = MissionHooks(
        read_distance=_distance_reader(args), drive=_motion(args), steering=_steering(args),
        beat_control=control.beat, set_armed=set_armed, supervisor_ready=supervisor_ready,
        request_external_stop=external_stop_hook(run_dir),
        capture_photo=_photo_capturer(args.fotos_dir) if args.modelo_dir else None,
        classify=_classifier(args) if args.modelo_dir else None,
        classify_model=_model_classifier(args) if args.modelo_dir else None,
        check_light=_light_checker(args) if args.modelo_dir else None,
        station_photos=args.fotos_estacion, min_confidence=_min_confidence(args), model_version=model_version(args.modelo_dir),
        station_id=args.estacion,
        read_grayscale=_gray_reader(args) if args.modo == "linea" else None,
        **(_station_extras(args, pose=None) if args.modelo_dir else {}),
        **(_api_hooks(args) if args.api_externa and args.modelo_dir else {}),
        read_battery=_battery_reader(),
        notify_watchdog=lambda: notifier.send("WATCHDOG=1"), log=_log,
    )
    return hooks, panel_beat.beat


SIMULATION_AUTHORIZER = "SIMULACION"


REAL_RUN_DIR = "/run/uax-robot"


def _simulation_guard(args: argparse.Namespace) -> str | None:
    """La simulación no puede compartir latidos con el robot real ni leer su GPIO."""
    if args.run_dir is not None:
        given = Path(args.run_dir)
        for candidate in (given.as_posix(), given.resolve().as_posix()):
            if candidate == REAL_RUN_DIR or candidate.startswith(REAL_RUN_DIR + "/"):
                return "SIMULATION_CANNOT_USE_REAL_RUN_DIR"
    if getattr(args, "parada_boton_hat", False):
        return "SIMULATION_CANNOT_USE_HAT_BUTTON"
    return None


def _prepare_simulation(args: argparse.Namespace) -> Path:
    """Ajusta ``args`` para el modo simulado y crea el directorio de trabajo (latidos, fotos, registros).

    Sin hardware no hay nada que confirmar ni supervisor que exigir; las rutas por defecto
    (datos/...) se desvían al directorio de la simulación para no mezclar nada con las reales.
    """
    parser = _parser()
    base = Path(args.run_dir) if args.run_dir else Path(tempfile.mkdtemp(prefix="uax-sim-"))
    (base / "ctl").mkdir(parents=True, exist_ok=True)
    args.run_dir = base
    for attribute, name in (("fotos_dir", "fotos"), ("incidencias", "incidencias.jsonl"),
                            ("registro_api", "informes_api.jsonl"), ("telemetria_dir", "telemetria"),
                            ("informes_dir", "misiones")):
        if getattr(args, attribute) == parser.get_default(attribute):
            setattr(args, attribute, base / name)
    args.sin_supervisor_autorizado_por = args.sin_supervisor_autorizado_por or SIMULATION_AUTHORIZER
    args.servo_verificado = True  # la dirección simulada siempre responde
    if args.modo == "linea" and args.calibracion_grises == parser.get_default("calibracion_grises"):
        from robotica.simulation import write_sim_calibration

        args.calibracion_grises = base / "calibracion_grises_sim.json"
        write_sim_calibration(args.calibracion_grises, _gray_channels(args))
    return base


def _simulated_ia_mode(args: argparse.Namespace) -> str:
    return args.sim_ia or ("incidencia" if args.sim_residuo == "si" else "ok")


DEFAULT_SIM_WALL_CM = 250.0
SIM_PATROL_SPACING_CM = 45.0  # marcas más juntas que en la pista por defecto: todo cabe en el alcance (4 m)
SIM_PATROL_WALL_GAP_CM = 25.0  # pared detrás del final de la pista: el ultrasonido siempre ve algo
SIM_MAX_WALL_CM = 395.0


def _sim_track(args: argparse.Namespace) -> Any:
    """Pista simulada: None (la de siempre), banda negra estrecha en cruce o, en patrulla, recta con marcas."""
    if not getattr(args, "patrulla", None):
        if getattr(args, "modo", None) == "linea" and _station_mode_name(args) == "cruce":
            from robotica.simulation import Track
            return Track.cross_band()
        return None
    from robotica.simulation import Track
    from dataclasses import replace

    track = Track.patrol(args.patrulla, with_exit=args.patrulla_volver, spacing_cm=SIM_PATROL_SPACING_CM)
    return replace(track, arc_deg=0.0)


def _sim_wall_cm(args: argparse.Namespace, track: Any) -> float:
    """Pared simulada: la indicada; si no, detrás del final de la pista de patrulla, o 250 cm."""
    if args.sim_pared_cm is not None:
        return args.sim_pared_cm
    if track is None or not track.mark_along_cm:
        return DEFAULT_SIM_WALL_CM
    return min(SIM_MAX_WALL_CM, track.lead_cm + track.tail_cm + SIM_PATROL_WALL_GAP_CM)


def _build_simulated_hooks(args: argparse.Namespace, notifier: _SystemdNotifier) -> tuple[MissionHooks, Any]:
    """Mismos hooks que el modo real pero sobre el mundo simulado; no importa robot_hat."""
    from robotica.heartbeat import HeartbeatWriter
    from robotica.simulation import SimCamera, SimClassifier, SimConfig, SimWorld

    run_dir = args.run_dir
    control = HeartbeatWriter("control", run_dir=run_dir)
    panel_beat = HeartbeatWriter("panel", run_dir=run_dir)
    track = _sim_track(args)
    world = SimWorld(SimConfig(cm_s=args.sim_cm_s, box_cm=args.sim_caja_cm, wall_cm=_sim_wall_cm(args, track), ramp_cm=args.sim_rampa_cm,
                               remove_box_s=args.sim_retirar_caja_s, accelerate=args.sim_acelerar,
                               seed=args.sim_semilla, hole_at_cm=tuple(args.sim_hueco_cm or ()),
                               route_residue_at_cm=tuple(args.sim_residuo_ruta_cm or ()),
                               camera_fail_at_s=args.sim_fallo_camara_s), clock=time.monotonic, track=track)
    camera = SimCamera(args.fotos_dir, mode=_simulated_ia_mode(args), photos_per_round=args.fotos_estacion,
                       samples_dir=args.sim_fotos, seed=args.sim_semilla)
    if args.modelo_dir is not None and _check_model(args.modelo_dir) is None:
        classify = _classifier(args)
    else:
        if args.modelo_dir is not None:
            _log("simulación: el modelo real no se puede cargar aquí; se usa la IA simulada")
        classify = SimClassifier(seed=args.sim_semilla)

    def set_armed(armed: bool) -> None:
        if not (control.arm if armed else control.disarm)():
            _log(f"aviso: no se pudo {'armar' if armed else 'desarmar'} (directorio de latidos simulado)")

    def read_pose() -> dict:
        from robotica.track_map import Pose

        x, y = world.sensor_xy()
        return Pose(x, y, world.heading_deg, "simulacion").to_dict()

    hooks = MissionHooks(
        read_distance=world.read_distance, drive=world, steering=world, read_pose=read_pose,
        beat_control=control.beat, set_armed=set_armed, supervisor_ready=lambda: (True, "SIMULADO"),
        request_external_stop=external_stop_hook(run_dir),
        capture_photo=camera.capture, classify=classify, check_light=camera.check_light,
        station_photos=args.fotos_estacion, min_confidence=_min_confidence(args), model_version=model_version(args.modelo_dir),
        station_id=args.estacion,
        read_grayscale=world.read_grayscale if args.modo == "linea" else None,
        **_station_extras(args, pose=read_pose),
        **(_api_hooks(args) if args.api_externa else {}),
        read_battery=world.read_battery,
        notify_watchdog=lambda: notifier.send("WATCHDOG=1"), log=_log,
    )
    return hooks, panel_beat.beat


def _mark_simulated(bus: ControlBus) -> None:
    """Todo snapshot publicado lleva ``simulated: true`` (el panel muestra la banda de simulación)."""
    publish = bus.publish
    bus.publish = lambda snapshot: publish({**snapshot, "simulated": True})  # type: ignore[method-assign]
    bus.publish(bus.latest())


def external_stop_hook(run_dir: Path):
    """Hook de parada externa: ``confirmada`` indica que Python ya paró los motores."""
    def hook(reason: str, confirmada: bool = False) -> bool:
        from robotica.heartbeat import request_external_stop

        return request_external_stop(reason, run_dir=run_dir, confirmada=confirmada)
    return hook


def _distance_reader(args: argparse.Namespace):
    return bounded(_raw_distance_reader(args), SENSOR_READ_TIMEOUT_S, first_timeout_s=SENSOR_FIRST_READ_TIMEOUT_S)


def _raw_distance_reader(args: argparse.Namespace):
    from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, SensorBinding
    from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, ultrasonic_key
    from robotica.sensor_ids import ULTRASONIC_FRONT

    reader = ReadOnlyHardwareSensorReader(
        RobotHatV4ReadOnlyBackend(), [SensorBinding(ULTRASONIC_FRONT, ultrasonic_key(*args.ultrasonido), "cm", True)],
        clock=lambda: datetime.now(timezone.utc),
    )
    return lambda: reader.read(ULTRASONIC_FRONT)


def _motion(args: argparse.Namespace | None = None):
    from robotica.motion_music import build_motion_music
    from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend

    music = build_motion_music(getattr(args, "musica", None))
    return RobotHatV4MotionBackend(on_motion=music.set_moving if music else None)


def _install_last_resort(hooks: MissionHooks) -> None:
    """Parada de último recurso al salir del proceso (atexit): motores a 0 y dirección centrada."""
    from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend, install_last_resort_stop

    drive = getattr(hooks, "drive", None)
    if isinstance(drive, RobotHatV4MotionBackend):
        install_last_resort_stop(drive, getattr(hooks, "steering", None))


def _steering(args: argparse.Namespace):
    from robotica.steering_backend import NullSteering, RobotHatV4SteeringBackend

    if not args.servo_verificado:
        return NullSteering()
    return RobotHatV4SteeringBackend(channel=args.servo_direccion, offset_deg=args.offset_direccion,
                                     invert=args.invertir_direccion)


def _photo_capturer(folder: Path):
    from robotica.dataset_capture import capture_jpeg

    def capture() -> Path | None:
        folder.mkdir(parents=True, exist_ok=True)
        target = folder / f"mision-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%f}.jpg"
        try:
            capture_jpeg(target, *MISSION_PHOTO_RESOLUTION)
        except Exception as error:  # noqa: BLE001 - la inspección anota CAPTURE_ERROR:<tipo>: <causa>
            _log(f"captura fallida: {type(error).__name__}: {str(error)[:80]}")
            raise
        return target
    return capture


PROVIDER_CACHE_TTL_S = 2.0
PHOTO_MIN_AGE_S = 1.0
MAX_INCIDENT_LOG_BYTES = 2 * 1024 * 1024


def _telemetry_secrets() -> list[str]:
    """Valores que jamás deben llegar al registro de telemetría: token del panel y clave de la API."""
    values = (os.environ.get(TOKEN_ENV, ""), os.environ.get("UAX_API_KEY", ""))
    return [value.strip() for value in values if value and value.strip()]


def _latest_photo_provider(folder: Path, *, clock=time.time):
    """Última .jpg/.jpeg de ``folder``: sin symlinks, sin archivos recién escritos y con caché ~2 s."""
    lock = threading.Lock()
    cache: dict[str, Any] = {"at": None, "value": None}

    def scan(now: float) -> Path | None:
        best: tuple[float, Path] | None = None
        with os.scandir(folder) as entries:
            for entry in entries:
                if not entry.name.lower().endswith((".jpg", ".jpeg")):
                    continue
                if entry.is_symlink() or not entry.is_file(follow_symlinks=False):
                    continue
                mtime = entry.stat(follow_symlinks=False).st_mtime
                if now - mtime < PHOTO_MIN_AGE_S:
                    continue
                if best is None or mtime > best[0]:
                    best = (mtime, Path(entry.path))
        return best[1] if best else None

    def latest() -> Path | None:
        with lock:
            now = clock()
            if cache["at"] is not None and 0 <= now - cache["at"] < PROVIDER_CACHE_TTL_S:
                return cache["value"]
            try:
                value = scan(now)
            except OSError:
                value = None
            cache["at"], cache["value"] = now, value
            return value
    return latest


def _waste_map(args: argparse.Namespace):
    """Datos del mapa de residuos para el panel (/mapa): plano, incidencias, fotos y cierre."""
    from robotica.incident_log import IncidentLog
    from robotica.web_map import WasteMapSource

    track = _track(args)
    return WasteMapSource(
        track=track.to_dict() if track is not None else None,
        incidents=_recent_incidents_provider(args.incidencias, limit=MAP_MAX_INCIDENTS),
        photos_dir=args.fotos_dir,
        log=IncidentLog(args.incidencias),
    )


MAP_MAX_INCIDENTS = 200


def _recent_incidents_provider(path: Path, limit: int = 10, *, clock=time.monotonic):
    """Incidencias recientes con caché por (mtime, size) y TTL ~2 s; registros enormes se rechazan."""
    lock = threading.Lock()
    cache: dict[str, Any] = {"at": None, "sig": None, "value": []}

    def recent() -> list[dict]:
        from robotica.incident_log import IncidentLog

        with lock:
            now = clock()
            if cache["at"] is not None and 0 <= now - cache["at"] < PROVIDER_CACHE_TTL_S:
                return cache["value"]
            try:
                info = path.stat()
            except FileNotFoundError:
                info = None
            sig = (info.st_mtime_ns, info.st_size) if info else None
            if info is not None and info.st_size > MAX_INCIDENT_LOG_BYTES:
                raise ValueError("registro de incidencias demasiado grande")
            if sig is None or sig != cache["sig"]:
                cache["value"] = [item.to_dict() for item in IncidentLog(path).load().incidents[-limit:]]
                cache["sig"] = sig
            cache["at"] = now
            return cache["value"]
    return recent


def _track(args: argparse.Namespace):
    """Plano de la pista (--pista) o el del simulador; None si pista.json no es válido."""
    from robotica.track_map import default_track, load_track

    if getattr(args, "pista", None) is None:
        return default_track()
    try:
        return load_track(args.pista)
    except (OSError, ValueError) as error:
        _log(f"aviso: pista no válida ({type(error).__name__}: {str(error)[:80]}); el mapa no tendrá plano")
        return None


def _incident_logger(args: argparse.Namespace, pose):
    """IncidentLog.record con la posición: la estimada en directo o, si no hay, la de la bahía."""
    from robotica.incident_log import IncidentLog

    log = IncidentLog(args.incidencias)
    track = _track(args)

    def record(**fields):
        position = None
        if pose is not None:
            try:
                position = pose()
            except Exception:  # noqa: BLE001 - la posición es informativa
                position = None
        if position is None and track is not None:
            bay = track.bay_pose(str(fields.get("station_id")))
            position = bay.to_dict() if bay is not None else None
        return log.record(**fields, position=position)
    return record


def _station_extras(args: argparse.Namespace, pose=None) -> dict:
    """Registro de incidencias y preparación (sin envío) del informe externo."""
    from datetime import timedelta
    from functools import partial

    from robotica.external_report import build_report_request

    return {
        "log_incident": _incident_logger(args, pose),
        # La distancia válida más reciente puede tener unos segundos tras las fotos.
        "prepare_report": partial(build_report_request, mission_state="SAFE_STOPPED",
                                  max_distance_age=timedelta(seconds=30)),
    }


def _model_classifier(args: argparse.Namespace):
    """Modelo local a secas (sin referencia de suelo): lo usan las vistas distintas de FRENTE."""
    from robotica.local_inference import classify_photo

    def model(photo):
        return classify_photo(args.modelo_dir, photo, min_confidence=_min_confidence(args),
                              dark_threshold=args.umbral_oscuridad)

    return model


def _classifier(args: argparse.Namespace):
    model = _model_classifier(args)
    if not getattr(args, "referencia_suelo", None):
        return model
    from robotica.floor_reference import load_reference, score_image
    from robotica.local_inference import apply_floor_reference, floor_reference_failure

    reference = load_reference(args.referencia_suelo)  # ya validada en _validate

    def with_floor(photo):
        result = model(photo)
        try:
            floor = score_image(reference, photo)
        except Exception as error:
            print(f"AVISO: referencia de suelo no aplicada a {photo}: {type(error).__name__}", file=sys.stderr)
            return floor_reference_failure(result, error)
        return apply_floor_reference(result, floor, min_confidence=_min_confidence(args))

    return with_floor


LIGHT_CHECK_RESOLUTION = (640, 480)  # foto de prueba pequeña: solo se mide el brillo


def _light_checker(args: argparse.Namespace):
    """Foto de prueba en un temporal (no va a la carpeta de evidencias ni al panel); solo avisa."""
    from robotica.dataset_capture import capture_jpeg
    from robotica.image_brightness import measure_brightness

    def check() -> str | None:
        if args.umbral_oscuridad <= 0:
            return None
        with tempfile.TemporaryDirectory(prefix="uax-luz-") as tmp:
            photo = Path(tmp) / "luz.jpg"
            capture_jpeg(photo, *LIGHT_CHECK_RESOLUTION)
            result = measure_brightness(photo, args.umbral_oscuridad)
        return result.warning() if result is not None else None
    return check


def _install_signals(arbiter: StopArbiter, exit_flag: dict[str, bool]) -> None:
    def handler(number: int, _frame: object) -> None:
        exit_flag["exit"] = True
        arbiter.request(StopSource.OPERATOR_SIGNAL, signal.Signals(number).name)

    for name in ("SIGINT", "SIGTERM", "SIGHUP"):
        number = getattr(signal, name, None)
        if number is not None:
            signal.signal(number, handler)


def _patrol_summary_from(data: Any):
    """PatrolSummary a partir del dict del snapshot (o el propio objeto); None si no es válido."""
    from robotica.patrol import BayResult, PatrolSummary

    if isinstance(data, PatrolSummary):
        return data
    if not isinstance(data, dict):
        return None
    try:
        bays = tuple(BayResult(
            n=b["n"], station_id=b["id"], decision=b["decision"], category=b.get("categoria"),
            confidence=b.get("confianza"), photos=b.get("fotos", 0), incident_logged=b.get("incidencia_registrada"),
            reason=b.get("motivo"), leg_s=b.get("trayecto_s", 0.0), inspect_s=b.get("inspeccion_s", 0.0),
            total_s=b.get("total_s", 0.0), distance_cm=b.get("distancia_cm"),
            pos_cm=tuple(b["pos_cm"]) if b.get("pos_cm") else None) for b in data.get("bahias", ()))
        return PatrolSummary(estado=data["estado"], motivo=data.get("motivo"), planned=data["bahias_previstas"],
                             bays=bays, return_to_exit=data.get("volver_salida"),
                             exit_reached=bool(data.get("salida_alcanzada")), total_s=data.get("total_s", 0.0),
                             exit_leg_s=data.get("salida_trayecto_s"))
    except (KeyError, TypeError, AttributeError):
        return None


def _print_round(number: int, total: int, outcome: str, snapshot: dict[str, Any],
                 extra: dict[str, Any] | None = None) -> None:
    line: dict[str, Any] = {"tool": "mission", "ronda": number, "rondas": total, "outcome": outcome,
                            "final": snapshot}
    patrol = snapshot.get("patrulla") if isinstance(snapshot, dict) else None
    if patrol is not None:
        line["patrulla"] = patrol
    if extra:
        line.update(extra)
    print(json.dumps(line, ensure_ascii=False, default=str), flush=True)
    summary = _patrol_summary_from(patrol) if patrol is not None else None
    if summary is not None:
        from robotica.patrol import format_patrol_summary

        _log(format_patrol_summary(summary))


def _evidence_failures(runner: Any, *, report_failed: bool) -> list[str]:
    """Fallos de evidencia de la misión (solo informa: no cambia el estado final ni el código de salida).

    Fotos todas en CAPTURE_ERROR, incidencia que no se pudo anotar e informe de misión no generado.
    """
    fallos: list[str] = []
    records_fn = getattr(runner, "round_records", None)
    if callable(records_fn):
        try:
            records = list(records_fn())
        except Exception as error:  # noqa: BLE001 - el resumen final nunca debe tumbar la salida
            records = []
            fallos.append(f"registro de rondas ilegible ({type(error).__name__})")
        for rec in records:
            if not isinstance(rec, dict):
                continue
            ronda = rec.get("round", "?")
            votes = [v for v in rec.get("votes") or () if isinstance(v, dict)]
            if votes and all(str(v.get("reason") or "").startswith("CAPTURE_ERROR") for v in votes):
                fallos.append(f"R{ronda}: todas las fotos CAPTURE_ERROR ({len(votes)})")
            if rec.get("incident_logged") is False:
                fallos.append(f"R{ronda}: incidencia no anotada")
    if report_failed:
        fallos.append("informe de misión no generado")
    return fallos


def _lan_warning(host: str) -> str | None:
    from robotica.incident_app_cli import lan_warning

    return lan_warning(host)


def _effective_settings(args: argparse.Namespace, autonomy: AutonomyConfig, camera_aim: dict | None) -> dict:
    """Configuración YA resuelta que se ejecuta (sin secretos): ganancias, umbrales, SHA del modelo y de la calibración."""
    from robotica.mission_model import file_sha256
    from robotica.vision_model import MODEL_FILENAME

    threshold, origin = resolve_min_confidence(args.confianza_minima, args.modelo_dir)
    settings: dict = {
        "cruise_speed": autonomy.cruise_speed, "stop_cm": autonomy.stop_cm, "avoid_cm": autonomy.avoid_cm,
        "clear_cm": autonomy.clear_cm, "clear_confirm_s": autonomy.clear_confirm_s,
        "link_timeout_s": MissionConfig(drive_s=1.0).link_timeout_s,
        "min_confidence": threshold, "min_confidence_origen": origin,
        "modelo_sha256": file_sha256(Path(args.modelo_dir) / MODEL_FILENAME) if args.modelo_dir else None,
        "modelo_version": model_version(args.modelo_dir),
    }
    if args.modo == "linea":
        line = _line_follow_config(args)
        marcha_atras = bool(getattr(args, "linea_marcha_atras", False))
        settle_arg = getattr(args, "linea_settle_s", None)
        settings.update(kp_deg=line.kp_deg, kd_deg_s=line.kd_deg_s,
                        bahia_min_marcha_s=getattr(args, "bahia_min_marcha_s", None) or 0.0,
                        bahia_modo=_station_mode_name(args), bahia_confirmacion_s=line.station_confirm_s,
                        linea_maniobra_curva=line.curve_lock_error, linea_factor_curva=line.min_speed_factor,
                        calibracion_grises_sha256=file_sha256(args.calibracion_grises),
                        reanudar_tras_enlace=int(_line_option(args, "reanudar_tras_enlace",
                                                              DEFAULT_LINE_LINK_RESUMES, 0)),
                        linea_marcha_atras=marcha_atras,
                        linea_marcha_atras_s=((getattr(args, "linea_marcha_atras_s", None)
                                               or DEFAULT_REVERSE_SEARCH_S) if marcha_atras else 0.0),
                        linea_settle_s=((DEFAULT_REVERSE_SETTLE_S if settle_arg is None else float(settle_arg))
                                        if marcha_atras else 0.0))
    if getattr(args, "sortear_obstaculos", False) and args.modo == "linea":
        avoid = _avoid_config(args)
        settings.update(sortear_lado=avoid.side, sortear_giro_grados=avoid.steer_deg,
                        sortear_tiempos_s=[avoid.exit_s, avoid.parallel_s, avoid.return_max_s])
    settings.update(sortear_obstaculos=bool(getattr(args, "sortear_obstaculos", False)),
                    examen_obstaculo=args.modo == "linea", sensores_reposo_s=_idle_sensors_s(args))
    settings.update(_floor_reference_settings(args))
    if getattr(args, "examen_vistas", False):  # apagada no se sella: la config_sha256 no cambia
        settings.update(examen_vistas=True, vistas_api=getattr(args, "vistas_api", "frente_y_sospechosa"))
    if camera_aim is not None:
        settings["camara"] = dict(camera_aim)
    return settings


IDLE_SENSORS_S = 0.5  # muestreo de sensores en reposo para el panel (modo línea)


def _idle_sensors_s(args: argparse.Namespace) -> float:
    return IDLE_SENSORS_S if args.modo == "linea" else 0.0


def _run_dir_of(args: argparse.Namespace) -> Path:
    from robotica.heartbeat import default_run_dir

    return Path(args.run_dir) if args.run_dir else Path(default_run_dir())


def _photo_lookup(folder: Path):
    """Foto de la misión por NOMBRE (sin rutas): solo dentro de ``folder``, sin symlinks, .jpg/.jpeg/.png."""
    allowed = re.compile(r"[A-Za-z0-9_.-]{1,80}")
    extensions = (".jpg", ".jpeg", ".png")

    def lookup(name: str) -> Path | None:
        if not isinstance(name, str) or not allowed.fullmatch(name) or not name.lower().endswith(extensions):
            return None
        candidate = Path(folder) / name
        try:
            if candidate.is_symlink() or not candidate.is_file():
                return None
            if candidate.resolve().parent != Path(folder).resolve():
                return None
        except OSError:
            return None
        return candidate
    return lookup


def _rearm_handler(run_dir: Path):
    """``on_rearm(nombre)`` del panel: pide el rearme al supervisor (módulo cargado al usarlo)."""
    from robotica.control_bus import BusReply

    def handle(name: str):
        try:
            from robotica.rearm_request import request_rearm
        except ImportError:
            return BusReply(False, "REARM_UNAVAILABLE")
        try:
            ok, reason = request_rearm(run_dir, name)
        except Exception as error:  # noqa: BLE001 - el panel recibe un motivo, nunca un fallo
            _log(f"aviso: petición de rearme fallida ({type(error).__name__})")
            return BusReply(False, "REARM_UNAVAILABLE")
        return BusReply(bool(ok), str(reason))
    return handle


def _supervisor_state_provider(run_dir: Path):
    """Estado del supervisor para el panel (solo lee ficheros); None-es si el módulo no está o falla."""
    def state() -> dict | None:
        try:
            from robotica.rearm_request import supervisor_state

            return supervisor_state(run_dir)
        except Exception:  # noqa: BLE001 - informativo
            return None
    return state


def _internet_probe(args: argparse.Namespace):
    """Sonda TCP (1 s) al host de la API; None si no hay API real (sin API o fallo forzado) o no se puede leer."""
    if not args.api_externa or args.api_fallo_forzado or getattr(args, "simulado", False):
        return None
    from urllib.parse import urlparse

    from robotica.mission_offline import make_tcp_probe

    try:
        config = _load_api_config()
        parsed = urlparse(config.base_url)
        host = parsed.hostname
        port = parsed.port or (443 if parsed.scheme == "https" else 80)
    except Exception:  # noqa: BLE001 - sin sonda se sigue con los resultados de la API
        return None
    return make_tcp_probe(host, port, 1.0) if host else None


def _wire_panel_hooks(hooks: Any, args: argparse.Namespace, run_dir: Path) -> None:
    """Estado del supervisor y sonda de Internet en los ganchos (si el objeto de ganchos los admite)."""
    for name, value in (("supervisor_state", _supervisor_state_provider(run_dir)),
                        ("probe_internet", _internet_probe(args))):
        try:
            setattr(hooks, name, value)
        except AttributeError:  # ganchos de prueba sin esos campos
            pass


def _panel_extras(panel_builder: Any, args: argparse.Namespace, run_dir: Path) -> dict:
    """Parámetros nuevos del panel (on_rearm, photo_lookup); solo los que su constructor ya acepta."""
    import inspect

    wanted = {"on_rearm": _rearm_handler(run_dir), "photo_lookup": _photo_lookup(args.fotos_dir)}
    try:
        accepted = set(inspect.signature(panel_builder).parameters)
    except (TypeError, ValueError):
        return {}
    return {key: value for key, value in wanted.items() if key in accepted}


def _floor_reference_settings(args: argparse.Namespace) -> dict:
    """Huella de la referencia de suelo: regenerarla cambia OK/INCIDENCIA, así que cambia el hash del sello."""
    folder = getattr(args, "referencia_suelo", None)
    if not folder:
        return {"referencia_suelo": None}
    from robotica.floor_reference import REFERENCE_FILE, FloorReferenceError, load_reference
    from robotica.mission_model import file_sha256

    source = Path(folder)
    if source.is_dir():
        source = source / REFERENCE_FILE
    try:
        reference = load_reference(source)
    except FloorReferenceError as error:  # ya validada en _validate; aquí solo se deja constancia
        return {"referencia_suelo": {"sha256": file_sha256(source), "error": str(error)[:200]}}
    return {"referencia_suelo": {"sha256": file_sha256(source), "umbral": reference.threshold,
                                 "fotos": reference.n_images}}


def _run_stamp(args: argparse.Namespace, *, git: Any = None, camera_aim: dict | None = None) -> dict:
    """Sello de ejecución (H3-07): SHA, árbol, hash de la configuración efectiva, velocidad y ajustes resueltos."""
    from robotica.run_stamp import build_stamp

    autonomy = _autonomy(args)
    derived = {"cruise_speed": autonomy.cruise_speed, "avoid_speed": autonomy.avoid_speed,
               "stop_cm": autonomy.stop_cm, "avoid_cm": autonomy.avoid_cm, "clear_cm": autonomy.clear_cm}
    return build_stamp(args, speed=autonomy.cruise_speed, extra=derived, git=git,
                       api_forced_failure=args.api_fallo_forzado,
                       settings=_effective_settings(args, autonomy, camera_aim))


def _stamp_lines(stamp: dict) -> list[str]:
    from robotica.run_stamp import stamp_lines

    return stamp_lines(stamp)


def _line_start_config(args: argparse.Namespace) -> dict:
    """``require_line_at_start`` solo en modo línea y solo si MissionConfig ya lo tiene (hasta entonces, nada)."""
    if args.modo != "linea" or "require_line_at_start" not in getattr(MissionConfig, "__dataclass_fields__", {}):
        return {}
    return {"require_line_at_start": not getattr(args, "sin_comprobar_linea_inicio", False),
            "no_echo_is_clear": bool(getattr(args, "sin_eco_es_libre", False))}


def _stamp_extras(args: argparse.Namespace) -> dict:
    """``reloj`` siempre y ``api_preflight`` con --api-externa real; solo informan, nunca impiden arrancar."""
    from robotica.run_stamp import read_clock

    extras: dict = {"reloj": read_clock()}
    if args.api_externa and not args.api_fallo_forzado:
        extras["api_preflight"] = _api_preflight()
    return extras


def _api_preflight() -> dict:
    """Llamada real ligera a la API (GET /models, <=5 s, sin foto). Nunca lanza ni muestra la clave."""
    from datetime import datetime as _dt

    try:
        from robotica.external_client import api_preflight

        config = _load_api_config()
        result = api_preflight(config) if config is not None else {
            "ok": False, "reason": "SIN_CONFIGURACION", "at": _dt.now(timezone.utc).isoformat()}
    except Exception as error:  # noqa: BLE001 - la prueba previa nunca impide arrancar
        result = {"ok": False, "reason": f"ERROR_{type(error).__name__}"[:40],
                  "at": _dt.now(timezone.utc).isoformat()}
    if not result["ok"]:
        _log(f"API: clave/cuota NO OK ({result['reason']})")
    return result


DISK_WARN_MIB = 300
DISK_STOP_MIB = 100


def _free_mib(path: Path) -> float | None:
    """MiB libres del volumen que contiene ``path`` (o su ancestro existente más cercano)."""
    import shutil

    current = Path(path).absolute()
    while not current.exists() and current != current.parent:
        current = current.parent
    try:
        return shutil.disk_usage(current).free / (1024 * 1024)
    except OSError:
        return None


def _disk_free_mib(args: argparse.Namespace) -> float | None:
    """Mínimo de espacio libre entre los directorios donde escribe la misión (fotos, telemetría, informes, API)."""
    folders = [args.fotos_dir, args.telemetria_dir, args.informes_dir, Path(args.registro_api).parent]
    values = [v for v in (_free_mib(Path(f)) for f in folders) if v is not None]
    return min(values) if values else None


def _disk_problem(args: argparse.Namespace) -> str | None:
    free = _disk_free_mib(args)
    if free is not None and free < DISK_STOP_MIB:
        _log(f"DISCO LLENO: quedan {free:.0f} MiB libres (< {DISK_STOP_MIB}); no se arranca. Libera espacio")
        return "DISK_FULL"
    return None


def _disk_warning(args: argparse.Namespace, voice: Any) -> None:
    free = _disk_free_mib(args)
    if free is None or free >= DISK_WARN_MIB:
        return
    _log(f"AVISO: poco espacio en disco: {free:.0f} MiB libres (< {DISK_WARN_MIB}). Libera espacio antes del reto")
    try:
        if voice is not None:
            voice.speak("Poco espacio en disco")
    except Exception as error:  # noqa: BLE001
        _log(f"aviso: voz del disco ({type(error).__name__})")


class _WatchdogKeeper:
    """Mantiene vivo el watchdog de systemd (trozos <= 0,2 s) mientras el cierre bloquea (panel, API, informe)."""

    CHUNK_S = 0.2

    def __init__(self, ping: Any) -> None:
        self._ping = ping
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="watchdog-cierre", daemon=True)

    def _loop(self) -> None:
        while True:
            try:
                self._ping()
            except Exception:  # noqa: BLE001 - nunca debe romper el cierre
                pass
            if self._stop.wait(self.CHUNK_S):
                return

    def __enter__(self) -> "_WatchdogKeeper":
        self._thread.start()
        return self

    def __exit__(self, *_exc: object) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)


def _api_pending_active(args: argparse.Namespace, hooks: Any) -> bool:
    return bool(args.api_externa and not args.api_fallo_forzado and getattr(hooks, "send_report", None)
                and getattr(hooks, "log_api", None))


def _start_api_resend(args: argparse.Namespace, hooks: Any) -> Any:
    """Reenvía en segundo plano las solicitudes pendientes de misiones anteriores. Nunca bloquea el INICIO."""
    if not _api_pending_active(args, hooks):
        return None
    try:
        from robotica.api_pending import pending_dir_for, start_resend

        _thread, stop = start_resend(pending_dir_for(args.registro_api), hooks.send_report, hooks.log_api,
                                     retry_s=float(args.api_reintento_s), log=_log)
        return stop
    except Exception as error:  # noqa: BLE001
        _log(f"aviso: reenvío de la API pendiente no iniciado ({type(error).__name__})")
        return None


def _pending_api_snapshot(runner: Any) -> list:
    fn = getattr(runner, "pending_api_requests", None)
    if not callable(fn):
        return []
    try:
        return list(fn())
    except Exception as error:  # noqa: BLE001
        _log(f"aviso: no se pudo leer la API pendiente ({type(error).__name__})")
        return []


def _save_pending_api(runner: Any, args: argparse.Namespace, hooks: Any, mission_id: str) -> list[str]:
    """Guarda las solicitudes sin respuesta final (sin secretos) ANTES de cancelar; devuelve sus ids."""
    if not _api_pending_active(args, hooks):
        return []
    items = _pending_api_snapshot(runner)
    if not items:
        return []
    from robotica.api_pending import pending_dir_for, save_pending

    save_pending(pending_dir_for(args.registro_api), items, mission_id=mission_id,
                 now=datetime.now(timezone.utc), log=_log)
    return [str(item_id) for item_id, _request in items]


def _reconcile_pending_api(runner: Any, args: argparse.Namespace, saved_ids: list[str]) -> None:
    """Tras esperar a la API, borra SOLO lo guardado que el runner da por final (``final_api_ids``).

    Lo cancelado al cerrar (CANCELLED_AT_EXIT, TIMEOUT con el cancel puesto...) no es final: se conserva.
    Sin ``final_api_ids`` no se borra nada.
    """
    fn = getattr(runner, "final_api_ids", None)
    if not saved_ids or not callable(fn):
        return
    try:
        final = {str(i) for i in fn()}
    except Exception as error:  # noqa: BLE001
        _log(f"aviso: no se pudo leer la API final ({type(error).__name__})")
        return
    from robotica.api_pending import discard, pending_dir_for

    discard(pending_dir_for(args.registro_api), [i for i in saved_ids if i in final], log=_log)


def _panel_intervals_path(args: argparse.Namespace, mission_id: str) -> Path:
    return Path(args.telemetria_dir) / f"mision_{mission_id}_panel_intervalos.jsonl"


def _write_mission_report(*, runner: Any, args: argparse.Namespace, mission_id: str,
                          outcome: str, started_at: datetime, hooks: Any,
                          run_stamp: dict | None = None, final: bool = True) -> Path | None:
    """Genera informe.html, resumen.json y eventos.json sin lanzar (atómico).

    ``final=True`` (cierre): guarda la API pendiente, espera acotada a los envíos en curso (cancelándolos)
    y reescribe. ``final=False`` (misión ya terminada, robot aún vivo): solo escribe, sin esperar ni cancelar nada.
    """
    from robotica.mission_report import collect_mission, write_report

    try:
        saved_ids = _save_pending_api(runner, args, hooks, mission_id) if final else []
        await_fn = getattr(runner, "await_pending_api", None)
        if final and callable(await_fn):
            api_timeout = float(getattr(hooks, "api_timeout_s", 30.0) or 30.0)
            await_fn(timeout_s=min(max(api_timeout, 0.0) + 2.0, 35.0))
            _reconcile_pending_api(runner, args, saved_ids)
        data = collect_mission(
            runner,
            mission_id=mission_id,
            outcome=outcome,
            simulated=bool(getattr(args, "simulado", False)),
            started_at=started_at,
            ended_at=datetime.now(timezone.utc),
            rounds_total=args.rondas,
            station_id=args.estacion,
            api_log_path=args.registro_api,
            incidents_path=args.incidencias,
            telemetry_dir=args.telemetria_dir,
            secrets=_telemetry_secrets(),
            run_stamp=run_stamp,
            panel_intervals_path=_panel_intervals_path(args, mission_id),
        )
        result = write_report(data, args.informes_dir, log=_log)
        if result.ok and result.html_path is not None:
            _log(f"informe de misión {'generado' if final else 'guardado ya (misión terminada)'} en {result.html_path}")
            return result.html_path
    except Exception as error:  # noqa: BLE001
        _log(f"aviso: fallo al generar el informe de misión ({type(error).__name__})")
    return None


KEYBOARD_INACTIVE_WARNING = (
    "TECLADO NO ACTIVO: ESPACIO/P/S, R y A no funcionan. Ejecuta la misión desde una terminal SSH "
    "normal (no con nohup, cron ni tuberías de entrada)"
)


RONDAS_KEYBOARD_EXPLANATION = (
    "Con --rondas mayor que 1 hace falta el teclado (tecla R confirma cada ronda nueva) y no está activo "
    "(quitaste --sin-parada-teclado o la terminal no es un TTY); no se arranca la misión"
)


def _panel_port_error(port: int, error: OSError) -> int:
    print(f"PUERTO {port} OCUPADO: otra misión sigue abierta (pkill -f mission_cli) o usa --panel-puerto "
          f"({type(error).__name__}: {str(error)[:80]})", file=sys.stderr, flush=True)
    print(json.dumps({"tool": "mission", "outcome": "ERROR", "reason": "PANEL_PORT_IN_USE"}))
    return 2


def _search_argv(argv: Sequence[str]) -> list[str] | None:
    """Argumentos para search_cli si se pidió ``--modo busqueda``; None en cualquier otro caso."""
    items = list(argv)
    for index, item in enumerate(items):
        if item == "--modo=busqueda":
            return items[:index] + items[index + 1:]
        if item == "--modo" and index + 1 < len(items) and items[index + 1] == "busqueda":
            return items[:index] + items[index + 2:]
    return None


def main(argv: Sequence[str] | None = None) -> int:
    routed = _search_argv(sys.argv[1:] if argv is None else argv)
    if routed is not None:
        from robotica.search_cli import main as search_main

        return search_main(routed)
    parser = _parser()
    args = parser.parse_args(argv)
    if args.ultrasonido is None and not args.simulado:
        parser.error("the following arguments are required: --ultrasonido")
    if args.simulado:
        sim_problem = _simulation_guard(args)
        if sim_problem:
            print(json.dumps({"tool": "mission", "outcome": "ERROR", "reason": sim_problem}))
            return 2
        try:
            sim_dir = _prepare_simulation(args)
        except (OSError, ValueError) as error:
            print(json.dumps({"tool": "mission", "outcome": "ERROR",
                              "reason": f"SIMULATION_SETUP_FAILED:{type(error).__name__}"}))
            return 2
    problem = _validate(args)
    if problem:
        if problem == "RONDAS_REQUIRE_KEYBOARD":
            print(RONDAS_KEYBOARD_EXPLANATION, file=sys.stderr, flush=True)
        print(json.dumps({"tool": "mission", "outcome": "ERROR", "reason": problem}))
        return 2
    problem = _disk_problem(args)
    if problem:
        print(json.dumps({"tool": "mission", "outcome": "ERROR", "reason": problem}))
        return 2
    hat_lock = None
    if not args.simulado:
        from robotica.hat_lock import EXIT_HAT_BUSY, acquire_or_report

        hat_lock = acquire_or_report("mision", _log)  # antes de importar/abrir robot_hat
        if hat_lock is None:
            return EXIT_HAT_BUSY
    try:
        return _run_mission(args, sim_dir if args.simulado else None)
    finally:
        if hat_lock is not None:
            hat_lock.release()


def _mission_voice(args: argparse.Namespace, hooks: MissionHooks) -> Any:
    """Engancha la voz a los eventos de la misión; si no se puede crear, sigue sin voz."""
    from robotica.mission_voice import MissionVoice
    from robotica.voice import build_voice

    if not hasattr(hooks, "on_event"):  # ganchos de prueba sin voz
        return None
    mode = getattr(args, "voz", "auto")
    if args.simulado and mode == "auto":
        mode = "log"
    try:
        voice = build_voice(mode)
    except Exception as error:  # noqa: BLE001 - sin voz la misión sigue
        _log(f"aviso: voz desactivada ({type(error).__name__}: {str(error)[:80]})")
        return None
    hooks.on_event = MissionVoice(voice)
    return voice


def _close_voice(voice: Any) -> None:
    if voice is None:
        return
    try:
        voice.close()
    except Exception as error:  # noqa: BLE001
        _log(f"aviso: cierre de la voz ({type(error).__name__})")


def _wire_views(args: argparse.Namespace, hooks: Any, camera_aim: dict | None, servo_out: list) -> None:
    """``--examen-vistas``: el servo ya orientado (el MISMO de --camara-suelo) y su pose base pasan al runner."""
    if not getattr(args, "examen_vistas", False):
        return
    if camera_aim is None or not servo_out:
        raise CameraAimError("VIEWS_NEED_CAMERA_SERVO")
    hooks.camera_servo = servo_out[0]
    hooks.camera_base = (float(camera_aim["pan_deg"]), float(camera_aim["tilt_deg"]))
    hooks.views_api = args.vistas_api


def _run_mission(args: argparse.Namespace, sim_dir: Path | None) -> int:
    from robotica.web_panel import build_panel

    arbiter = StopArbiter()
    bus = ControlBus(arbiter=arbiter)
    exit_flag = {"exit": False}
    _install_signals(arbiter, exit_flag)
    notifier = _SystemdNotifier()
    if args.simulado:
        _mark_simulated(bus)
        _log(f"SIMULACIÓN: no hay robot (se ensaya la lógica; no se mueve nada). Datos en {sim_dir}")
    hooks, panel_beat = _build_hooks(args, notifier)
    _install_last_resort(hooks)
    sim_world = getattr(hooks, "drive", None) if args.simulado else None
    odometry = _build_odometry(args)
    if odometry is not None:
        hooks.odometry = odometry
    floor = build_floor(args, sim_world, _log)
    camera_servo: list = []
    try:
        camera_aim = aim_camera(args, _log, servo_out=camera_servo)  # solo servos de la cámara, parado y sin armar
        aim_front(args, _log)  # --camara-frente: centrar al frente; nunca impide la misión
        _wire_views(args, hooks, camera_aim, camera_servo)
    except CameraAimError as error:
        _log(f"AVISO: no se pudo orientar la cámara al suelo ({error}); no se arranca la misión")
        print(json.dumps({"tool": "mission", "outcome": "ERROR", "reason": "CAMERA_AIM_FAILED"}))
        return 2
    if floor.config is not None:  # con todo en off no se toca nada
        hooks.floor_watch, hooks.cliff = floor.watch, floor.cliff
    if _without_supervisor(args) and not args.simulado:
        _log(f"AVISO: sin supervisor externo (autorizado por {args.sin_supervisor_autorizado_por.strip()}): "
             "la parada depende solo de este proceso y del interruptor de la HAT")
    run_dir = _run_dir_of(args)
    _wire_panel_hooks(hooks, args, run_dir)
    try:
        panel = build_panel(bus, host=args.panel_host, port=args.panel_puerto,
                            token=os.environ[TOKEN_ENV].strip(), on_heartbeat=panel_beat,
                            **_panel_extras(build_panel, args, run_dir),
                            latest_photo=_latest_photo_provider(args.fotos_dir),
                            recent_incidents=_recent_incidents_provider(args.incidencias),
                            waste_map=_waste_map(args),
                            missions_dir=getattr(args, "informes_dir", Path("datos/misiones")),
                            intervals_path=lambda: _panel_intervals_path(args, recorder.stamp))
    except OSError as error:
        return _panel_port_error(args.panel_puerto, error)
    recorder = TelemetryRecorder(args.telemetria_dir, bus.latest,
                                 secrets=_telemetry_secrets(), log=_log)
    # Mismo stamp que los archivos de telemetría: une informes_api.jsonl con mision_<stamp>_rN.jsonl.
    mission_id = recorder.stamp
    started_at = datetime.now(timezone.utc)
    _log(f"misión {mission_id}")
    with _WatchdogKeeper(getattr(hooks, "notify_watchdog", lambda: None)):  # la prueba de API tarda hasta 5 s
        stamp = {**_run_stamp(args, camera_aim=camera_aim), **_stamp_extras(args)}
    for line in _stamp_lines(stamp):
        _log(line)
    patrol = _patrol_config(args)
    if patrol is not None:
        _log(f"PATRULLA de {patrol.bays} bahías: --exigir-estacion implícito; --duracion-s ({args.duracion_s:g} s) "
             f"es el límite de cada tramo y el total máximo es {patrol.max_total_s:g} s")
    # Hasta que MissionConfig tenga ``patrol`` solo se pasa cuando hay patrulla.
    extra_config = {"patrol": patrol} if patrol is not None else {}
    if getattr(args, "tick_s", None) is not None:
        extra_config["tick_s"] = float(args.tick_s)
    elif getattr(args, "linea_guia", False):
        extra_config["tick_s"] = GUIDE_TICK_S
    continuous = bool(getattr(args, "mision_continua", False))
    ramp = _mode_ramp_config(args)
    mode_args = ({"mode_policy_factories": _mode_policy_factories(args, ramp),
                  "initial_mode": "LINEA" if args.modo == "linea" else ("RAMPA" if args.rampa else "RECTO")}
                 if continuous else {})
    runner = MissionRunner(
        config=MissionConfig(drive_s=args.duracion_s, require_supervisor=not _without_supervisor(args),
                             require_station=args.modo == "linea" or args.exigir_estacion or patrol is not None or continuous,
                             continuous=continuous,
                             **extra_config,
                             station_by_obstacle_s=args.estacion_por_obstaculo, rounds=args.rondas,
                             api_retry_s=args.api_reintento_s,
                             api_retry_window_s=args.api_reintentos_min * 60.0,
                             battery_low_v=args.bateria_baja_v,
                             reject_start_on_low_battery=not getattr(args, "permitir_bateria_baja", False),
                             ramp=ramp, floor=floor.config,
                             max_obstacle_hold_s=_max_obstacle_hold_s(args),
                             obstacle_exam=args.modo == "linea",
                             obstacle_photo=bool(getattr(args, "foto_obstaculo", False)),
                             link_lost_photo=not getattr(args, "sin_foto_enlace", False),
                             link_timeout_s=LINK_TIMEOUT_S,
                             avoid_enabled=bool(getattr(args, "sortear_obstaculos", False)),
                             idle_sensors_s=_idle_sensors_s(args),
                             stall_window_s=_line_option(args, "atasco_s", DEFAULT_LINE_STALL_S, 0.0),
                             link_resume_max=int(_line_option(args, "reanudar_tras_enlace",
                                                              DEFAULT_LINE_LINK_RESUMES, 0)),
                             **_line_start_config(args)),
        autonomy=_autonomy(args), hooks=hooks, bus=bus, arbiter=arbiter,
        policy_factory=_line_policy_factory(args) if args.modo == "linea" else None,
        avoid_policy_factory=_avoid_policy_factory(args), **mode_args,
        monotonic=time.monotonic, wait=time.sleep, should_exit=lambda: exit_flag["exit"],
        on_round_end=lambda number, result, snap: _print_round(number, args.rondas, result, snap),
        recorder=recorder, mission_id=mission_id,
    )
    set_stamp = getattr(runner, "set_run_stamp", None)
    if callable(set_stamp):
        set_stamp(stamp)
    if floor.watch is not None:
        floor.probe.bind(runner.current_speed)
        floor.gate.bind(runner.floor_motion_allowed)

    def confirm_round() -> bool:
        accepted = runner.confirm_next_round()
        if accepted and sim_world is not None:
            sim_world.reset()  # «robot colocado en la salida»: el robot simulado vuelve a la salida
            _log("SIMULACIÓN: robot y caja repuestos en la salida")
        return accepted

    def ack_incident() -> bool:
        reply = bus.post_ack(time.monotonic())
        _log(f"INCIDENT_ACK:{'ACEPTADO' if reply.accepted else reply.reason}")
        return reply.accepted

    sources: list = []
    outcome: str | None = None
    report_failed = False
    voice = _mission_voice(args, hooks)  # antes de run(); se cierra en el finally
    _disk_warning(args, voice)
    resend_stop = _start_api_resend(args, hooks)
    report_lock = threading.Lock()

    def evidence_now(final_outcome: str) -> None:
        """Misión terminada y robot aún vivo: eventos/resumen/informe YA (por si se corta la energía después)."""
        with report_lock:
            _write_mission_report(runner=runner, args=args, mission_id=mission_id, outcome=final_outcome,
                                  started_at=started_at, hooks=hooks, run_stamp=stamp, final=False)

    try:
        hooks.on_mission_finished = evidence_now
    except AttributeError:  # ganchos de prueba sin __dict__
        pass
    try:
        sources = start_stop_sources(
            arbiter, keyboard=args.parada_teclado,
            hat_button=args.parada_boton_hat or args.parada_boton_hat_estricta,
            keyboard_options={"action_keys": {
                "r": confirm_round, "R": confirm_round,
                "a": ack_incident, "A": ack_incident}},
            hat_options={"active_level": args.nivel_activo_boton_hat,
                         "fail_closed": args.parada_boton_hat_estricta},
            log=_log)
        names = [type(source).__name__ for source in sources]
        if args.parada_teclado and "KeyboardStopSource" not in names:
            print(KEYBOARD_INACTIVE_WARNING, file=sys.stderr, flush=True)
        if args.rondas > 1 and "KeyboardStopSource" not in names:
            print(RONDAS_KEYBOARD_EXPLANATION, file=sys.stderr, flush=True)
            print(json.dumps({"tool": "mission", "outcome": "ERROR", "reason": "RONDAS_REQUIRE_KEYBOARD"}))
            return 2
        _log(f"fuentes de parada adicionales: {names or 'ninguna (señales, panel y latido)'}")
        try:
            panel.start()
        except OSError as error:
            return _panel_port_error(args.panel_puerto, error)
        notifier.send("READY=1")
        keys = " · ESPACIO, P o S paran el robot" if "KeyboardStopSource" in names else ""
        if "KeyboardStopSource" in names:
            keys += " · A reconoce una incidencia abierta"
        if args.rondas > 1:
            keys += " · R confirma «robot colocado en la salida» antes de cada ronda nueva"
        _log(f"panel en http://<IP-de-la-Pi>:{panel.address[1]}/?clave=<{TOKEN_ENV}>{keys} · Ctrl+C para salir")
        warning = _lan_warning(args.panel_host)  # 0.0.0.0 por defecto: el móvil entra por la wifi
        if warning:
            print(warning, file=sys.stderr, flush=True)
        try:
            outcome = runner.run()
        except Exception as error:  # noqa: BLE001 - el informe sale igualmente, con INTERNAL_ERROR
            outcome = "INTERNAL_ERROR"
            _log(f"ERROR INTERNO en la misión ({type(error).__name__}: {str(error)[:120]})")
            try:
                hooks.drive.stop()  # best effort: parada explícita
            except Exception:  # noqa: BLE001
                pass
    finally:
        with _WatchdogKeeper(getattr(hooks, "notify_watchdog", lambda: None)):
            if resend_stop is not None:
                resend_stop.set()
            stop_all(sources)
            panel.stop()
            recorder.close()
            _close_voice(voice)
            if outcome is not None and callable(getattr(runner, "round_records", None)):
                with report_lock:
                    report_failed = _write_mission_report(
                        runner=runner, args=args, mission_id=mission_id, outcome=outcome,
                        started_at=started_at, hooks=hooks, run_stamp=stamp,
                    ) is None
    # Las rondas intermedias ya imprimieron su línea al cerrarse; la última (o la
    # que acaba en parada) se imprime aquí, con el estado más reciente y los fallos
    # de evidencia (fotos, incidencia, informe), que no cambian el estado ni el código.
    if runner.rounds_reported < max(runner.rounds_started, 1):
        _print_round(max(runner.rounds_started, 1), args.rondas, outcome, bus.latest(),
                     {"evidencia_fallos": _evidence_failures(runner, report_failed=report_failed)})
    # Una parada ordenada (panel, enlace, Ctrl+C) es una salida limpia: así el
    # ExecStopPost del servicio no la confunde con un fallo. STOP_FAILED o
    # INTERNAL_ERROR sí devuelven 1 y el supervisor enclava.
    return 0 if outcome in CLEAN_OUTCOMES or outcome.startswith("STOPPED:") else 1


if __name__ == "__main__":
    raise SystemExit(main())
