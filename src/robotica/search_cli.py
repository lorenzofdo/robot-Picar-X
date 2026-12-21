"""Lanzador del modo BÚSQUEDA autónoma: un comando, sin intervención (salvo el «aviso recibido» de la app).

Robot (en la Pi, con el supervisor instalado)::

    sh scripts/busqueda.sh --ultrasonido D2:D3 --modelo-dir models/actual --servo-verificado \\
        --cableado-verificado --zona-despejada-confirmada --interruptor-hat-accesible --avance-fisico-supervisado

PC (simulador, sin hardware)::

    sh scripts/busqueda.sh --simulado --sim-acelerar 4 --busqueda-max-s 120

También se llega con ``mission.sh --modo busqueda ...`` (mission_cli solo enruta aquí).
Control lógico: la parada que no depende de este proceso es el supervisor externo y la física, el interruptor.
"""

from __future__ import annotations

import argparse
import json
import os
import random
import signal
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Sequence

from robotica.control_bus import ControlBus
from robotica import floor_projection, free_space_model
from robotica.search_runner import MAX_FORWARD_SPEED, SearchConfig, SearchRunner, search_explore_config
from robotica.search_telemetry import SearchTelemetry
from robotica.search_types import HomingConfig
from robotica.stop_arbiter import StopArbiter, StopSource
from robotica.teleop_safety import HardwareGate
from robotica.telemetry import TelemetryRecorder

TOKEN_ENV = "UAX_PANEL_TOKEN"
MIN_TOKEN_LENGTH = 16
CONFIRMATIONS = ("cableado_verificado", "zona_despejada_confirmada", "interruptor_hat_accesible",
                 "avance_fisico_supervisado")
START_POLL_S = 0.2
PREFLIGHT_FILE = "preflight.json"
EXAMPLE_ZONES = Path("config/zonas.example.json")
PREFLIGHT_HELP = {  # qué falló -> cómo arreglarlo (se muestra al operador si el preflight bloquea el arranque)
    "cámara": "la cámara no entrega fotogramas: revisa el cable plano y que ningún otro proceso la use",
    "ultrasonido": "el ultrasonido da lecturas insuficientes o inestables: revisa TRIG/ECHO y que haya algo delante a pocos decímetros",
    "grises": "faltan grises calibrados o su lectura: ejecuta la calibración y pasa --calibracion-grises",
    "disco": "queda poco espacio: libera al menos 100 MB en la Pi",
    "temperatura": "la CPU está caliente (>75 C): espera a que se enfríe",
    "batería": "batería baja o sin lectura (<7,2 V): carga las 2 celdas 18650 y comprueba la Robot HAT",
    "modelo": "no se encuentra model.tflite en --modelo-dir",
    "zonas": "el JSON de zonas es inválido: revisa config/zonas.json (necesita «mapa» y «zonas»)",
}


class PreflightBlocked(Exception):
    """El preflight tiene al menos un FALLO: el robot no arranca."""

    def __init__(self, failures: list[str]) -> None:
        super().__init__("PREFLIGHT_FALLO: " + ", ".join(failures))
        self.failures = failures


def _bounded(minimum: float, maximum: float):  # noqa: ANN202
    def parse(text: str) -> float:
        try:
            number = float(text)
        except ValueError as exc:
            raise argparse.ArgumentTypeError("debe ser un número") from exc
        if number != number or not minimum <= number <= maximum:
            raise argparse.ArgumentTypeError(f"debe estar entre {minimum:g} y {maximum:g}")
        return number
    return parse


def _pins(value: str) -> tuple[str, str]:
    parts = value.upper().replace(",", ":").split(":")
    if len(parts) != 2 or not all(p.startswith("D") and p[1:].isdigit() for p in parts):
        raise argparse.ArgumentTypeError("usa TRIGGER:ECHO, p. ej. D2:D3")
    return parts[0], parts[1]


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="busqueda.sh", description="Modo búsqueda autónoma de basura.")
    p.add_argument("--simulado", action="store_true", help="mundo 2D simulado: no importa robot_hat ni toca GPIO")
    p.add_argument("--busqueda-max-s", type=_bounded(10, 3600), default=300.0, help="tiempo máximo explorando (s)")
    p.add_argument("--busqueda-aviso-max-s", type=_bounded(5, 600), default=60.0,
                   help="tiempo máximo esperando «aviso recibido»; vence y sigue buscando")
    p.add_argument("--busqueda-sin-esperar-aviso", action="store_true", help="no espera el aviso: sigue enseguida")
    p.add_argument("--sin-vuelta", action="store_true",
                   help="no vuelve a la salida al terminar (fin: TIEMPO_AGOTADO); con batería baja el robot se detiene")
    p.add_argument("--velocidad", type=_bounded(0.2, MAX_FORWARD_SPEED), default=0.5,
                   help=f"velocidad de crucero (0,2-{MAX_FORWARD_SPEED}; por defecto 0,5; marcha atrás tope 0,35)")
    p.add_argument("--voz", choices=("auto", "robot_hat", "espeak", "log", "off"), default="auto")
    p.add_argument("--zonas", type=Path, default=None, help="JSON de zonas (por defecto config/zonas.json o el ejemplo)")
    p.add_argument("--sin-api", action="store_true", help="no consulta la API externa: decide solo el modelo local")
    p.add_argument("--datos-dir", type=Path, default=None,
                   help="incidencias, estado del robot y registros (real: datos; simulado: carpeta temporal)")
    p.add_argument("--fotos-dir", type=Path, default=Path("capturas/busqueda"), help="fotos reales de las incidencias")
    p.add_argument("--telemetria-dir", type=Path, default=None)
    p.add_argument("--telemetria", type=Path, default=None, metavar="RUTA",
                   help="JSONL del banco 7.A (órdenes REALES a motores, paradas, latencias) para tools/analizar_banco.py; "
                        "por defecto <datos>/banco/banco_<fecha>.jsonl (rota a .1 a los 8 MiB)")
    p.add_argument("--sin-telemetria", action="store_true", help="no escribe el JSONL del banco")
    hw = p.add_argument_group("hardware real")
    hw.add_argument("--ultrasonido", type=_pins, default=None, metavar="TRIGGER:ECHO")
    hw.add_argument("--modelo-dir", type=Path, help="carpeta con model.tflite y labels.txt")
    hw.add_argument("--confianza-minima", type=_bounded(0.5, 0.99), default=0.7)
    hw.add_argument("--umbral-oscuridad", type=_bounded(0, 128), default=35.0)
    hw.add_argument("--servo-direccion", default="P1")
    hw.add_argument("--offset-direccion", type=_bounded(-15, 15), default=0.0)
    hw.add_argument("--invertir-direccion", dest="invertir_direccion", action="store_true", default=True)
    hw.add_argument("--no-invertir-direccion", dest="invertir_direccion", action="store_false")
    hw.add_argument("--servo-verificado", action="store_true", help="dirección medida en banco (obligatorio para girar)")
    hw.add_argument("--pan-pin", default=None, metavar="P0|P2")
    hw.add_argument("--tilt-pin", default=None, metavar="P0|P2")
    hw.add_argument("--camara-verificada", action="store_true")
    hw.add_argument("--verificacion-camara", default="registros/verificacion_servo_camara.json")
    hw.add_argument("--calibracion-camara", type=Path, default=None, metavar="RUTA",
                    help="JSON de tools/calibrar_camara_suelo.py: ubica la basura por proyección (sin él, pose del robot)")
    hw.add_argument("--modelo-espacio-libre", type=Path, default=None, metavar="RUTA.npz",
                    help="modelo de espacio libre opcional para la percepción (sin él, comportamiento actual)")
    hw.add_argument("--grises", default="A0,A1,A2", metavar="IZQ,CEN,DER")
    hw.add_argument("--calibracion-grises", type=Path, default=None, help="activa el precipicio por grises")
    hw.add_argument("--run-dir", type=Path)
    hw.add_argument("--sin-supervisor-autorizado-por", metavar="NOMBRE")
    hw.add_argument("--sin-precipicio-autorizado-por", metavar="NOMBRE", default=None,
                    help="sin --calibracion-grises, quién autoriza ir sin protección de precipicio")
    hw.add_argument("--sin-preflight-autorizado-por", metavar="NOMBRE", default=None,
                    help="omite las comprobaciones previas (preflight); exige el nombre de quien lo autoriza")
    hw.add_argument("--registro-api", type=Path, default=Path("datos/informes_api.jsonl"))
    hw.add_argument("--sin-parada-teclado", dest="parada_teclado", action="store_false")
    hw.add_argument("--parada-boton-hat", action="store_true")
    for name in CONFIRMATIONS:
        hw.add_argument("--" + name.replace("_", "-"), action="store_true")
    p.add_argument("--avisos-url", default=None, metavar="URL",
                   help="avisa (solo id, tipo, zona, alias y ruta; sin fotos) con un POST a esta URL de la LAN")
    panel = p.add_argument_group("panel web de la misión (opcional: INICIO, PARADA y latido)")
    panel.add_argument("--panel", action="store_true", help=f"arranca el panel (necesita {TOKEN_ENV})")
    panel.add_argument("--panel-host", default="127.0.0.1", help="por defecto solo local; 0.0.0.0 lo abre a la red")
    panel.add_argument("--panel-puerto", type=int, default=8080)
    panel.add_argument("--esperar-inicio", action="store_true", help="con --panel: espera el INICIO del panel")
    sim = p.add_argument_group("simulación")
    sim.add_argument("--sim-acelerar", type=_bounded(1, 10), default=1.0)
    sim.add_argument("--sim-fallo-us", type=_bounded(0, 1), default=0.3, help="probabilidad de fallo del ultrasonido")
    sim.add_argument("--sim-aviso-s", type=_bounded(0.5, 600), default=6.0, help="la «persona de la app» avisa tras S s")
    sim.add_argument("--sim-sin-aviso", action="store_true", help="nadie marca el aviso (prueba el tiempo máximo)")
    sim.add_argument("--sim-api-caida", action="store_true", help="la API simulada no responde")
    sim.add_argument("--sim-bateria-inicial", type=_bounded(5.5, 8.4), default=8.2, help="voltaje inicial simulado (V)")
    sim.add_argument("--sim-bateria-descarga", type=_bounded(0, 10), default=0.05,
                     help="caída simulada en V por minuto (antes de acelerar)")
    sim.add_argument("--sim-semilla", type=int, default=1)
    return p


def _check_common(args: argparse.Namespace) -> str | None:
    """Validación igual en simulado y real: nombres que autorizan, puerto y token del panel."""
    from robotica.mission_cli import is_valid_authorizer_name

    for name in (args.sin_supervisor_autorizado_por, args.sin_precipicio_autorizado_por,
                 args.sin_preflight_autorizado_por):
        if name is not None and not is_valid_authorizer_name(name):
            return "INVALID_AUTHORIZER_NAME"
    if args.avisos_url is not None:
        from robotica.notifier import _is_lan_url  # noqa: SLF001 - el mismo criterio que aplica el avisador

        if not _is_lan_url(args.avisos_url):
            return "INVALID_AVISOS_URL"  # solo http en localhost o red privada
    problem = _check_optional_files(args)
    if problem:
        return problem
    if not 1 <= args.panel_puerto <= 65535:
        return "INVALID_PANEL_PORT"
    if args.panel and len(os.environ.get(TOKEN_ENV, "").strip()) < MIN_TOKEN_LENGTH:
        return f"{TOKEN_ENV}_MISSING_OR_SHORT"
    return None


MAX_CALIBRATION_BYTES = 1 << 20  # el JSON de calibración son unas líneas
MAX_FREE_MODEL_BYTES = 64 << 20


def _check_optional_files(args: argparse.Namespace) -> str | None:
    """Rutas opcionales: si se dan, deben existir, ser ficheros de tamaño razonable y (la calibración) ser válidas."""
    for path, limit, prefix in ((args.calibracion_camara, MAX_CALIBRATION_BYTES, "CALIBRACION_CAMARA"),
                                (args.modelo_espacio_libre, MAX_FREE_MODEL_BYTES, "MODELO_ESPACIO_LIBRE")):
        if path is None:
            continue
        try:
            if not path.is_file():
                return f"{prefix}_NO_EXISTE"
            if not 0 < path.stat().st_size <= limit:
                return f"{prefix}_TAMANO_INVALIDO"
        except OSError:
            return f"{prefix}_ILEGIBLE"
    if args.calibracion_camara is not None and floor_projection.load_calibration(args.calibracion_camara) is None:
        return "CALIBRACION_CAMARA_INVALIDA"
    return None


def validate(args: argparse.Namespace) -> str | None:
    problem = _check_common(args)
    if problem:
        return problem
    if args.simulado:
        return "SIMULATION_CANNOT_USE_HAT_BUTTON" if args.parada_boton_hat else None
    if args.ultrasonido is None:
        return "ULTRASONIDO_REQUIRED"
    if args.modelo_dir is None:
        return "MODELO_DIR_REQUIRED"
    if not all(getattr(args, name) for name in CONFIRMATIONS):
        return "SUPERVISED_PHYSICAL_CONFIRMATION_REQUIRED"
    if not args.servo_verificado:
        return "SEARCH_REQUIRES_VERIFIED_STEERING_SERVO"
    if bool(args.pan_pin) != bool(args.tilt_pin) or (args.pan_pin and not args.camara_verificada):
        return "CAMERA_PINS_NEED_BOTH_AND_CAMERA_VERIFIED"
    if args.calibracion_grises is not None and args.sin_precipicio_autorizado_por is not None:
        return "CLIFF_FLAGS_CONTRADICT"
    if args.calibracion_grises is None and args.sin_precipicio_autorizado_por is None:
        return "CLIFF_PROTECTION_REQUIRED"  # sin grises calibrados hace falta autorización con nombre
    return None


def _log(text: str) -> None:
    print(f"[busqueda] {text}", file=sys.stderr, flush=True)


def _api_config(args: argparse.Namespace) -> Any:
    if args.sin_api:
        return None
    from robotica.external_client import load_api_config

    config = load_api_config()  # ValueError sin la clave si es inválida
    if config is None:
        _log("sin API configurada (UAX_API_*): decide solo el modelo local")
    return config


def _search_config(args: argparse.Namespace) -> SearchConfig:
    explore = search_explore_config(cruise=args.velocidad, max_s=args.busqueda_max_s,
                                    ack_timeout_s=args.busqueda_aviso_max_s)
    return SearchConfig(explore=explore, wait_for_ack=not args.busqueda_sin_esperar_aviso,
                        homing=HomingConfig(enabled=not args.sin_vuelta),
                        battery_required=args.sin_preflight_autorizado_por is None)


def _zones_path(args: argparse.Namespace) -> Path:
    if args.zonas is not None:
        return Path(args.zonas)
    return Path("config/zonas.json") if Path("config/zonas.json").is_file() else EXAMPLE_ZONES


def _write_preflight(base: Path, data: dict) -> None:
    try:
        base.mkdir(parents=True, exist_ok=True)
        (base / PREFLIGHT_FILE).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    except OSError as error:
        _log(f"AVISO: no se pudo guardar {PREFLIGHT_FILE} ({type(error).__name__})")


def _relative_path(value: str, base: Path) -> str:
    """Ruta relativa al directorio de trabajo o de datos (nunca absoluta: podría incluir el usuario del sistema)."""
    path = Path(value)
    if not path.is_absolute():
        return path.as_posix()
    for root in (Path.cwd(), base.resolve()):
        try:
            return path.resolve().relative_to(root).as_posix()
        except (ValueError, OSError):
            continue
    return path.name


def _sanitize_paths(result: dict, base: Path) -> dict:
    checks = []
    for check in result.get("checks", []):
        values = check.get("values") or {}
        if isinstance(values.get("ruta"), str):
            check = {**check, "values": {**values, "ruta": _relative_path(values["ruta"], base)}}
        checks.append(check)
    return {**result, "checks": checks}


def run_preflight_gate(args: argparse.Namespace, base: Path, readers_factory: Any) -> dict:
    """Comprobaciones previas del robot real. FALLO bloquea (``PreflightBlocked``); AVISO se registra y sigue.
    ``--sin-preflight-autorizado-por`` las omite dejando constancia. Guarda el resultado en ``base``."""
    from robotica.preflight_autonomia import Verdict, run_preflight

    who = (args.sin_preflight_autorizado_por or "").strip()
    if who:
        _log(f"AVISO: preflight omitido (autorizado por {who})")
        result = {"veredicto": "OMITIDO", "autorizado_por": who, "checks": []}
        _write_preflight(base, result)
        return result
    report = run_preflight(readers_factory(), model_path=Path(args.modelo_dir) / "model.tflite",
                           zones_path=_zones_path(args), require_grayscale=args.calibracion_grises is not None)
    result = _sanitize_paths(report.to_dict(), base)
    _write_preflight(base, result)
    for check in report.checks:
        if check.status == "AVISO":
            _log(f"AVISO preflight {check.name}: {check.detail}")
    failures = [check.name for check in report.checks if check.status == "FALLO"]
    if report.verdict is Verdict.NO_GO:
        for name in failures:
            _log(f"FALLO preflight {name}: {PREFLIGHT_HELP.get(name, 'revisa este componente')}")
        _log("el robot NO arranca. Arréglalo y repite; solo con autorización: --sin-preflight-autorizado-por NOMBRE")
        raise PreflightBlocked(failures)
    _log(f"preflight {report.verdict}: {len(report.checks)} comprobaciones")
    return result


def attach_incident_notifier(args: argparse.Namespace, inspector: Any, zones: Any, base: Path,
                             closers: list) -> Any:
    """Con --avisos-url, cada incidencia nueva se avisa en un hilo (cola acotada; el control no espera a la red).
    El aviso lleva solo id, tipo, zona, alias de la zona y ruta relativa de la app: nunca fotos ni datos personales."""
    if not args.avisos_url:
        return None
    from robotica.notifier import BackgroundNotifier, Notification, Notifier

    background = BackgroundNotifier(
        Notifier(enabled=True, webhook_url=args.avisos_url, file_path=base / "avisos.jsonl"), log=_log)
    closers.append(background.close)

    def on_incident(incident_id: str, category: str | None, zone: str, assignees: tuple[str, ...]) -> None:
        alias = zones.alias_of(assignees[0]) if assignees else None
        background.submit(Notification(incident_id, zone, category, f"/incidencias/{incident_id}", alias))
    inspector.set_on_incident(on_incident)
    return background


def _install_signals(arbiter: StopArbiter, runner_ref: list[SearchRunner]) -> None:
    def handler(number: int, _frame: object) -> None:
        if runner_ref:
            runner_ref[0].emergency_stop()  # motores PRIMERO
        arbiter.request(StopSource.OPERATOR_SIGNAL, signal.Signals(number).name)

    for name in ("SIGINT", "SIGTERM", "SIGHUP"):
        number = getattr(signal, name, None)
        if number is not None:
            signal.signal(number, handler)


def _simulated_runner(args: argparse.Namespace, base: Path, arbiter: StopArbiter, voice: Any, zones: Any,
                      closers: list) -> SearchRunner:
    from robotica import search_hardware as hw
    from robotica.search_sim import SearchWorld, default_layout
    from robotica.search_sim_ai import build_sim_runner

    world = SearchWorld(default_layout(invalid_prob=args.sim_fallo_us, accelerate=args.sim_acelerar,
                                       seed=args.sim_semilla), clock=time.monotonic)
    api_mode = None if args.sin_api else ("down" if args.sim_api_caida else "ok")
    runner, info = build_sim_runner(
        world, base, zones=zones, config=_search_config(args), voice=voice, arbiter=arbiter, clock=time.monotonic,
        wait=time.sleep, api_mode=api_mode, ack_delay_s=None if args.sim_sin_aviso else args.sim_aviso_s,
        rng=random.Random(args.sim_semilla), log=_log)
    runner.sim_world = world  # type: ignore[attr-defined]
    _log("AVISO: preflight omitido en simulado (no hay hardware que comprobar)")
    _write_preflight(base, {"veredicto": "OMITIDO", "motivo": "simulado", "checks": []})
    hooks = info["hooks"]
    battery = hw.SimulatedBattery(start_v=args.sim_bateria_inicial, drain_v_per_min=args.sim_bateria_descarga,
                                  accelerate=args.sim_acelerar)
    hooks.battery_state = hw.battery_state_provider(battery, min_interval_s=0.0)  # type: ignore[attr-defined]
    attach_incident_notifier(args, hooks.inspector, zones, base, closers)
    return runner


def _real_runner(args: argparse.Namespace, base: Path, arbiter: StopArbiter, voice: Any, zones: Any,
                 api_config: Any, closers: list) -> SearchRunner:
    """Monta el robot real. Cada recurso abierto se anota en ``closers`` AL MOMENTO: si el montaje falla a medias,
    quien llama cierra lo ya abierto (cámara, hilos de servo)."""
    from robotica import mission_cli, search_hardware as hw
    from robotica.app_store import AppStore
    from robotica.external_client import ApiReportLog
    from robotica.incident_log import IncidentLog
    from robotica.odometry_tracker import LinearCalibration, OdometryTracker, read_calibration_file
    from robotica.search_inspect import Inspector
    from robotica.search_runner import SearchHooks
    from robotica.search_state import RobotStateWriter
    from robotica.search_vision import SearchPerception

    gate = HardwareGate()  # un solo cerrojo para motores, dirección, servos y ADC de la HAT
    camera = hw.build_camera(args, _log, gate)
    closers.extend(camera["close"])
    cliff, read_gray = hw.build_cliff(args, _log)
    if read_gray is not None:
        read_gray = hw.gated_reader(read_gray, gate)
    read_distance = hw.gated_reader(hw.distance_cm_reader(args), gate)
    read_battery = hw.battery_voltage_reader(gate)
    run_preflight_gate(args, base, lambda: hw.preflight_readers(
        args, grab=camera["grab"], read_distance=read_distance, read_gray=read_gray, read_battery=read_battery,
        api_configured=api_config is not None))  # antes de abrir motores y del armado
    speed = _speed_calibration(base)
    store = AppStore(incidents_path=base / "incidencias.jsonl", app_path=base / "incidencias_app.jsonl", zones=zones)
    calibration = floor_projection.load_calibration(args.calibracion_camara)  # validada ya en validate()
    free_model = free_space_model.load_optional(args.modelo_espacio_libre, _log)
    cal_args = {} if calibration is None else {"calibration": calibration[0], "calibration_error_cm": calibration[1]}
    inspector = Inspector(photo_dir=args.fotos_dir, save_photo=camera["save_photo"],
                          classify_photo=camera["classify_photo"], incident_log=IncidentLog(base / "incidencias.jsonl"),
                          zones=zones, station_id="BUSQUEDA", api_config=api_config,
                          api_log=ApiReportLog(args.registro_api), monotonic=time.monotonic, **cal_args)
    perception = SearchPerception(camera["grab"], camera["classify_frame"], monotonic=time.monotonic,
                                  threaded=True, log=_log, free_model=free_model)
    closers.append(perception.close)
    hooks = SearchHooks(
        read_distance=read_distance,
        drive=hw.GatedDrive(mission_cli._motion(), gate),  # noqa: SLF001
        steering=hw.GatedSteering(mission_cli._steering(args), gate),  # noqa: SLF001
        perception=perception, inspector=inspector, voice=voice,
        odometry=OdometryTracker(cm_per_s_at_speed=speed),
        state_writer=RobotStateWriter(base / "robot_estado.json"), is_acknowledged=store.is_acknowledged,
        read_grayscale=read_gray, cliff=cliff, aim_camera=camera["aim"], log=_log, **hw.build_supervisor(args, _log))
    hooks.battery_state = hw.battery_state_provider(read_battery)  # type: ignore[attr-defined]
    attach_incident_notifier(args, inspector, zones, base, closers)
    return SearchRunner(_search_config(args), hooks, arbiter)


def _bank_telemetry_path(args: argparse.Namespace, base: Path) -> Path:
    """Ruta de la evidencia del banco: la pedida o ``<datos>/banco/banco_<AAAAMMDD-HHMMSS>.jsonl`` (un fichero por sesión).
    Carpeta propia (no ``telemetria/``): el informe de sesión lee todo ``telemetria/*.jsonl`` como telemetría de misión."""
    return args.telemetria or base / "banco" / f"banco_{time.strftime('%Y%m%d-%H%M%S')}.jsonl"


def _attach_bank_telemetry(args: argparse.Namespace, runner: SearchRunner, base: Path, closers: list) -> None:
    """Activada por defecto (coste medido ~15 us por ciclo, sin fsync). Un fallo al crearla no impide buscar."""
    if args.sin_telemetria:
        return
    try:
        telemetry = SearchTelemetry(_bank_telemetry_path(args, base), log=_log)
    except Exception as error:  # noqa: BLE001
        _log(f"AVISO: sin telemetría del banco ({type(error).__name__})")
        return
    runner._h.telemetry = telemetry  # noqa: SLF001
    closers.append(lambda: telemetry.close(runner.outcome))
    _log(f"telemetría del banco en {telemetry.path.name} (analizar: python tools/analizar_banco.py <ruta> --salida banco.json)")


def _start_panel(args: argparse.Namespace, bus: ControlBus, runner: SearchRunner) -> Any:
    from robotica.web_panel import build_panel

    panel = build_panel(bus, host=args.panel_host, port=args.panel_puerto, token=os.environ[TOKEN_ENV].strip())
    panel.start()
    runner._h.link_age = bus.heartbeat_age  # noqa: SLF001 - sin latido tras el primero: LINK_LOST
    runner._h.publish = bus.publish  # noqa: SLF001
    return panel


def _wait_start(bus: ControlBus, arbiter: StopArbiter) -> bool:
    _log("esperando INICIO desde el panel web...")
    while not arbiter():
        if bus.take_start_requests():
            return True
        time.sleep(START_POLL_S)
    return False


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    problem = validate(args)
    if problem:
        print(json.dumps({"tool": "busqueda", "outcome": "ERROR", "reason": problem}))
        return 2
    if args.simulado:
        return _main_prepared(args)
    from robotica.hat_lock import acquire_or_report

    hat_lock = acquire_or_report("busqueda", lambda text: print(json.dumps(
        {"tool": "busqueda", "outcome": "ERROR", "reason": "HAT_OCUPADA", "detalle": text}, ensure_ascii=False)))
    if hat_lock is None:  # antes de importar/abrir robot_hat
        return 2
    try:
        return _main_prepared(args)
    finally:
        hat_lock.release()


def _main_prepared(args: argparse.Namespace) -> int:
    from robotica.voice import build_voice
    from robotica.zones import load_zones

    try:
        zones, api_config = load_zones(args.zonas), _api_config(args)
    except (ValueError, ImportError) as error:
        print(json.dumps({"tool": "busqueda", "outcome": "ERROR", "reason": f"CONFIG_INVALID: {str(error)[:120]}"}))
        return 2
    base = args.datos_dir or (Path(tempfile.mkdtemp(prefix="uax-busqueda-sim-")) if args.simulado else Path("datos"))
    voice = build_voice("log" if args.simulado and args.voz == "auto" else args.voz)
    arbiter, runner_ref = StopArbiter(), []
    bus = ControlBus(arbiter=arbiter)
    closers: list = []  # los rellena el montaje, recurso a recurso
    try:
        runner = (_simulated_runner(args, base, arbiter, voice, zones, closers) if args.simulado
                  else _real_runner(args, base, arbiter, voice, zones, api_config, closers))
    except PreflightBlocked as blocked:
        close_all(closers)
        _close_voice(voice)
        print(json.dumps({"tool": "busqueda", "outcome": "ERROR", "reason": "PREFLIGHT_FALLO",
                          "fallos": blocked.failures}, ensure_ascii=False))
        return 2
    except Exception as error:  # noqa: BLE001 - cualquier fallo de montaje: cerrar lo abierto y salir limpio
        close_all(closers)
        _close_voice(voice)
        print(json.dumps({"tool": "busqueda", "outcome": "ERROR",
                          "reason": f"SETUP_FAILED: {type(error).__name__}: {str(error)[:100]}"}))
        return 2
    runner_ref.append(runner)
    _attach_bank_telemetry(args, runner, base, closers)
    _install_signals(arbiter, runner_ref)
    runner._h.publish = bus.publish  # noqa: SLF001
    secrets = [api_config.api_key] if api_config is not None else []
    try:
        recorder = TelemetryRecorder(args.telemetria_dir or base / "telemetria", bus.latest, secrets=secrets, log=_log)
    except Exception as error:  # noqa: BLE001
        runner.emergency_stop()
        close_all(closers)
        _close_voice(voice)
        print(json.dumps({"tool": "busqueda", "outcome": "ERROR", "reason": f"SETUP_FAILED: {type(error).__name__}"}))
        return 2
    return _run(args, runner, bus, arbiter, recorder, closers, voice, base)


def _safely(action: Any) -> None:
    try:
        action()
    except Exception as error:  # noqa: BLE001 - un cierre que falla no salta el resto de la limpieza
        _log(f"aviso al cerrar: {type(error).__name__}")


def close_all(closers: list) -> None:
    """Llama a todos los cierres aunque alguno lance."""
    for close in closers:
        _safely(close)


def _close_voice(voice: Any) -> None:
    _safely(voice.close)


def _run(args: argparse.Namespace, runner: SearchRunner, bus: ControlBus, arbiter: StopArbiter,
         recorder: TelemetryRecorder, closers: list, voice: Any, base: Path) -> int:
    from robotica.stop_sources import start_stop_sources, stop_all

    panel, sources, outcome, stopped = None, [], "NOT_STARTED", False
    try:
        sources = start_stop_sources(arbiter, keyboard=args.parada_teclado and not args.simulado,
                                     hat_button=args.parada_boton_hat, log=_log)
        if args.panel:
            panel = _start_panel(args, bus, runner)
        if args.esperar_inicio and not _wait_start(bus, arbiter):
            outcome = "STOPPED:ANTES_DEL_INICIO"
        else:
            _log(f"datos en {base}; Ctrl+C, ESPACIO o PARADA del panel paran el robot")
            recorder.start_round(1)
            outcome = runner.run()
            recorder.end_round()
    finally:
        stopped = runner.emergency_stop()
        _safely(lambda: stop_all(sources))
        close_all(closers)
        if panel is not None:
            _safely(panel.stop)
        _safely(recorder.close)
        _close_voice(voice)
    stats = runner.stats
    print(json.dumps({"tool": "busqueda", "outcome": outcome, "ciclos": stats.cycles, "esquivas": stats.dodges,
                      "atascos": stats.unstuck, "incidencias": stats.incidents, "fallos_api": stats.api_failures}))
    if not stopped or not runner.stop_confirmed:
        _log("ERROR: no se pudo confirmar la parada de los motores; desconecta la batería")
        return 3
    return 1 if outcome.startswith("ERROR") else 0


if __name__ == "__main__":
    raise SystemExit(main())


def _speed_calibration(base: Path) -> "LinearCalibration":
    """Igual que la misión: datos/velocidad_robot.txt y, si no, ./velocidad_robot.txt."""
    from robotica.odometry_tracker import LinearCalibration, read_calibration_file
    for candidate in (base / "velocidad_robot.txt", Path("datos") / "velocidad_robot.txt", Path("velocidad_robot.txt")):
        try:
            return LinearCalibration(read_calibration_file(candidate))
        except (ValueError, OSError):
            continue
    _log("AVISO: sin velocidad_robot.txt (datos/ ni raíz): odometría con la calibración por defecto (estimación gruesa)")
    return LinearCalibration()
