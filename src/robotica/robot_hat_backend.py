"""Backend opt-in y de solo lectura para Robot HAT V4.

No importa ``robot_hat`` al cargar este módulo ni al construir el backend. La
importación y la creación de ADC/Pin/Ultrasonic ocurren únicamente en
``read``; por tanto deben quedar detrás de la verificación física que aplica
``ReadOnlyHardwareSensorReader``. Nunca usa ``Picarx``, PWM, Servo o Motor.

Fuentes oficiales:
https://docs.sunfounder.com/projects/robot-hat-v4/en/latest/api/api_adc.html
https://docs.sunfounder.com/projects/robot-hat-v4/en/latest/api/api_modules.html
"""

from __future__ import annotations

from collections.abc import Callable
from datetime import datetime, timezone
import re
from typing import Protocol

from robotica.hardware_sensors import RawSensorReading, SensorBinding
from robotica.sensor_ids import (
    GRAYSCALE_CENTER,
    GRAYSCALE_LEFT,
    GRAYSCALE_RIGHT,
    ULTRASONIC_FRONT,
)


_ADC_KEY = re.compile(r"^adc:(A[0-7])$")
_ULTRASONIC_KEY = re.compile(r"^ultrasonic:(D[0-3]):(D[0-3])$")
_GRAYSCALE_SENSOR_IDS = frozenset({GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT})


class _RobotHatModule(Protocol):
    ADC: object
    Pin: object
    Ultrasonic: object


def adc_key(channel: str) -> str:
    """Forma una clave explícita de ADC admitida por la API oficial (A0-A7)."""
    candidate = f"adc:{channel}"
    if not _ADC_KEY.fullmatch(candidate):
        raise ValueError("canal ADC debe ser A0-A7")
    return candidate


def ultrasonic_key(trigger: str, echo: str) -> str:
    """Forma una clave explícita para un par digital de la Robot HAT V4."""
    candidate = f"ultrasonic:{trigger}:{echo}"
    if not _ULTRASONIC_KEY.fullmatch(candidate):
        raise ValueError("trigger y echo deben ser D0-D3")
    return candidate


def _default_module_loader() -> _RobotHatModule:
    """Importa el SDK solo al efectuar una lectura explícitamente permitida."""
    import robot_hat

    return robot_hat


class RobotHatV4ReadOnlyBackend:
    """Lee ADC o ultrasonido con API oficial, sin inicializar ``Picarx``.

    No establece pines por defecto ni decide qué canal físico es izquierdo,
    central o derecho. La persona que prueba el robot debe aportar el
    ``backend_key`` y declarar ``physically_verified=True`` al lector exterior
    tras comprobar cableado y orientación. Esta clase no verifica esa
    comprobación ni define o ejecuta un procedimiento de banco.
    """

    def __init__(
        self,
        *,
        module_loader: Callable[[], _RobotHatModule] = _default_module_loader,
        clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
    ) -> None:
        if not callable(module_loader) or not callable(clock):
            raise ValueError("module_loader y clock deben ser invocables")
        self._module_loader = module_loader
        self._clock = clock
        self._devices: dict[str, object] = {}
        self._sequences: dict[str, int] = {}

    def read(self, binding: SensorBinding) -> RawSensorReading:
        """Realiza una lectura física explícitamente configurada.

        Las excepciones se dejan llegar al lector exterior, que las publica
        como ``UNKNOWN/BACKEND_READ_ERROR``. No se sustituyen por un valor que
        una política posterior pudiera interpretar como seguro.
        """
        if not isinstance(binding, SensorBinding):
            raise ValueError("binding debe ser SensorBinding")
        if not binding.physically_verified:
            raise ValueError("la configuración física debe verificarse antes de acceder a la HAT")
        key = binding.backend_key
        adc_match = _ADC_KEY.fullmatch(key)
        ultrasonic_match = _ULTRASONIC_KEY.fullmatch(key)
        if adc_match:
            if binding.sensor_id not in _GRAYSCALE_SENSOR_IDS:
                raise ValueError("una clave ADC solo corresponde a un canal de grises")
            value = self._adc(key, adc_match.group(1))
        elif ultrasonic_match:
            if binding.sensor_id != ULTRASONIC_FRONT or binding.unit != "cm":
                raise ValueError("el ultrasonido frontal requiere unidad cm")
            value = self._ultrasonic(key, ultrasonic_match.group(1), ultrasonic_match.group(2))
        else:
            raise ValueError("backend_key no está admitida")
        sequence = self._sequences.get(key, 0) + 1
        self._sequences[key] = sequence
        return RawSensorReading(value=value, observed_at=self._clock(), sequence=sequence)

    def _adc(self, key: str, channel: str) -> object:
        device = self._devices.get(key)
        if device is None:
            sdk = self._module_loader()
            device = sdk.ADC(channel)
            self._devices[key] = device
        return device.read()

    def _ultrasonic(self, key: str, trigger: str, echo: str) -> object:
        device = self._devices.get(key)
        if device is None:
            sdk = self._module_loader()
            device = sdk.Ultrasonic(sdk.Pin(trigger), sdk.Pin(echo))
            self._devices[key] = device
        return device.read()
