"""Paquete FALSO que imita solo lo que usa nuestro código de ``robot_hat`` 2.5.8.

Contrastado con las fuentes de la rama 2.5.x de sunfounder/robot-hat (version.py = 2.5.8):

* ``PWM(channel)``: ``channel`` int 0-19 o ``"P0"``-``"P19"``; ValueError si no.
* ``Pin(name)``: nombre de la tabla del dispositivo (aquí ``"D0"``-``"D16"``).
* ``Motor(pwm, dir, is_reversed=False, mode=None, freq=100)``: TypeError si ``pwm`` no es
  PWM o ``dir`` no es Pin (modo 1, TC1508S); ``speed(v)`` con v en -100..100.
* ``Servo(channel)``: hereda de PWM; ``angle(a)`` exige int/float y satura a ±90.
* ``ADC(chn)``: ``"A0"``-``"A7"`` o 0-7; ``read()`` devuelve un entero 0-4095.
* ``Ultrasonic(trig, echo, timeout=0.02)``: TypeError si no son ``Pin``; ``read(times=10)``
  devuelve cm (float), -1 si falla.
* ``utils.get_battery_voltage()`` (obsoleta, avisa con DeprecationWarning) y reexportada
  en ``robot_hat`` por ``from .utils import *``.

No se inventa nada que la librería real no tenga: lo que nuestro código pida y no esté aquí
debe fallar con AttributeError.
"""

from . import utils
from .hardware import ADC, PWM, Motor, Pin, Servo, Ultrasonic
from .utils import get_battery_voltage

__all__ = ["ADC", "PWM", "Motor", "Pin", "Servo", "Ultrasonic", "utils", "get_battery_voltage"]
