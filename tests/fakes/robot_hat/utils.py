"""``robot_hat.utils`` falso: solo ``get_battery_voltage`` (en 2.5.8 está obsoleta y avisa)."""

import os
import warnings

from . import _world


def get_battery_voltage():
    warnings.warn("get_battery_voltage() is deprecated, use device.get_battery_voltage() instead",
                  DeprecationWarning, stacklevel=2)
    volts = float(os.environ.get("FAKE_BATTERY_V", "8.1"))
    _world.log("battery", volts=volts)
    return volts
