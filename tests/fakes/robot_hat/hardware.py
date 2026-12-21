"""Clases falsas ADC, Pin, PWM, Motor, Servo y Ultrasonic (firmas de robot_hat 2.5.8)."""

import re

from . import _world

_PIN_NAME = re.compile(r"D(?:[0-9]|1[0-6])")


class Pin:
    def __init__(self, pin, mode=None, pull=None, active_state=None, *args, **kwargs):
        if not (isinstance(pin, str) and _PIN_NAME.fullmatch(pin)):
            raise ValueError(f'Pin should be in D0..D16, not "{pin}"')
        self.name = pin
        self._value = 0
        _world.log("pin.init", pin=pin)

    def value(self, value=None):
        if value is None:
            return self._value
        self._value = int(bool(value))
        _world.log("pin.value", pin=self.name, value=self._value)
        return self._value

    def close(self):
        _world.log("pin.close", pin=self.name)


class PWM:
    def __init__(self, channel, address=None, *args, **kwargs):
        if isinstance(channel, str):
            if not channel.startswith("P"):
                raise ValueError(f'PWM channel should be between [P0, P19], not "{channel}"')
            channel = int(channel[1:])
        if isinstance(channel, int) and not 0 <= channel <= 19:
            raise ValueError(f'channel must be in range of 0-19, not "{channel}"')
        self.channel = channel
        self.name = f"P{channel}"
        _world.log("pwm.init", channel=self.name, cls=type(self).__name__)

    def freq(self, freq=None):
        return freq

    def pulse_width_percent(self, percent=None):
        return percent


class Motor:
    def __init__(self, pwm, dir, is_reversed=False, mode=None, freq=100):
        if not isinstance(pwm, PWM):
            raise TypeError("pin_a must be a class PWM")
        if not isinstance(dir, Pin):
            raise TypeError("pin_b must be a class Pin")
        self.pwm, self.dir, self._is_reverse = pwm, dir, is_reversed
        _world.log("motor.init", pwm=pwm.name, dir=dir.name)

    def speed(self, speed=None):
        if speed is None:
            return 0
        if isinstance(speed, bool) or not isinstance(speed, (int, float)) or not -100 <= speed <= 100:
            raise ValueError(f"speed must be a number in -100..100, not {speed!r}")
        _world.WORLD.set_speed(self.pwm.name, speed)
        _world.log("motor.speed", pwm=self.pwm.name, dir=self.dir.name, value=float(speed))


class Servo(PWM):
    def __init__(self, channel, address=None, *args, **kwargs):
        super().__init__(channel, address, *args, **kwargs)
        _world.log("servo.init", channel=self.name)

    def angle(self, angle):
        if not isinstance(angle, (int, float)):
            raise ValueError("Angle value should be int or float value, not %s" % type(angle))
        angle = max(-90, min(90, angle))
        _world.log("servo.angle", channel=self.name, angle=float(angle))


class ADC:
    def __init__(self, chn, address=None, *args, **kwargs):
        if isinstance(chn, str):
            if not chn.startswith("A"):
                raise ValueError(f'ADC channel should be between [A0, A7], not "{chn}"')
            chn = int(chn[1:])
        if chn < 0 or chn > 7:
            raise ValueError(f'ADC channel should be between [0, 7], not "{chn}"')
        self.name = f"A{chn}"
        _world.log("adc.init", channel=self.name)

    def read(self):
        _world.log("adc.read", channel=self.name)
        return 2048


class Ultrasonic:
    def __init__(self, trig, echo, timeout=0.02):
        if not isinstance(trig, Pin):
            raise TypeError("trig must be robot_hat.Pin object")
        if not isinstance(echo, Pin):
            raise TypeError("echo must be robot_hat.Pin object")
        self.trig, self.echo = trig.name, echo.name
        _world.log("ultrasonic.init", trig=self.trig, echo=self.echo)

    def read(self, times=10):
        cm = _world.WORLD.distance_cm()
        _world.log("ultrasonic.read", trig=self.trig, echo=self.echo, cm=cm)
        return cm
