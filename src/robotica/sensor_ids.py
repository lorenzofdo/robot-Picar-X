"""Identificadores estables de los sensores previstos para H2.

No implican que exista un sensor conectado, calibrado o apto para autorizar
movimiento. Se separan de los lectores simulados para que un futuro adaptador
de hardware no dependa de una implementación de simulación.
"""

ULTRASONIC_FRONT = "ultrasonic_front"
GRAYSCALE_LEFT = "grayscale_left"
GRAYSCALE_CENTER = "grayscale_center"
GRAYSCALE_RIGHT = "grayscale_right"

SUPPORTED_SENSOR_IDS = frozenset(
    {ULTRASONIC_FRONT, GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT}
)
