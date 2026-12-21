#!/bin/bash

set -e

echo "========================================"
echo " CALIBRACION DE VELOCIDAD DEL ROBOT"
echo "========================================"
echo
echo "Procedimiento:"
echo "1. Coloca el robot perpendicular a una pared."
echo "2. Mide la distancia inicial con el ultrasonido."
echo "3. Prepara una zona despejada."
echo "4. Ejecuta un avance corto supervisado al 30%."
echo "5. Mide la distancia final."
echo
echo "No hagas el ensayo sin supervisión."
echo

read -p "Distancia inicial al muro (cm): " D_INICIAL
read -p "Distancia final al muro (cm): " D_FINAL
read -p "Tiempo de movimiento (s): " TIEMPO

# El resultado va a datos/ (no se sube a Git) si existe; si no, al directorio actual.
if [ -d datos ]; then
    DESTINO="datos/velocidad_robot.txt"
else
    DESTINO="velocidad_robot.txt"
fi

python3 - "$D_INICIAL" "$D_FINAL" "$TIEMPO" "$DESTINO" <<'PY'
import sys

d_ini = float(sys.argv[1])
d_fin = float(sys.argv[2])
tiempo = float(sys.argv[3])
destino = sys.argv[4]

if tiempo <= 0:
    raise ValueError("El tiempo debe ser mayor que cero")

distancia = abs(d_ini - d_fin)
velocidad = distancia / tiempo

print("\n========== RESULTADO ==========")
print(f"Distancia recorrida: {distancia:.2f} cm")
print(f"Tiempo: {tiempo:.2f} s")
print(f"Velocidad real: {velocidad:.2f} cm/s")
print("==============================")

with open(destino, "w") as f:
    f.write(f"{velocidad:.4f}\n")

print(f"\nGuardado en {destino}")
PY