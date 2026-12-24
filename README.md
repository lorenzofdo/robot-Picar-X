# Robot PiCar-X: inspección autónoma de residuos

Este es mi **proyecto final de la asignatura de Robótica y Automatización**. El reto era convertir un PiCar-X de kit en un robot capaz de patrullar solo un recorrido, detectar residuos y avisar al personal de limpieza. Durante el curso lo llevé desde cero hasta la prueba final en pista, en diciembre de 2026.

Lo que empezó como "hacer que el coche siga una línea" acabó siendo un sistema completo:

- control en tiempo real;
- visión con IA en el propio robot;
- comunicación por red;
- seguridad física.

Ha sido el proyecto en el que más he aprendido. He tenido que pelearme con el hardware real: sensores que leen distinto en cada suelo, ecos falsos del ultrasonido, la batería, la dirección Ackermann sin marcha atrás fiable… Y he tenido que diseñar el software para que, pase lo que pase, el robot se pare de forma segura.

## El robot

Software completo de un robot **SunFounder PiCar-X** sobre **Raspberry Pi 5**. El robot:

- sigue una línea en el suelo;
- se para ante obstáculos;
- inspecciona lo que encuentra con una **IA local** (MobileNetV2 cuantizada) y, si hay Internet, con un **modelo multimodal externo**;
- se controla y supervisa desde un **panel web**.

Está escrito en Python **solo con la biblioteca estándar** en el núcleo; la IA y el hardware son dependencias opcionales que se instalan en la Pi. Tiene más de 4000 pruebas automáticas que se ejecutan sin hardware.

> **Autoría:** diseñé y desarrollé el proyecto prácticamente entero, de principio a fin: arquitectura, código, pruebas, entrenamiento del modelo y puesta en marcha en el robot real. Mis compañeros de equipo hicieron pequeñas aportaciones de código.

---

## Qué hace

| Capacidad | Resumen |
|---|---|
| **Seguimiento de línea** | 3 sensores de escala de grises calibrados sobre varios suelos y la cinta. Control proporcional o "por pasos" (avanza, mira y corrige) para curvas cerradas. Recupera la línea si la pierde. |
| **Obstáculos** | Ultrasonido frontal filtrado: se para a `stop_cm` (25 cm por defecto), reanuda cuando la vía queda libre de forma confirmada. El obstáculo **siempre** tiene prioridad sobre la línea. |
| **Maniobra de sorteo** | Opcional y solo bajo orden del operador desde el panel: marcha atrás corta si está demasiado cerca, giro hacia un lado, avance mientras siga viendo el obstáculo y vuelta a buscar la línea. |
| **IA local** | MobileNetV2 INT8 (unos 2,3 M parámetros, unos 2,7 MB, unos 24 ms por imagen en la Pi 5) que distingue 7 clases de residuo y "sin residuo" (8 respuestas en total) y decide OK o INCIDENCIA. Funciona sin red. |
| **IA externa** | Cliente HTTPS genérico que envía la foto y la distancia medida a un modelo multimodal (proveedor configurable) y guarda respuesta, latencia y tipo de fallo. Con reintentos, sin bloquear la conducción. |
| **Panel web (IoT)** | Servidor HTTP local con token: INICIO, PARADA, EXAMINAR, telemetría en vivo y última foto. El panel **nunca mueve motores**: solo deja intenciones en un buzón. |
| **Seguridad** | Árbitro de paradas enclavadas (Ctrl+C, panel, pérdida de enlace, supervisor, error interno). Detector de precipicio por grises, vigilancia de batería y temperatura, bloqueo de instancia única sobre la HAT y supervisor externo por latidos. |
| **App de incidencias** | Proceso aparte para el personal de limpieza: lista de incidencias con foto, reconocimiento y recogida. |
| **Simulación** | Toda la misión se puede ejecutar en simulación (sensores, cámara, IA y API falsos) para probar sin robot. |

## Hardware

- SunFounder **PiCar-X** (dirección Ackermann, 2 motores de tracción y servos de dirección y cámara).
- **Raspberry Pi 5** (8 GB) con **Robot HAT**.
- Ultrasonido frontal HC-SR04 (pines D2/D3), módulo de 3 sensores de escala de grises y cámara de la Pi.
- Batería 2S.

## Estructura del repositorio

```
src/robotica/   núcleo: políticas puras, misión, panel, IA, seguridad (unos 190 módulos)
app.py          punto de entrada de la app de incidencias
scripts/        lanzadores POSIX sh para la Pi (misión, calibración, comprobaciones, ensayos)
tools/          utilidades de PC: entrenamiento del modelo, análisis de ensayos, simuladores
deploy/         unidades systemd y supervisor de parada independiente
config/, data/  ejemplos de configuración (zonas, pista, plantillas de validación)
datasets/       manifiestos y bancos de casos dudosos (sin fotos de personas)
models/         instrucciones para entrenar e instalar el modelo (el binario no va en Git)
tests/          más de 4000 pruebas unitarias, de integración y e2e simuladas
docs/           ARQUITECTURA.md
```

La explicación detallada de la arquitectura está en **[docs/ARQUITECTURA.md](docs/ARQUITECTURA.md)**.

## Puesta en marcha

### 1. Pruebas sin hardware (PC o Pi)

```sh
# Linux / macOS / Pi
sh scripts/test.sh
# Windows
set PYTHONPATH=src;tests
python -m unittest discover -s tests -p "test_*.py"
```

### 2. En la Raspberry Pi

```sh
git clone https://github.com/lorenzofdo/robot-Picar-X.git ~/robot-picar-x
cd ~/robot-picar-x
python3 -m venv ~/uax-venv
~/uax-venv/bin/pip install -e ".[ia]"   # IA local (LiteRT, numpy, Pillow)
# robot-hat se instala con el instalador oficial de SunFounder
```

Configuración: copiar `sesion.env.example` a `datos/sesion.env` (fuera de Git, permisos 600) y rellenar el token del panel y, si se usa, el proveedor, URL, modelo y clave de la API externa. **Ningún secreto se guarda en el repositorio.**

### 3. Calibrar los grises (una vez por suelo y línea)

```sh
sh scripts/calibrate_grayscale.sh     # suelo, línea y marca opcional; guarda media, desviación y umbral
sh scripts/probar_linea.sh            # comprobación en vivo con la calibración guardada
```

### 4. Lanzar la misión con seguimiento de línea

```sh
set -a; . datos/sesion.env; set +a
sh scripts/mission.sh --ultrasonido D2:D3 --modo esperar --linea-guia \
   --linea-pasos 0.2 --linea-pasos-check-s 0.15 --sin-eco-es-libre \
   --bahia-modo ninguna --modelo-dir models/actual
```

Después hay que abrir el panel web desde el móvil o el PC en la misma red y pulsar **INICIO**. Para simular sin robot, se añade `--simulado`.

## Principios de diseño

1. **Políticas puras y ejecutores separados.** Las decisiones (línea, obstáculo, sorteo, IA) son funciones sin E/S que reciben lecturas y devuelven órdenes. Así se prueban de forma exhaustiva sin hardware.
2. **La seguridad no depende del proceso de control.** La parada es enclavada y el rearme siempre manual. Un supervisor externo vigila latidos y puede resetear la HAT.
3. **Sin Internet, el robot sigue funcionando.** La IA local decide; la externa solo añade un informe cuando hay red.
4. **Trazabilidad.** Cada ejecución deja un sello (commit, árbol limpio, hashes de modelo y calibración) y telemetría en JSONL.

## Lo que me llevo

- **El robot real no es la simulación.** Calibrar contra varios suelos y medir antes de cambiar un umbral me ahorró más fallos que cualquier ajuste a ojo.
- **Separar decidir de actuar.** Escribir las políticas como funciones puras me permitió tener miles de pruebas y cambiar el comportamiento la víspera de la prueba final sin miedo a romper nada.
- **La seguridad primero.** Un robot que se mueve tiene que poder pararse siempre, aunque falle la red, el panel o el propio programa.
- **IA útil y a la vez pequeña.** Un modelo de 2,7 MB en la Pi resuelve el caso sin Internet; la API externa queda como segunda opinión.

## Licencia

Código publicado bajo licencia MIT (ver [LICENSE](LICENSE)). La librería `robot-hat` de SunFounder no se incluye: se instala aparte con su instalador oficial. Los conjuntos de datos de terceros mencionados en `tools/` (TrashNet, RealWaste) conservan sus licencias originales.
