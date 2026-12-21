# Modelos de la IA local (inspección de residuos)

Esta carpeta contiene el modelo que se ejecuta en la Raspberry Pi. Git ignora todo
su contenido salvo este README (`.gitignore`): los `.tflite` y los datasets no se
suben al repositorio.

## Archivos esperados en la Pi

```
robot/models/actual/model.tflite   # MobileNetV2 exportado (float32 o INT8)
robot/models/actual/labels.txt     # una clase por línea, en el orden del entrenamiento (ver Clases)
robot/models/actual/metadata.json  # opcional: fecha, métricas, normalización, SHA-256
```

## Clases

Orden fijo: `sin_residuo`, `carton_papel`, `plastico`, `metal`, `vidrio`, `organico`,
`textil`, `otros_residuos`. `labels.txt` puede ser cualquier subconjunto de ellas con
al menos 2 clases; una etiqueta desconocida da `LABELS_INVALID`.

- Ganadora `sin_residuo` con confianza >= umbral: **OK**.
- Ganadora otra clase con confianza >= umbral: **INCIDENCIA**, motivo `WASTE_DETECTED`, con `category`.
- Confianza baja: **INCIDENCIA**, motivo `LOW_CONFIDENCE` (`category` es solo informativa).
- Un modelo sin `sin_residuo` (v0 solo de materiales) es válido pero **nunca puede dar OK**
  (`can_report_ok` = false): úsalo solo para pruebas. Un modelo antiguo con etiquetas exactas
  `ok`/`incidencia` sigue funcionando.
- `sin_residuo` no existe en RealWaste: solo sale de fotos propias.

## Preparar datos y entrenar (portátil)

```
pip install -r tools/requirements-train.txt
python tools/prepare_realwaste.py --origen <carpeta_RealWaste> --destino dataset
# fotos propias (en la Pi): python -m robotica.dataset_capture --clase sin_residuo --grupo suelo-01 --n 30
python tools/train_mobilenet.py --dataset dataset --salida models_out --epocas 12 --epocas-afinado 5 --int8
```

RealWaste (CC BY 4.0): Single, S., Iranmanesh, S., Raad, R. (2023). RealWaste. UCI Machine
Learning Repository. https://doi.org/10.24432/C5SS4G. Vegetation se excluye (podría confundirse
con plantas vivas). Las fotos de RealWaste no se parecen a la vista de la cámara a ~10 cm:
valida con fotos propias de objetos nuevos. La división es por grupo (`--grupo` al capturar).
`metadata.json` guarda las métricas del Keras y de cada `.tflite` sobre el test.

## Flujo v2

Pi (fotos) -> portátil (reentrenar) -> Pi (validar, elegir umbral, instalar). Todo con comandos ya hechos.
Los números `vN` y `models/actual` los gestiona `scripts/instalar_modelo.sh`; la validación usa **siempre**
las mismas fotos para v1 y v2.

**0. Pi: capturar y verificar** (robot detenido, sin personas; protocolo en `SESION_CORRECCIONES_H3.md`)

```
sh scripts/capturar_escenas.sh --conjunto entrenamiento --salida validacion_real/entrenamiento --autor <alias>
sh scripts/capturar_escenas.sh --conjunto validacion --salida validacion_real/validacion --autor <alias>
sh scripts/capturar_escenas.sh --conjunto entrenamiento --salida validacion_real/entrenamiento --verificar
sh scripts/capturar_escenas.sh --conjunto validacion --salida validacion_real/validacion --verificar
# informe de v1 (modelo actual) antes de cambiar nada:
python3 tools/validar_modelo_escenas.py --referencia validacion_real/validacion/referencia_humana.csv \
    --imagenes validacion_real/validacion --modelo-dir models/actual --salida datos/validacion_modelo/v1
```

**1. Portátil, D1: reentrenar** (aquí hay TensorFlow; en la Pi no). Copia `validacion_real/` de la Pi
(`scp -r <usuario>@<ip-de-la-pi>:robot-picar-x/validacion_real .`) y ten el dataset base (RealWaste preparado) en `dataset/`:

```
sh scripts/reentrenar_modelo.sh --base dataset --propias validacion_real/entrenamiento --salida modelos/v2
```

Crea `modelos/v2/` NUEVA (no sobrescribe): `dataset/`, `manifest.json` (recuentos, SHA-256 por foto y del
conjunto) y `modelo/` (`train_mobilenet.py --semilla 42 --int8`). Se niega si el protocolo de entrenamiento está
incompleto, si alguna foto o grupo de `validacion` está en el dataset, si falta `sin_residuo` o si una clase tiene
menos de 2 grupos. Sin Windows/WSL: `python tools/preparar_dataset_v2.py --base ... --propias ... --salida ...`.

**2. Pi, D2 y D5: umbral e informe** (la latencia real se mide en la Pi)

```
scp -r modelos/v2/modelo modelos/v2/manifest.json <usuario>@<ip-de-la-pi>:robot-picar-x/candidato_v2/
python3 tools/elegir_umbral.py --referencia validacion_real/validacion/referencia_humana.csv \
    --imagenes validacion_real/validacion --modelo-dir candidato_v2/modelo --salida datos/validacion_modelo/umbral_v2
grep umbral_validado candidato_v2/modelo/metadata.json      # el valor para --confianza-minima
python3 tools/validar_modelo_escenas.py --referencia validacion_real/validacion/referencia_humana.csv \
    --imagenes validacion_real/validacion --modelo-dir candidato_v2/modelo --confianza-minima <umbral_validado> \
    --salida datos/validacion_modelo/v2
python3 tools/validar_modelo_escenas.py --comparar datos/validacion_modelo/v1 datos/validacion_modelo/v2 \
    --salida datos/validacion_modelo/comparacion
```

`elegir_umbral.py` barre 0,50 a 0,99 (paso 0,01) con una inferencia por foto y elige el umbral MÍNIMO con falsos OK = 0,
falsa INCIDENCIA en limpio <= 10 % y recall >= 90 %. Si ninguno cumple sale con código 1 y no toca `metadata.json`: el
modelo no se instala. Si cumple, escribe `umbral_validado` y `sha256_validacion` en `candidato_v2/modelo/metadata.json`.
Se niega si alguna foto de validación está en `manifest.json`.

**3. Pi, D3: instalar** (copia a `models/vN`, comprueba el SHA-256 y `labels.txt`, cambia `models/actual`)

```
sh scripts/instalar_modelo.sh candidato_v2/modelo
sh scripts/instalar_modelo.sh --revertir     # si algo falla: vuelve a la versión anterior
```

Imprime el SHA-256 instalado (anótalo en el informe). `models/actual` es un enlace simbólico a `vN`: se cambia con
rename atómico, así un corte de luz no deja un modelo a medias; si el sistema de archivos no admite enlaces
(USB FAT) se usa copia (`UAX_SIN_ENLACES=1` la fuerza). La versión anterior se conserva siempre (un
`models/actual` de carpeta previo pasa a `models/v1`). Se instala y valida el `model.tflite` float32; el
`model_int8.tflite` queda en la carpeta de entrenamiento y no se usa sin validarlo aparte.

## Copiar el modelo desde el portátil (manual, sin validar)

`tools/train_mobilenet.py` genera `model.tflite` (float32) y, con `--int8`,
`model_int8.tflite`. Copia el elegido con el nombre `model.tflite`:

```
scp models_out/model.tflite models_out/labels.txt models_out/metadata.json \
    <usuario>@<ip-de-la-pi>:robot-picar-x/models/actual/
# para INT8: scp models_out/model_int8.tflite <usuario>@<ip-de-la-pi>:robot-picar-x/models/actual/model.tflite
```

## Verificar la integridad (SHA-256)

En el portátil y en la Pi, los dos hashes deben coincidir con el de `metadata.json`:

```
sha256sum models/actual/model.tflite        # Pi / Linux
certutil -hashfile model.tflite SHA256   # Windows
```

`scripts/infer_image.sh` imprime también el SHA-256 del modelo cargado.

## Normas

- No se suben datasets ni fotos con personas (ni caras) a Git, Drive ni a ningún sitio.
- El modelo funciona sin Internet: no se descarga nada al ejecutarlo.
- Si falta el modelo o `labels.txt`, la inferencia devuelve INCIDENCIA (motivo
  `MODEL_MISSING`) y el robot se queda detenido.
