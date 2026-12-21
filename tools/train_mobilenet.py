"""Entrena el clasificador de residuos (MobileNetV2) y exporta .tflite.

SE EJECUTA EN EL PORTÁTIL (TensorFlow 2.20/2.21, Keras 3, Python 3.13), no en la Pi.

    python tools/prepare_realwaste.py --origen RealWaste --destino dataset
    python tools/train_mobilenet.py --dataset dataset --salida models_out --epocas 12 --epocas-afinado 5 --int8

Dataset: carpetas ``dataset/<clase>/`` con las clases del proyecto (ver
robotica.waste_classes); se usan las presentes, en orden fijo, y hacen falta al
menos 2. Fotos propias: ``<clase>_<grupo>_<AAAAMMDDTHHMMSS>_<n>.jpg``. La
división train/val/test es por GRUPO, estratificada por clase: con la convención
de zonas (``--grupo zNN`` / ``zNN-oMM``) cada ZONA va entera, con todas sus clases,
a un solo conjunto; los nombres antiguos se agrupan por clase como antes; cada
``realwaste_*`` es su propio grupo porque RealWaste no da IDs de objeto. Si una
clase queda sin val o sin test, el entrenamiento se detiene (ver
tools/dataset_split.py). No incluyas personas.

Genera en --salida: model.tflite (float32), model_int8.tflite (con --int8),
labels.txt y metadata.json (métricas de Keras y de cada .tflite, SHA-256...).

Preprocesado idéntico al de la Pi: se usa la MISMA función de carga
(``robotica.vision_model.load_rgb_resized``: Pillow BILINEAR con antialias, RGB,
224x224) para entrenar, para el dataset representativo INT8 y para evaluar cada
.tflite (con ``default_image_loader``, el cargador de la Pi), y x / 127.5 - 1. El
modelo exportado NO lleva el preprocesado dentro.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import random
import sys
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from robotica.vision_model import (  # noqa: E402  (preprocesado compartido con la Pi)
    INPUT_SIZE,
    NORMALIZATION_DESCRIPTION,
    NORMALIZATION_OFFSET,
    NORMALIZATION_SCALE,
    RESIZE_DESCRIPTION,
    InputSpec,
    default_image_loader,
    load_rgb_resized,
)
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES  # noqa: E402
import dataset_split as ds  # noqa: E402
from prepare_realwaste import ATTRIBUTION_TEXT  # noqa: E402

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
MIN_PER_CLASS = 10
REPRESENTATIVE_SAMPLES = 200
FINE_TUNE_FROM_LAYER = 100
FINE_TUNE_LR = 1e-5
HEAD_LR = 1e-3
QUICK_EPOCHS = 1
QUICK_PER_CLASS = 40


def list_images(dataset: Path, max_per_class: int | None = None, seed: int = 42):
    """Devuelve (clases presentes en orden fijo, {clase: [rutas]})."""
    if not dataset.is_dir():
        raise SystemExit(f"No existe el dataset {dataset}")
    for folder in sorted(p.name for p in dataset.iterdir() if p.is_dir()):
        if folder not in WASTE_CLASSES:
            print(f"AVISO: carpeta {folder} no es una clase del proyecto; se ignora.")
    found = {}
    for name in WASTE_CLASSES:
        folder = dataset / name
        if not folder.is_dir():
            print(f"AVISO: falta la clase {name}; no se entrena con ella.")
            continue
        files = sorted(p for p in folder.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES)
        if len(files) < MIN_PER_CLASS:
            raise SystemExit(f"La clase {name} tiene {len(files)} imágenes; mínimo {MIN_PER_CLASS}")
        if max_per_class and len(files) > max_per_class:
            files = sorted(random.Random(seed).sample(files, max_per_class))
        found[name] = files
    if len(found) < 2:
        raise SystemExit("Hacen falta al menos 2 clases con imágenes en el dataset")
    return tuple(found), found


def sha256_of(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def pi_pixels(path) -> "object":
    """Píxeles 0-255 [224,224,3] float32 con el cargador de la Pi (acepta str o bytes de tf)."""
    if isinstance(path, (bytes, bytearray)):
        path = bytes(path).decode("utf-8")
    elif hasattr(path, "item"):  # escalar numpy de tf.numpy_function
        path = path.item()
        path = path.decode("utf-8") if isinstance(path, bytes) else path
    return load_rgb_resized(path, INPUT_SIZE, INPUT_SIZE)


def pi_normalized(path) -> "object":
    """Entrada float32 [-1, 1] del modelo, como en la Pi (para el dataset representativo)."""
    return pi_pixels(path) / NORMALIZATION_SCALE + NORMALIZATION_OFFSET


def load_image(path, label):
    """Carga en tf.data con Pillow (misma función que la Pi), NO con tf.image.resize sin antialias."""
    import tensorflow as tf
    image = tf.numpy_function(pi_pixels, [path], tf.float32, stateful=False)
    image.set_shape([INPUT_SIZE, INPUT_SIZE, 3])
    return image, label


def normalize(image, label):
    return image / NORMALIZATION_SCALE + NORMALIZATION_OFFSET, label


def build_augmentation():
    """Aumento de datos geométrico y de luz. SIN cambios de tono ni saturación: el color
    (p. ej. verde de vidrio, marrón de cartón, azul de plástico) es una pista clave de
    la clase, y alterarlo la confundiría."""
    from tensorflow import keras
    return keras.Sequential([
        keras.layers.RandomFlip("horizontal"),
        keras.layers.RandomRotation(0.08),
        keras.layers.RandomZoom(0.15),
        keras.layers.RandomTranslation(0.08, 0.08),
        keras.layers.RandomBrightness(0.2, value_range=(0, 255)),
        keras.layers.RandomContrast(0.2),
    ])


def make_dataset(items, training: bool, batch: int, seed: int, augment):
    import tensorflow as tf
    paths = [str(p) for p, _ in items]
    labels = [i for _, i in items]
    data = tf.data.Dataset.from_tensor_slices((paths, labels))
    if training:
        data = data.shuffle(len(items), seed=seed)
    data = data.map(load_image, num_parallel_calls=tf.data.AUTOTUNE).batch(batch)
    if training:
        data = data.map(lambda x, y: (tf.clip_by_value(augment(x, training=True), 0.0, 255.0), y),
                        num_parallel_calls=tf.data.AUTOTUNE)
    return data.map(normalize).prefetch(tf.data.AUTOTUNE)


def build_model(num_classes: int):
    from tensorflow import keras
    base = keras.applications.MobileNetV2(
        input_shape=(INPUT_SIZE, INPUT_SIZE, 3), include_top=False, weights="imagenet")
    base.trainable = False
    inputs = keras.Input((INPUT_SIZE, INPUT_SIZE, 3), dtype="float32")
    x = base(inputs, training=False)
    x = keras.layers.GlobalAveragePooling2D()(x)
    x = keras.layers.Dropout(0.2)(x)
    outputs = keras.layers.Dense(num_classes, activation="softmax")(x)
    return keras.Model(inputs, outputs), base


def compile_model(model, lr: float) -> None:
    from tensorflow import keras
    model.compile(optimizer=keras.optimizers.Adam(lr), loss="sparse_categorical_crossentropy",
                  metrics=["accuracy"])


def train(model, base, train_ds, val_ds, weights, epochs: int, fine_epochs: int) -> None:
    """Fase 1: cabeza con base congelada. Fase 2 (opcional): afinado desde la capa 100, lr 1e-5."""
    from tensorflow import keras
    compile_model(model, HEAD_LR)
    model.fit(train_ds, validation_data=val_ds, epochs=epochs, class_weight=weights)
    if fine_epochs <= 0:
        return
    base.trainable = True
    for layer in base.layers[:FINE_TUNE_FROM_LAYER]:
        layer.trainable = False
    for layer in base.layers[FINE_TUNE_FROM_LAYER:]:
        if isinstance(layer, keras.layers.BatchNormalization):
            layer.trainable = False  # estadísticas estables con lotes pequeños
    compile_model(model, FINE_TUNE_LR)
    model.fit(train_ds, validation_data=val_ds, epochs=fine_epochs, class_weight=weights)


def evaluate_keras(model, test_ds, classes) -> tuple[dict, list]:
    import numpy as np
    truth, predicted = [], []
    for images, labels in test_ds:
        truth += labels.numpy().tolist()
        predicted += np.argmax(model.predict(images, verbose=0), axis=1).tolist()
    return _summarize(truth, predicted, classes)


def _summarize(truth, predicted, classes) -> tuple[dict, list]:
    matrix = ds.confusion_matrix(truth, predicted, len(classes))
    result = ds.metrics_from_matrix(matrix, classes)
    result["recall_residuo_vs_sin_residuo"] = ds.residue_recall(matrix, classes, CLEAN_CLASS)
    result["matriz_confusion"] = {"filas_real_columnas_predicho": list(classes), "valores": matrix}
    return result, matrix


def _tf_interpreter(model_path: Path):
    import tensorflow as tf
    return tf.lite.Interpreter(model_path=str(model_path))


def evaluate_tflite(model_path: Path, test_items, classes, interpreter_factory=None) -> dict:
    """Evalúa el .tflite exportado con el cargador EXACTO de la Pi (``default_image_loader``)."""
    import numpy as np
    interpreter = (interpreter_factory or _tf_interpreter)(model_path)
    interpreter.allocate_tensors()
    inp = interpreter.get_input_details()[0]
    out = interpreter.get_output_details()[0]
    scale, zero = inp.get("quantization", (0.0, 0))
    shape = [int(v) for v in inp["shape"]]
    spec = InputSpec(shape[1], shape[2], np.dtype(inp["dtype"]).name, float(scale), int(zero))
    truth, predicted = [], []
    for path, label in test_items:
        interpreter.set_tensor(inp["index"], default_image_loader(path, spec))
        interpreter.invoke()
        truth.append(label)
        predicted.append(int(np.argmax(interpreter.get_tensor(out["index"]))))
    return _summarize(truth, predicted, classes)[0]


def export_models(model, out_dir: Path, train_items, int8: bool) -> dict:
    import tensorflow as tf
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "model.tflite").write_bytes(tf.lite.TFLiteConverter.from_keras_model(model).convert())
    files = {"model.tflite": {"tipo": "float32"}}
    if int8:
        paths = [str(p) for p, _ in train_items][:REPRESENTATIVE_SAMPLES]

        def representative():
            for path in paths:
                yield [tf.expand_dims(tf.constant(pi_normalized(path), dtype=tf.float32), 0)]

        quant = tf.lite.TFLiteConverter.from_keras_model(model)
        quant.optimizations = [tf.lite.Optimize.DEFAULT]
        quant.representative_dataset = representative
        quant.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
        quant.inference_input_type = tf.uint8
        quant.inference_output_type = tf.uint8
        (out_dir / "model_int8.tflite").write_bytes(quant.convert())
        files["model_int8.tflite"] = {"tipo": "uint8 cuantizado (entrada y salida)"}
    for name, info in files.items():
        info["sha256"] = sha256_of(out_dir / name)
        info["bytes"] = (out_dir / name).stat().st_size
    return files


def uses_realwaste(splits) -> bool:
    return any(p.name.startswith(ds.REALWASTE_PREFIX) for items in splits.values() for p, _ in items)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dataset", type=Path, default=Path("dataset"))
    parser.add_argument("--salida", type=Path, default=Path("models_out"))
    parser.add_argument("--semilla", type=int, default=42)
    parser.add_argument("--epocas", type=int, default=12)
    parser.add_argument("--epocas-afinado", type=int, default=0,
                        help="si > 0, afina desde la capa 100 de la base con lr=1e-5")
    parser.add_argument("--lote", type=int, default=16)
    parser.add_argument("--val", type=float, default=0.15)
    parser.add_argument("--test", type=float, default=0.15)
    parser.add_argument("--int8", action="store_true", help="exporta además model_int8.tflite (cuantizado)")
    parser.add_argument("--rapido", action="store_true",
                        help="comprobar el flujo: 1 época y pocas imágenes por clase")
    args = parser.parse_args(argv)
    if not 0 < args.val + args.test < 0.6:
        raise SystemExit("val + test debe estar entre 0 y 0.6")
    if args.rapido:
        args.epocas, args.epocas_afinado = QUICK_EPOCHS, 0
    return args


def build_metadata(args, classes, splits, files, keras_metrics, tflite_metrics, weights) -> dict:
    import tensorflow as tf
    from tensorflow import keras
    metadata = {
        "fecha_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "tensorflow": tf.__version__,
        "keras": keras.__version__,
        "arquitectura": "MobileNetV2 ImageNet + GAP + Dropout 0.2 + Dense softmax; afinado opcional desde la capa 100",
        "tamano_entrada": [INPUT_SIZE, INPUT_SIZE, 3],
        "normalizacion": NORMALIZATION_DESCRIPTION,
        "orden_color": "RGB",
        "redimensionado": RESIZE_DESCRIPTION,
        "clases": list(classes),
        "puede_dar_ok": CLEAN_CLASS in classes,
        "semilla": args.semilla,
        "epocas": args.epocas,
        "epocas_afinado": args.epocas_afinado,
        "modo_rapido": args.rapido,
        "particion": {k: {"total": len(v), "por_clase": ds.count_by_class(v, classes)} for k, v in splits.items()},
        "division": "por grupo: zona zNN entera (todas las clases) a un solo conjunto; nombres antiguos "
                    "por clase y objeto/escena; cada realwaste_* es su propio grupo",
        "pesos_clase": {classes[i]: w for i, w in weights.items()},
        "metricas_test_keras": keras_metrics,
        "metricas_test_tflite": tflite_metrics,
        "archivos": files,
    }
    if uses_realwaste(splits):
        metadata["atribucion"] = ATTRIBUTION_TEXT.strip()
    return metadata


def main(argv=None) -> int:
    args = parse_args(argv)
    import numpy as np
    import tensorflow as tf
    random.seed(args.semilla)
    np.random.seed(args.semilla)
    tf.random.set_seed(args.semilla)

    classes, files = list_images(args.dataset, QUICK_PER_CLASS if args.rapido else None, args.semilla)
    try:
        splits = ds.split_by_group(files, classes, args.semilla, args.val, args.test)
    except ValueError as error:
        raise SystemExit(f"ERROR: {error}") from error
    print("AVISO: RealWaste no da IDs de objeto; sus fotos se separan una a una y las métricas pueden ser "
          "optimistas. Valida siempre con fotos propias de objetos NUEVOS.")
    print({k: len(v) for k, v in splits.items()}, "clases:", classes)
    if not (splits["train"] and splits["val"] and splits["test"]):
        raise SystemExit("Alguno de los conjuntos train/val/test quedó vacío: faltan fotos o grupos")

    augment = build_augmentation()
    train_ds, val_ds, test_ds = (make_dataset(splits[k], k == "train", args.lote, args.semilla, augment)
                                 for k in ("train", "val", "test"))
    weights = ds.class_weights(ds.count_by_class(splits["train"], classes), classes)
    model, base = build_model(len(classes))
    train(model, base, train_ds, val_ds, weights, args.epocas, args.epocas_afinado)

    keras_metrics, _ = evaluate_keras(model, test_ds, classes)
    print(f"Test Keras: exactitud {keras_metrics['exactitud']:.3f}, F1 macro {keras_metrics['f1_macro']:.3f}")
    exported = export_models(model, args.salida, splits["train"], args.int8)
    tflite_metrics = {}
    for name in exported:
        tflite_metrics[name] = evaluate_tflite(args.salida / name, splits["test"], classes)
        print(f"Test {name}: exactitud {tflite_metrics[name]['exactitud']:.3f}, "
              f"F1 macro {tflite_metrics[name]['f1_macro']:.3f}")

    (args.salida / "labels.txt").write_text("\n".join(classes) + "\n", encoding="utf-8")
    metadata = build_metadata(args, classes, splits, exported, keras_metrics, tflite_metrics, weights)
    (args.salida / "metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    for name, info in exported.items():
        print(f"{name}: SHA-256 {info['sha256']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
