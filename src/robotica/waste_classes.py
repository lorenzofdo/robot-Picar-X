"""Clases de la inspección de residuos (constante compartida por la Pi y el entrenamiento).

El orden es fijo: fija el índice de salida del modelo y el orden de labels.txt.
Sin dependencias: se puede importar desde tools/ y desde las pruebas.
"""

from __future__ import annotations

CLEAN_CLASS = "sin_residuo"
WASTE_CLASSES = (
    CLEAN_CLASS,
    "carton_papel",
    "plastico",
    "metal",
    "vidrio",
    "organico",
    "textil",
    "otros_residuos",
)

# Correspondencia carpeta RealWaste (normalizada) -> clase del proyecto.
# Vegetation se excluye a propósito: podría confundirse con plantas vivas.
REALWASTE_TO_PROJECT = {
    "cardboard": "carton_papel",
    "paper": "carton_papel",
    "plastic": "plastico",
    "metal": "metal",
    "glass": "vidrio",
    "food organics": "organico",
    "textile trash": "textil",
    "miscellaneous trash": "otros_residuos",
}
REALWASTE_EXCLUDED = {"vegetation": "podría confundirse con plantas vivas"}
