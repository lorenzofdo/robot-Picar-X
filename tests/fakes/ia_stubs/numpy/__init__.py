"""Sustituto MÍNIMO de numpy: solo lo que usa ``vision_model.default_image_loader`` con entrada float32.

Solo se pone en el camino si numpy o Pillow reales no están instalados (ver la prueba E2E).
"""

float32 = "float32"
newaxis = None


class _Array:
    def __init__(self, shape):
        self.shape = shape

    def __truediv__(self, other):
        return self

    def __add__(self, other):
        return self

    def __getitem__(self, key):
        return _Array((1, *self.shape))

    def astype(self, dtype):
        return self


def asarray(image, dtype=None):
    return _Array((image.height, image.width, 3))
