import builtins

BILINEAR = 2


class _Image:
    width, height = 8, 8

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def convert(self, mode):
        return self

    def resize(self, size, resample=None):
        self.width, self.height = size
        return self


def open(path):
    with builtins.open(path, "rb") as handle:
        if handle.read(3) != b"\xff\xd8\xff":
            raise OSError("cannot identify image file")
    return _Image()
