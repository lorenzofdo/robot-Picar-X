"""Pregenera WAV de las frases oficiales sin interpolar texto externo."""
from __future__ import annotations

import argparse
import os
import re
import subprocess
from pathlib import Path

from robotica.voice import PHRASES

_SAFE = re.compile(r"^[\w áéíóúüñÁÉÍÓÚÜÑ.,:;!?-]{1,180}$")


def validate_phrase(text: str) -> None:
    if not isinstance(text, str) or text.startswith("-") or not _SAFE.fullmatch(text):
        raise ValueError("frase no segura para sintetizar")


def generate(directory: Path, *, phrases: dict[str, str] = PHRASES, runner=subprocess.run) -> dict:
    directory.mkdir(parents=True, exist_ok=True); total = 0
    for event, phrase in phrases.items():
        validate_phrase(phrase)
        output = directory / f"{event}.wav"
        temporary = output.with_name(output.name + ".tmp")
        try:
            with temporary.open("wb") as handle:
                runner(["espeak-ng", "--stdout", "-v", "es", "--", phrase], stdout=handle, check=True)
            os.replace(temporary, output)
        finally:
            temporary.unlink(missing_ok=True)
        total += output.stat().st_size
    return {"files": len(phrases), "bytes": total, "directory": str(directory)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--salida", type=Path, default=Path("assets/voz"))
    args = parser.parse_args()
    try: print(generate(args.salida))
    except (OSError, subprocess.SubprocessError, ValueError) as error: parser.error(str(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
