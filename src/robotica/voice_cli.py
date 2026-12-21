"""Prueba de banco de la voz: dice frases sin mover nada.

    python -m robotica.voice_cli --frase EN_MARCHA
    python -m robotica.voice_cli --todas [--modo espeak] [--categoria plastico]
"""

from __future__ import annotations

import argparse
import logging
import sys

from robotica.voice import EVENTS, MODES, build_voice

JOIN_TIMEOUT_S = 30.0


def _parse(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Prueba de banco de la voz (sin motores).")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--frase", choices=EVENTS, help="evento a decir")
    group.add_argument("--todas", action="store_true", help="dice todas las frases")
    parser.add_argument("--modo", choices=MODES, default="auto", help="backend (por defecto auto)")
    parser.add_argument("--categoria", default="carton_papel",
                        help="categoría para BASURA (clave de waste_classes)")
    parser.add_argument("--sin-voz", action="store_true", help="equivale a --modo off")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = _parse(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    voice = build_voice("off" if args.sin_voz else args.modo)
    events = EVENTS if args.todas else (args.frase,)
    try:
        for event in events:
            voice.say(event, categoria=args.categoria)
            # Espera entre frases: el antirrepetición no importa, son eventos distintos.
            if not voice.join(JOIN_TIMEOUT_S):
                print("La voz no terminó a tiempo.", file=sys.stderr)
                return 1
        if not voice.enabled:
            print("La voz se desactivó por fallos del backend.", file=sys.stderr)
            return 1
    finally:
        voice.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
