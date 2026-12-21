#!/usr/bin/env python3
"""Barrido del modo BÚSQUEDA en simulación (reloj falso, sin hardware ni red).

Ejecuta N semillas por escenario sobre el mundo simulado (robotica.search_sim.SCENARIOS) y mide si el
robot se queda pillado o parado sin motivo: fin y motivo, esquivas/recuperaciones, tiempo parado sin
motivo (sin inspeccionar, esperar aviso ni fin), máximo intervalo parado, contactos, separación mínima,
cobertura (celdas de 20 cm), basuras encontradas y tiempo hasta la primera. Uso:
    python tools/barrido_busqueda.py --escenario todos --semillas 8 --segundos 240 --json salida.json
"""

from __future__ import annotations

import argparse
import json
import random
import sys
import tempfile
from dataclasses import asdict, dataclass, replace
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "src"))

from robotica.explore import S_INSPECT, S_WAIT  # noqa: E402
from robotica.search_runner import SearchConfig, search_explore_config  # noqa: E402
from robotica.search_types import HomingConfig  # noqa: E402
from robotica.search_sim import SCENARIOS, SearchWorld, SearchWorldConfig, scenario_layout  # noqa: E402
from robotica.search_sim_ai import build_sim_runner  # noqa: E402
from robotica.stop_arbiter import StopArbiter  # noqa: E402
from robotica.zones import load_zones  # noqa: E402

ZONAS = RAIZ / "config" / "zonas.example.json"
SEPARACION_OBJETIVO_CM = 5.0
MOVIMIENTO_MIN_CM = 0.05  # menos que esto entre ciclos = parado
ESTADOS_CON_MOTIVO = frozenset({S_INSPECT, S_WAIT})  # parar aquí es lo esperado


class _Reloj:
    def __init__(self) -> None:
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t

    def esperar(self, dt: float) -> None:
        self.t += dt


class _Voz:
    def say(self, event: str, **params: object) -> None:
        return None


@dataclass
class MedidorParada:
    """Acumula el tiempo parado sin motivo a partir de muestras (dt, se_movio, estado)."""

    total_s: float = 0.0
    maximo_s: float = 0.0
    _racha_s: float = 0.0

    def muestra(self, dt: float, se_movio: bool, estado: str | None) -> None:
        if dt <= 0:
            return
        if se_movio or estado in ESTADOS_CON_MOTIVO:
            self._racha_s = 0.0
            return
        self._racha_s += dt
        self.total_s += dt
        self.maximo_s = max(self.maximo_s, self._racha_s)


@dataclass(frozen=True)
class Resultado:
    escenario: str
    semilla: int
    fin: str  # TIEMPO | ATASCADO | STOPPED... | ERROR...
    motivo: str
    duracion_s: float
    esquivas: int
    recuperaciones: int  # veces que dijo ATASCADO e inició recuperación
    parado_sin_motivo_s: float
    parado_max_s: float
    contactos: int
    sep_global_cm: float
    sep_bajos_cm: float
    cobertura_pct: float
    basuras_encontradas: int
    basuras_total: int
    falsas_basuras: int
    primera_basura_s: float | None
    recorrido_cm: float = 0.0

    @property
    def atascado(self) -> bool:
        return self.fin == "ATASCADO"


def clasificar_fin(salida: str) -> str:
    return "ATASCADO" if "ATASCADO" in salida else "TIEMPO" if "TIEMPO_AGOTADO" in salida else salida.split(":")[0][:20]


def _estado_ultimo_ciclo(antes: dict[str, int], ahora: dict[str, int]) -> str | None:
    return next((k for k, v in ahora.items() if v > antes.get(k, 0)), None)


def ejecutar_semilla(semilla: int, *, escenario: str = "defecto", segundos: float = 240.0,
                     fallos: float = 0.3, layout: SearchWorldConfig | None = None) -> Resultado:
    base = layout or scenario_layout(escenario, invalid_prob=fallos)
    layout = replace(base, seed=semilla)
    reloj, voz = _Reloj(), _Voz()
    mundo = SearchWorld(layout, clock=reloj)
    # Sin vuelta a la salida: el barrido mide la búsqueda (parado, roces, cobertura).
    config = SearchConfig(explore=search_explore_config(cruise=0.5, max_s=segundos),
                          homing=HomingConfig(enabled=False))
    runner, kit = build_sim_runner(mundo, Path(tempfile.mkdtemp(prefix="barrido-busqueda-")),
                                   zones=load_zones(ZONAS), config=config, voice=voz, arbiter=StopArbiter(),
                                   clock=reloj, wait=reloj.esperar, inline=True, rng=random.Random(semilla))
    t0, hooks, persona = reloj.t, kit["hooks"], kit["hooks"].on_cycle
    medidor, estado = MedidorParada(), {"t": t0, "viajado": 0.0, "estados": {}, "incid": 0}
    halladas: set[tuple[float, float]] = set()
    falsas, primera = [0], [None]

    def ciclo() -> None:
        persona()
        stats = runner.stats
        dt = reloj.t - estado["t"]
        moved = mundo.travelled_cm - estado["viajado"] > MOVIMIENTO_MIN_CM
        medidor.muestra(dt, moved, _estado_ultimo_ciclo(estado["estados"], stats.states))
        if stats.incidents > estado["incid"]:
            truth = mundo.visible_residue()
            if truth is None:
                falsas[0] += stats.incidents - estado["incid"]
            elif (truth.x, truth.y) not in halladas:
                halladas.add((truth.x, truth.y))
                primera[0] = primera[0] if primera[0] is not None else reloj.t - t0
        estado.update(t=reloj.t, viajado=mundo.travelled_cm, estados=dict(stats.states), incid=stats.incidents)

    hooks.on_cycle = ciclo
    salida = runner.run()
    stats = runner.stats
    return Resultado(escenario, semilla, clasificar_fin(salida), salida[:100], round(reloj.t - t0, 1), stats.dodges,
                     stats.unstuck, round(medidor.total_s, 2), round(medidor.maximo_s, 2), len(mundo.collision_events),
                     round(mundo.min_clearance_cm, 1), round(mundo.low_min_clearance_cm, 1),
                     round(100.0 * mundo.coverage_fraction(), 1), len(halladas), len(layout.residues), falsas[0],
                     primera[0] if primera[0] is None else round(primera[0], 1), round(mundo.travelled_cm))


def _media(valores: list[float]) -> float | None:
    return round(sum(valores) / len(valores), 2) if valores else None


def agregar(resultados: list[Resultado]) -> dict[str, object]:
    """Resumen sobre las semillas de UN escenario."""
    n = len(resultados)
    primeras = [r.primera_basura_s for r in resultados if r.primera_basura_s is not None]
    return {
        "semillas": n, "atascados": sum(r.atascado for r in resultados),
        "fin": {fin: sum(r.fin == fin for r in resultados) for fin in sorted({r.fin for r in resultados})},
        "esquivas_media": _media([r.esquivas for r in resultados]),
        "recuperaciones_media": _media([r.recuperaciones for r in resultados]),
        "parado_sin_motivo_media_s": _media([r.parado_sin_motivo_s for r in resultados]),
        "parado_max_s": max((r.parado_max_s for r in resultados), default=0.0),
        "contactos_total": sum(r.contactos for r in resultados),
        "sep_global_min_cm": min((r.sep_global_cm for r in resultados), default=None),
        "cobertura_media_pct": _media([r.cobertura_pct for r in resultados]),
        "basuras_media": _media([r.basuras_encontradas for r in resultados]),
        "basuras_total": resultados[0].basuras_total if resultados else 0,
        "falsas_basuras_total": sum(r.falsas_basuras for r in resultados),
        "primera_basura_media_s": _media(primeras), "sin_ninguna_basura": n - len(primeras),
    } if n else {"semillas": 0}


def formatear_tabla(por_escenario: dict[str, list[Resultado]]) -> str:
    cab = ("escenario sem atasc esq recup parado_s parado_max contactos sep_min cob% basuras 1a_s").split()
    filas = []
    for nombre, rs in por_escenario.items():
        a = agregar(rs)
        filas.append([nombre, str(a["semillas"]), str(a["atascados"]), str(a["esquivas_media"]),
                      str(a["recuperaciones_media"]), str(a["parado_sin_motivo_media_s"]), str(a["parado_max_s"]),
                      str(a["contactos_total"]), str(a["sep_global_min_cm"]), str(a["cobertura_media_pct"]),
                      f"{a['basuras_media']}/{a['basuras_total']}", str(a["primera_basura_media_s"])])
    anchos = [max(len(c), *(len(f[i]) for f in filas)) for i, c in enumerate(cab)]
    lineas = [" ".join(c.rjust(w) for c, w in zip(cab, anchos))]
    lineas += [" ".join(c.rjust(w) for c, w in zip(f, anchos)) for f in filas]
    return "\n".join(lineas)


def informe(por_escenario: dict[str, list[Resultado]], *, segundos: float, fallos: float) -> dict[str, object]:
    return {"parametros": {"segundos": segundos, "fallos": fallos},
            "escenarios": {n: {"resumen": agregar(rs), "ejecuciones": [asdict(r) for r in rs]}
                           for n, rs in por_escenario.items()}}


def _escenarios(texto: str) -> list[str]:
    nombres = list(SCENARIOS) if texto == "todos" else [t.strip() for t in texto.split(",") if t.strip()]
    desconocidos = [n for n in nombres if n not in SCENARIOS]
    if desconocidos or not nombres:
        raise ValueError(f"escenarios desconocidos {desconocidos}; válidos: {', '.join(SCENARIOS)}, todos")
    return nombres


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--escenario", default="todos", help="nombre(s) separados por coma o 'todos': " + ", ".join(SCENARIOS))
    ap.add_argument("--semillas", type=int, default=8)
    ap.add_argument("--segundos", type=float, default=240.0)
    ap.add_argument("--fallos", type=float, default=0.3, help="prob. de eco inválido aleatorio")
    ap.add_argument("--json", type=Path, default=None, help="guarda el informe completo en este archivo")
    args = ap.parse_args(argv)
    if args.semillas < 1 or args.segundos <= 0 or not 0.0 <= args.fallos <= 1.0:
        ap.error("semillas >= 1, segundos > 0 y fallos en [0, 1]")
    try:
        nombres = _escenarios(args.escenario)
    except ValueError as error:
        ap.error(str(error))
    por_escenario = {n: [ejecutar_semilla(s, escenario=n, segundos=args.segundos, fallos=args.fallos)
                         for s in range(1, args.semillas + 1)] for n in nombres}
    print(formatear_tabla(por_escenario))
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(informe(por_escenario, segundos=args.segundos, fallos=args.fallos),
                                        ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
