"""Carga HTTP local y acotada para los paneles de la Pi."""
from __future__ import annotations

import argparse
import concurrent.futures
import http.client
import statistics
import time
from pathlib import Path


def request_once(host: str, port: int, path: str, timeout: float = 2.0) -> float:
    if host not in {"127.0.0.1", "localhost"}:
        raise ValueError("solo se permite HTTP local")
    start = time.monotonic()
    connection = http.client.HTTPConnection(host, port, timeout=timeout)
    try:
        connection.request("GET", path)
        response = connection.getresponse()
        response.read()
        if not 200 <= response.status < 400:
            raise RuntimeError(f"HTTP_{response.status}")
    finally:
        connection.close()
    return (time.monotonic() - start) * 1000


def run_load(host: str, port: int, path: str, *, requests: int, workers: int) -> dict:
    if requests < 1 or workers < 1:
        raise ValueError("requests y workers deben ser positivos")
    timings: list[float] = []; errors = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        futures = [pool.submit(request_once, host, port, path) for _ in range(requests)]
        for future in futures:
            try: timings.append(future.result())
            except (OSError, RuntimeError): errors += 1
    ordered = sorted(timings)
    p95 = ordered[max(0, int(len(ordered) * .95) - 1)] if ordered else None
    return {"requests": requests, "ok": len(timings), "errors": errors,
            "mean_ms": round(statistics.mean(timings), 2) if timings else None,
            "p95_ms": round(p95, 2) if p95 else None}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--puerto", type=int, required=True); parser.add_argument("--ruta", default="/")
    parser.add_argument("--requests", type=int, default=20); parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--markdown", type=Path, required=True)
    args = parser.parse_args()
    report = run_load("127.0.0.1", args.puerto, args.ruta, requests=args.requests, workers=args.workers)
    args.markdown.write_text("# Carga HTTP local\n\n" + "\n".join(f"- **{k}**: {v}" for k, v in report.items()) + "\n", encoding="utf-8")
    print(report); return 0


if __name__ == "__main__":
    raise SystemExit(main())
