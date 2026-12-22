"""Benchmark pure Python XPBD vs DermaSim C++17 native solver on identical skin meshes."""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "blender_addon" / "dermasim"))
from bridge import DermaConfig, DermaPinchHandle, NativeSkinSolver


def make_grid(n: int):
    verts = np.zeros((n * n, 3), dtype=np.float32)
    pins = np.zeros(n * n, dtype=np.float32)
    for j in range(n):
        for i in range(n):
            idx = j * n + i
            verts[idx, 0] = i / (n - 1) - 0.5
            verts[idx, 1] = j / (n - 1) - 0.5
            if i == 0 or i == n - 1 or j == 0 or j == n - 1:
                pins[idx] = 1.0
    tris = []
    edges_set = set()
    for j in range(n - 1):
        for i in range(n - 1):
            v00 = j * n + i
            for a, b, c in ((v00, v00 + 1, v00 + n + 1), (v00, v00 + n + 1, v00 + n)):
                tris.append((a, b, c))
                for u, v in ((a, b), (b, c), (c, a)):
                    edges_set.add((min(u, v), max(u, v)))
    return verts, np.array(tris, dtype=np.uint32), pins, list(edges_set)


def python_xpbd_step_ms(verts: np.ndarray, pins: np.ndarray, edges: list[tuple[int, int]], substeps=6, iters=4) -> float:
    p = verts.copy()
    v = np.zeros_like(p)
    inv_m = np.where(pins > 0.5, 0.0, 1.0)
    rest_len = [float(np.linalg.norm(p[b] - p[a])) for a, b in edges]
    h = (1.0 / 60.0) / substeps
    alpha = 1.5e-4 / (h * h)

    t0 = time.perf_counter()
    for _ in range(substeps):
        prev = p.copy()
        p += v * h
        lam = [0.0] * len(edges)
        for _ in range(iters):
            for idx, (a, b) in enumerate(edges):
                w0, w1 = inv_m[a], inv_m[b]
                wsum = w0 + w1
                if wsum <= 0.0:
                    continue
                d = p[b] - p[a]
                length = math.sqrt(float(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]))
                if length < 1e-7:
                    continue
                C = length - rest_len[idx]
                dl = (-C - alpha * lam[idx]) / (wsum + alpha)
                lam[idx] += dl
                corr = (d / length) * dl
                if w0 > 0.0:
                    p[a] -= w0 * corr
                if w1 > 0.0:
                    p[b] += w1 * corr
        v = (p - prev) / h * 0.96
    return (time.perf_counter() - t0) * 1000.0


def main():
    print("=== Pure Python XPBD (Edge-Only) vs DermaSim C++17 (Full Skin + Area + Strain) ===")
    for n in (30, 50):
        verts, tris, pins, edges = make_grid(n)
        py_ms = python_xpbd_step_ms(verts, pins, edges)

        cfg = DermaConfig(1.5e-4, 4.0e-4, 2.0e-3, 2.5e-4, 4.5e-2, 0.05, 6, 4, 1, 4.5)
        solver = NativeSkinSolver(verts, tris, pins, config=cfg)
        h = DermaPinchHandle()
        h.pos[:] = (0.12, 0.0, 0.03)
        h.restPos[:] = (0.0, 0.0, 0.0)
        h.radius = 0.25
        h.stiffness = 0.85
        h.active = 1
        solver.set_pinch_handles([h])
        for _ in range(3):
            solver.step(1.0 / 60.0)
        times = [solver.step(1.0 / 60.0).lastStepMs for _ in range(20)]
        cpp_ms = float(np.mean(times))
        print(
            f"Mesh {n}x{n} ({n*n:4d} verts, {len(edges):5d} edges): "
            f"Python={py_ms:7.2f} ms | C++17={cpp_ms:5.3f} ms | Speedup={py_ms / cpp_ms:6.1f}x"
        )
        solver.close()


if __name__ == "__main__":
    main()
