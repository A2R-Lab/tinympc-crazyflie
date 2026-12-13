"""Path factors and the hover sensitivities for the new direct-control weights."""

import sys
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are

from functools import lru_cache

from bank28 import N, dynamics, emit
from bank28 import Q as Q28

from cache import hover

DEFAULT = (50, 150, 12)


def costs(weights):
    pos, penalty, yaw = weights
    q = Q28.copy()
    q[:3, :3] *= pos
    q[8, 8] *= yaw
    return q, (penalty + 2.0) * np.eye(4)


def riccati(a, b, weights):
    q, r = costs(weights)
    p = np.empty((len(a) + 1, 16, 16))
    p[-1] = solve_discrete_are(a[-1], b[-1], q, r)
    kv = np.empty((len(a), 80))
    for i in reversed(range(len(a))):
        bt = b[i].T @ p[i + 1]
        v = np.linalg.inv(r + bt @ b[i])
        k = v @ bt @ a[i]
        kv[i, :64] = k.ravel()
        kv[i, 64:] = v.ravel()
        y = q + a[i].T @ p[i + 1] @ (a[i] - b[i] @ k)
        p[i] = (y + y.T) / 2
    return kv, p


def hover_factor(d, weights):
    a, b, _ = dynamics(np.zeros((1, 12)), d, N)
    kv, _ = riccati(a[:1], b[:1], weights)
    return np.r_[a[0].ravel(), b[0].ravel(), kv[0]]


@lru_cache
def sensitivity(weights):
    eps = 1e-4
    f = lambda v: hover_factor(v, weights)
    return np.vstack(
        [f(np.zeros(16))] + [(f(v) - f(-v)) / (2 * eps) for v in eps * np.eye(16)]
    )


def generate(ref, directory, weights=DEFAULT):
    a, b, c = dynamics(ref, np.zeros(16))
    kv, p = riccati(a, b, weights)
    ah, bh, ch = dynamics(np.zeros((1, 12)), np.zeros(16), N)
    _, ph = riccati(ah[:1], bh[:1], weights)
    ab = np.c_[a[::4].reshape(-1, 256), b[::4].reshape(-1, 64)]
    h = sensitivity(weights)
    with (directory / "cache_data.h").open("w") as fp:
        fp.write(f"#pragma once\n#define HOVER26 {hover:.9e}f\n")
        emit(fp, "bank26", h[:12])
    with (directory / "extra28.h").open("w") as fp:
        fp.write("#pragma once\n")
        emit(fp, "extra28", h[12:])
        # The inverse motor plan carries trim. The R28 affine path is unused.
        emit(fp, "pcHover", ph[1] @ ch[0])
        emit(fp, "cHover", ch[0])
    with (directory / "trajectory28.h").open("w") as fp:
        fp.write("#pragma once\n")
        emit(fp, "ab28", ab)
        emit(fp, "kv28", kv)
        emit(fp, "pc28", (p[1:] @ c)[2::4].reshape(-1, 48))
        emit(fp, "acc28", c[::4].reshape(-1, 48))
