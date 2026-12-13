"""Precompute path-dependent linearizations for the 16-state hybrid controller.
Run from research/rpm-id. The trajectory planner supplies the nominal motion.
"""

import sys
from pathlib import Path

import numpy as np
from scipy.linalg import expm, solve_discrete_are
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
from reference import path27

from cache import S, T, factors, hover, vertical

N = 812
H = 12
Q = np.diag([8, 8, 12, 2, 2, 3, 6, 6, 2, 0.1, 0.1, 0.15, 1, 1, 1, 1])
R = 5 * np.eye(4)


def geom(q):
    roll, pitch, _ = q[:, 6:9].T
    c, s = np.cos(roll), np.sin(roll)
    t = np.tan(pitch)
    h = 1 / np.cos(pitch)
    a, b, r = q[:, 9:12].T
    euler = np.c_[a + s * t * b + c * t * r, c * b - s * r, s * h * b + c * h * r]
    rot = Rotation.from_euler("xyz", q[:, 6:9]).as_matrix()
    v = (rot.transpose(0, 2, 1) @ q[:, 3:6, None])[:, :, 0]
    return rot[:, :, 2], euler, v


def dynamics(ref, d, group=4):
    # Heading-local perturbations. Coordinates rotate between the current and next reference yaw.
    p = np.vstack([ref, np.tile(ref[-1], (N + 1 - len(ref), 1))])
    vel = p[:, 3:6]
    acc = np.gradient(vel, 0.01, axis=0)
    acc[:, 2] += 9.81
    thrust = np.linalg.norm(acc, axis=1)
    ids = np.minimum(np.arange(N) // group * group + group // 2, N - 1)
    q = p[ids].copy()
    c = np.cos(q[:, 8])
    s = np.sin(q[:, 8])
    vx = q[:, 3].copy()
    vy = q[:, 4].copy()
    q[:, 3] = c * vx + s * vy
    q[:, 4] = -s * vx + c * vy
    q[:, 8] = 0
    yawdot = (np.gradient(p[:, 8], 0.01))[ids]
    z, _, _ = geom(q)
    A = np.zeros((N, 23, 23))
    A[:, :3, 3:6] = np.eye(3)
    for j in (0, 3):
        A[:, j, j + 1] = yawdot
        A[:, j + 1, j] = -yawdot
    A[:, 3:6, 12:16] = (
        z[:, :, None] * vertical * np.sqrt(thrust[ids, None, None] / 9.81)
    )
    air = T[:2, 1] * (1 + d[11:13])
    for i in range(3, 12):
        h = 1e-5
        diff = np.zeros_like(q)
        diff[:, i] = h
        plus = geom(q + diff)
        minus = geom(q - diff)
        dz, de, dv = [(u - w) / (2 * h) for u, w in zip(plus, minus)]
        A[:, 3:6, i] += dz * thrust[ids, None]
        A[:, 6:9, i] += de
        A[:, 9, i] += air[0] * dv[:, 1]
        A[:, 10, i] -= air[1] * dv[:, 0]
    A[:, 9:12, 9:12] += np.diag(T[:, 2] / 3 + 2 * d[13:16])
    for j, cc in enumerate([-0.48, 0.50, -0.06]):
        a = 9 + (j + 1) % 3
        b = 9 + (j + 2) % 3
        A[:, 9 + j, a] += cc * q[:, b]
        A[:, 9 + j, b] += cc * q[:, a]
    A[:, 9:12, 12:16] = np.sqrt(thrust[ids, None, None] / 9.81) * (
        np.diag(2 * hover * T[:, 0] * 10 * (1 + d[:3])) @ S.T
    )
    rate = 1 / (0.05 * (1 + d[7:11]))
    A[:, 12:16, 12:16] = -np.diag(rate)
    A[:, 12:16, 16:20] = np.diag(rate * (1 + d[3:7]))
    A[:, 11, :] += 3 * (S[:, 2] @ A[:, 12:16, :])
    A[:, 9:12, 20:23] = np.eye(3)
    # Discretize only distinct stages. The last three columns map constant bias.
    disc = expm(0.01 * A[::group])[np.arange(N) // group]
    return disc[:, :16, :16], disc[:, :16, 16:20], disc[:, :16, 20:23]


def riccati(a, b):
    n = len(a)
    P = np.empty((n + 1, 16, 16))
    K = np.empty((n, 4, 16))
    V = np.empty((n, 4, 4))
    P[-1] = solve_discrete_are(a[-1], b[-1], Q, R)
    for i in range(n - 1, -1, -1):
        x = b[i].T @ P[i + 1]
        V[i] = np.linalg.inv(R + x @ b[i])
        K[i] = V[i] @ x @ a[i]
        y = Q + a[i].T @ P[i + 1] @ (a[i] - b[i] @ K[i])
        P[i] = 0.5 * (y + y.T)
    return K, V, P


def table(ref, d=None, group=4):
    a, b, c = dynamics(ref, np.zeros(16) if d is None else d, group)
    k, v, p = riccati(a, b)
    return np.concatenate([x.reshape(N, -1) for x in (a, b, k, v)], 1), p[1:] @ c, c


def hoverbank(d):
    f, _, _ = table(np.zeros((1, 12)), d, group=N)
    return f[0]


def emit(fp, name, a):
    fp.write("static const float " + name + "".join(f"[{i}]" for i in a.shape) + "={\n")
    for x in a:
        fp.write(
            "{"
            + ",\n".join(
                ",".join(f"{v if abs(v) > 1e-28 else 0:.9e}f" for v in x[i : i + 12])
                for i in range(0, len(x), 12)
            )
            + "},\n"
        )
    fp.write("};\n")


def generate(ref=None, directory=HERE / "src"):
    f, h, c = table(path27() if ref is None else ref)
    fh, hh, ch = table(np.zeros((1, 12)), group=N)
    np.testing.assert_allclose(fh[0], factors(np.zeros(11)), atol=1e-8)
    eps = 1e-4
    newterms = np.stack(
        [(hoverbank(u) - hoverbank(-u)) / (2 * eps) for u in np.eye(16)[11:] * eps]
    )
    with (directory / "extra28.h").open("w") as fp:
        fp.write("#pragma once\n")
        emit(fp, "extra28", newterms)
        emit(fp, "pcHover", hh[0])
        emit(fp, "cHover", ch[0])
    with (directory / "trajectory28.h").open("w") as fp:
        fp.write("#pragma once\n")
        emit(fp, "ab28", f[::4, :320])
        emit(fp, "kv28", f[:, 320:])
        # P[i+1]*C_i and C_i sampled at the center of each held geometry block.
        emit(fp, "pc28", h[2::4].reshape(-1, 48))
        emit(fp, "acc28", c[::4].reshape(-1, 48))
    return f, h, c


if __name__ == "__main__":
    generate()
