"""Hover deviation dynamics. One common Riccati factor for all ADMM stages."""

from pathlib import Path
from priorfit import S, np
from scipy.linalg import solve_discrete_are, expm
import json

T = np.loadtxt("results/prior.txt")
model = json.loads(Path("sources/brushless_models.json").read_text())[
    "crazyflow_cf21B_500"
]
rpm_scale = 2900 * 30 / np.pi
hover = np.roots([*model["F_N"][:0:-1], -model["mass_kg"] * 9.81 / 4]).max() / rpm_scale
vertical = (
    np.polynomial.polynomial.polyval(
        hover * rpm_scale, np.polynomial.polynomial.polyder(model["F_N"])
    )
    * rpm_scale
    / model["mass_kg"]
)
D = 11


def factors(d):
    A = np.zeros((20, 20))
    I = np.eye(3)
    A[:3, 3:6] = A[6:9, 9:12] = I
    A[3, 7] = 9.81
    A[4, 6] = -9.81
    A[5, 12:16] = vertical
    A[9, 4] = T[0, 1]
    A[10, 3] = -T[1, 1]
    A[9:12, 9:12] = np.diag(T[:, 2] / 3)
    A[9:12, 12:16] = np.diag(2 * hover * T[:, 0] * 10 * (1 + d[:3])) @ S.T
    rate = 1 / (0.05 * (1 + d[7:11]))
    A[12:16, 12:16] = -np.diag(rate)
    A[12:16, 16:20] = np.diag(rate * (1 + d[3:7]))
    A[11] += 3 * S[:, 2] @ A[12:16]
    M = expm(0.01 * A)
    a, b = M[:16, :16], M[:16, 16:]
    Q = np.diag([8, 8, 12, 2, 2, 3, 6, 6, 2, 0.1, 0.1, 0.15, 1, 1, 1, 1])
    R = np.eye(4) * (3 + 2)  # R + rho I
    P = solve_discrete_are(a, b, Q, R)
    V = np.linalg.inv(R + b.T @ P @ b)
    K = V @ b.T @ P @ a
    return np.concatenate([v.ravel() for v in (a, b, K, V)])


def bank():
    h = 0.0001
    return np.vstack(
        [factors(np.zeros(D))]
        + [(factors(d) - factors(-d)) / (2 * h) for d in h * np.eye(D)]
    )


def separate(f):
    return [
        x.reshape(s)
        for x, s in zip(
            np.split(f, [256, 320, 384]), [(16, 16), (16, 4), (4, 16), (4, 4)]
        )
    ]


if __name__ == "__main__":
    b = bank()
    with open("src/cache_data.h", "w") as f:
        f.write(
            "#pragma once\n#define HOVER26 %.9ef\nstatic const float bank26[12][400]={\n"
            % hover
        )
        for row in b:
            f.write(
                "{"
                + ",\n".join(
                    ",".join("%.9ef" % x for x in part) for part in np.split(row, 25)
                )
                + "},\n"
            )
        f.write("};\n")
    print("hover normalized, vertical slope:", hover, vertical)
