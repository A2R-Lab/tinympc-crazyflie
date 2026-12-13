from pathlib import Path
import numpy as np

S = np.array([[-1, -1, 1, 1], [-1, 1, 1, -1], [-1, 1, -1, 1]]).T


def dataset(split):
    for f in sorted(Path("data/raw", split).glob("*.csv")):
        z = np.loadtxt(f, delimiter=",", skiprows=1)
        assert np.isfinite(z).all() and np.max(abs(np.diff(z[:, 0]) - 0.01)) < 1e-8
        yield f.stem, z


def fit(l=0):
    rows = []
    for name, d in dataset("train"):
        w = d[:, 11:14]
        u = d[:, 14:18] / 2900
        y = np.diff(w, axis=0)
        z = (u * u) @ S
        f = 0.005 * (z[1:] + z[:-1])
        y[:, 2] -= 3.0 * np.diff(u @ S[:, 2])
        y -= (
            0.01
            * np.array([-0.48, 0.5, -0.06])
            * np.roll(w[:-1], 1, 1)
            * np.roll(w[:-1], 2, 1)
        )
        if l:
            f = f[l:] - f[:-l]
            y = y[l:] - y[:-l]
        rows.append(np.sum(f * y, 0) / np.sum(f * f, 0))
    print(l, np.array(rows).round(1) if l == 3 else "", np.median(rows, 0))


if __name__ == "__main__":
    for l in [0, 1, 2, 3, 4, 5, 10]:
        fit(l)
