from priorfit import *
from scipy.spatial.transform import Rotation


def samples(d, h=5):
    w = d[:, 11:14]
    r = d[:, 14:18] / 2900
    v = Rotation.from_quat(d[:, 4:8]).inv().apply(d[:, 8:11])
    n = len(w) - h
    f = (r**2) @ S
    x = sum(0.5 * (f[i : n + i] + f[i + 1 : n + i + 1]) for i in range(h)) / h
    dy = (w[h:] - w[:-h]) / (0.01 * h)
    dy[:, 2] -= 3 * (r[h:] - r[:-h]) @ S[:, 2] / (0.01 * h)
    return np.c_[x, v[:-h], w[:-h], np.ones(n)], dy


if __name__ == "__main__":
    for name, d in dataset("train"):
        x, y = samples(d)
        b = np.linalg.lstsq(x, y, rcond=None)[0]
        print(
            name,
            b[[0, 1, 4, 6], 0].round(2),
            b[[0, 1, 3, 7], 1].round(2),
            np.std(y - x @ b, axis=0).round(1),
        )
