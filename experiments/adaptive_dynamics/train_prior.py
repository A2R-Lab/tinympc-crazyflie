from features import *
import json


def train():
    xs = []
    ys = []
    for name, d in dataset("train"):
        x, y = samples(d, 3)
        w = x[:, 6:9]
        y -= (
            np.roll(w, 1, axis=1)
            * np.roll(w, 2, axis=1)
            * np.array([-0.48, 0.5, -0.06])
        )
        xs.append(x)
        ys.append(y)
    x = np.vstack(xs)
    y = np.vstack(ys)
    theta = []
    for j in range(3):
        f = x[:, [j, 4 if j == 0 else 3, 6 + j, -1]].copy()
        f[:, 0] *= 10
        f[:, 2] /= 3
        if j == 1:
            f[:, 1] *= -1
        if j == 2:
            f[:, 1] = 0
        theta.append(np.linalg.lstsq(f, y[:, j], rcond=None)[0])
    theta = np.stack(theta)
    theta[2, 2] = min(0, theta[2, 2])
    np.savetxt("results/prior.txt", theta)
    Path("src/train26.h").write_text(
        "#pragma once\nstatic const float prior26[3][4]={\n"
        + ",\n".join("{" + ",".join("%.9ef" % v for v in r) + "}" for r in theta)
        + "};\n"
    )
    print(theta)


if __name__ == "__main__":
    train()
