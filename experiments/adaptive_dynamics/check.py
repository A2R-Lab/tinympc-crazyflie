"""Independent numerical checks for the motor-level desktop controller."""

import ctypes as ct
import json
import tempfile

import numpy as np
from bank29 import DEFAULT, costs, dynamics, riccati, sensitivity
from sim29 import (
    PLANTS,
    ROOT,
    SCALES,
    F,
    Plant,
    build,
    calibrated,
    equilibrium,
    load,
    reference,
    trial,
)


def dense(x, ff, a, b, p):
    # Eliminate the state trajectory to form the dense 48-variable QP.
    q, r = costs(DEFAULT)
    M = np.kron(np.eye(12), r)
    g = np.zeros(48)
    D = np.zeros((16, 48))
    for k in range(12):
        x = a[k] @ x
        D = a[k] @ D
        D[:, 4 * k : 4 * k + 4] += b[k]
        weight = q if k < 11 else p[12]
        M += D.T @ weight @ D
        g += D.T @ weight @ x
    nominal = ff.ravel().astype(float)
    z = np.clip(nominal, 0, 1)
    y = np.zeros(48)
    for _ in range(5):
        u = nominal + np.linalg.solve(M, 2 * (z - nominal - y) - g)
        z = np.clip(u + y, 0, 1)
        y += u - z
    return z.reshape(12, 4)


def check_qp(lib, ref):
    lib.qp_test.argtypes = [ct.c_int, F, F, F]
    a, b, _ = dynamics(ref, np.zeros(16))
    _, p = riccati(a, b, DEFAULT)
    rng = np.random.default_rng(874)
    errors = []
    active = 0
    for k in (0, 1, 2, 3, 110, 185, 222, 399, 400, 675, 799):
        for mag in (0.01, 0.3, 2, 5):
            x = (mag * rng.normal(size=16)).astype("f")
            ff = (0.5 + 0.25 * rng.normal(size=(12, 4))).astype("f")
            out = np.empty_like(ff)
            assert lib.qp_test(k, x, ff, out) == 0
            target = dense(x, ff, a[k:], b[k:], p[k:])
            errors.append(float(abs(target - out).max()))
            active += int(((target == 1) | (target == 0)).sum())
            assert (out >= 0).all() and (out <= 1).all()
    assert active and max(errors) < 2e-5, (active, max(errors))
    return {
        "cases": len(errors),
        "active_box_entries": active,
        "max_difference": max(errors),
    }


def check_loop(lib, ref):
    per_plant = {}
    kv, _ = riccati(*dynamics(ref, np.zeros(16))[:2], DEFAULT)
    for name in PLANTS:
        plant = calibrated() if name == "r26" else Plant(name)
        speeds, cmd = equilibrium(plant)
        state = np.r_[0, 0, 0.35, np.zeros(6), 1.0, np.zeros(3), speeds * 2900]
        np.testing.assert_allclose(plant.step(state, command=cmd), state, atol=1e-9)
        fixed, x, z = trial(lib, SCALES[-1], name, 0, detail=True)
        learned, y, w = trial(lib, SCALES[-1], name, 7, detail=True)
        assert fixed["rc"] == learned["rc"] == 0
        # Commands are applied one tick later, with exactly the C output.
        np.testing.assert_array_equal(x[1:, 16:], z[:, :4])
        np.testing.assert_array_equal(y[1:, 16:], w[:, :4])
        np.testing.assert_array_equal(x[:25], y[:25])
        assert (w[399:, 13:] == w[399, 13:]).all() and (z[:, 13:] == z[0, 13:]).all()
        assert np.max(abs(z[:, 0:4] - w[:, 0:4])) > 1.0e-4
        d = np.array(learned["shift"])
        approx = kv + (d @ sensitivity(DEFAULT)[1:, 320:])
        exact, _ = riccati(*dynamics(ref, d)[:2], DEFAULT)
        err = lambda v, exact=exact: float(
            np.linalg.norm(v[400:800, :64] - exact[400:800, :64])
            / np.linalg.norm(exact[400:800, :64])
        )
        per_plant[name] = {
            "nominal_gain_error": err(kv),
            "taylor_gain_error": err(approx),
            "max_command_change_between_policies": float(
                abs(w[:, :4] - z[:, :4]).max()
            ),
        }
        assert err(approx) < err(kv)
    return per_plant


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        scale = SCALES[-1]
        lib = load(build(tmp, scale, test=True))
        ref = reference(scale)
        report = {"qp": check_qp(lib, ref), "closed_loop": check_loop(lib, ref)}
    print(json.dumps(report, indent=2))
    (ROOT / "results/r29_checks.json").write_text(json.dumps(report, indent=2) + "\n")
