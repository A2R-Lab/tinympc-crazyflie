"""Motor-level closed-loop desktop tests, from experiments/adaptive_dynamics."""

import json
import ctypes as ct
import subprocess
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent

from reference import path27
from bank28 import geom
from bank29 import DEFAULT, generate
from scipy.optimize import brentq

from rpm_plant import Plant
from rpm_plant import S
from bowl_limits import TILT_DEG, RADIUS_M

SCALES = [1.0, 1.5, 2.075, 3.605521105932965]
PLANTS = ["r26", "guarded", "unguarded", "crazyflow"]


def reference(scale):
    return path27(0.112 * scale, 0.058 * scale, 0.035, 18)



F = np.ctypeslib.ndpointer(np.float32, flags="C_CONTIGUOUS")


def calibrated():
    d = json.loads((ROOT / "results/calibration.json").read_text())
    # Use just the 400 training measurements. This sets mean vertical acceleration to zero.
    p = Plant("guarded", identified=np.asarray(d["params"]))
    p.mass = d["mass_kg"]
    return p


def build(tmp, scale, weights=DEFAULT, *, test=False):
    d = Path(tmp) / (str(scale) + "_" + "_".join(map(str, weights)))
    d.mkdir(exist_ok=True)
    generate(reference(scale), d, weights)
    f = d / "direct.so"
    subprocess.run(
        [
            "cc",
            "-O3",
            "-Wall",
            "-Werror",
            "-std=c11",
            "-shared",
            "-fPIC",
            "-I" + str(d),
            "-Isrc",
            "src/qp_test.c" if test else "src/direct.c",
            "-lm",
            "-o",
            str(f),
        ],
        check=True,
    )
    return str(f)


def load(f):
    lib = ct.CDLL(f)
    lib.init29.argtypes = [ct.c_int, ct.c_float, F, F, ct.c_int]
    lib.init29.restype = None
    lib.tick29.argtypes = [ct.c_int] + [F] * 8
    return lib


def planner(q):
    # Desired airframe acceleration plus gravity sets the collective.
    acc = np.gradient(q[:, 3:6], 0.01, axis=0)
    acc[:, 2] += 9.81
    _, _, v = geom(q)
    w = q[:, 9:]
    net = np.gradient(w, 0.01, axis=0) - [-0.48, 0.50, -0.06] * np.roll(
        w, 1, axis=1
    ) * np.roll(w, 2, axis=1)
    features = np.c_[
        np.linalg.norm(acc, axis=1) / 9.81, net, v[:, 1], -v[:, 0], np.zeros(len(q)), w
    ]
    return np.pad(features, ((0, 14), (0, 0)), mode="edge").astype("f")


def equilibrium(plant):
    # Plant-side static balance. Only the observed speeds/commands are passed
    # to the controller, never the coefficients used to build the plant.
    speeds = np.full(4, plant.trim() / 2900)
    if plant.fit is None:
        return speeds, speeds.copy()
    offsets = S @ (-plant.fit[3:6] / plant.fit[:3]) / 4

    def force(sq):
        return plant.thrust(np.sqrt(sq + offsets) * 2900).sum() - plant.mass * 9.81

    speeds = np.sqrt(brentq(force, 0.1, 0.6) + offsets)
    return speeds, speeds / plant.fit[6:10]


def trial(
    lib,
    scale,
    name,
    mode,
    seed=817,
    *,
    trim=True,
    noise=1.0,
    stress=False,
    detail=False,
):
    q = reference(scale)
    p = planner(q)
    plant = calibrated() if name == "r26" else Plant(name)
    speeds, initial = equilibrium(plant)
    h = np.sqrt(np.mean(speeds**2))
    x = np.r_[0, 0, 0.35, np.zeros(6), 1.0, np.zeros(3), speeds * 2900]
    rng = np.random.default_rng(seed)
    # Same optional perfect steady trim in both controllers.
    lib.init29(
        mode,
        h,
        (speeds / initial if trim else np.ones(4)).astype("f"),
        speeds.astype("f"),
        int(trim),
    )
    queued = initial.astype("f")
    prev = queued.copy()
    xx = []
    logs = []
    times = []
    rc = 0
    # A separate RNG keeps the gyro and RPM noise paired with the clean run.
    # Stress is a sensitivity test, with correlated simulated pose/velocity errors.
    sensor = np.random.default_rng(seed + 30000)
    drift = np.zeros(9)
    cs, sn = np.cos(q[:, 8]), np.sin(q[:, 8])
    for k, ref in enumerate(q):
        orientation = Rotation.from_quat(x[6:10])
        attitude = orientation.as_euler("xyz")
        pos = x[:3] - [0, 0, 0.35]
        xx.append(np.r_[pos, x[3:6], attitude, x[10:13], x[13:] / 2900, queued])
        if (
            abs(attitude[:2]).max() > 1.05
            or abs(pos - ref[:3]).max() > 1.5
            or x[2] <= 0
        ):
            rc = -20
            break
        if k >= 799:
            break
        w = (x[10:13] + rng.normal(size=3) * noise * 0.014).astype("f")
        r = (x[13:] / 2900 + rng.normal(size=4) * noise * 0.0028).astype("f")
        v = orientation.inv().apply(x[3:6]).astype("f")
        e = np.r_[pos, x[3:6], attitude, w] - ref
        if stress:
            drift = 0.90 * drift + np.sqrt(0.19) * sensor.normal(size=9) * (
                [0.005] * 3 + [0.025] * 3 + [np.radians(0.25)] * 3
            )
            e[:9] += drift
            v = (
                Rotation.from_euler("xyz", attitude + drift[6:9])
                .inv()
                .apply(x[3:6] + drift[3:6])
                .astype("f")
            )
        for j in [0, 3]:
            e[j], e[j + 1] = (
                cs[k] * e[j] + sn[k] * e[j + 1],
                -sn[k] * e[j] + cs[k] * e[j + 1],
            )
        out = np.empty(49, "f")
        start = time.perf_counter_ns()
        rc = lib.tick29(k, prev, queued, r, w, v, e.astype("f"), p[k : k + 14], out)
        times.append((time.perf_counter_ns() - start) * 0.001)
        if rc:
            break
        assert np.isfinite(out).all() and 0 <= out[:4].min() and out[:4].max() <= 1
        logs.append(out)
        for _ in range(5):
            x = plant.step(x, 0.002, command=queued)
        prev, queued = queued, out[:4]
    xx = np.array(xx)
    logs = np.array(logs)
    err = xx[:, :12] - q[: len(xx)]
    xy = np.linalg.norm(err[:, :2], axis=1) * 100
    exited = (
        (xy >= 16)
        | (np.linalg.norm(xx[:, :2], axis=1) > RADIUS_M)
        | (abs(xx[:, 6:8]).max(axis=1) >= np.radians(TILT_DEG))
        | (xx[:, 2] <= -0.16)
        | (xx[:, 2] >= 0.19)
        | (abs(xx[:, 8]) >= np.radians(37))
    )
    rms = lambda x: float(np.sqrt(np.mean(x**2)))
    row = {
        "scale": scale,
        "plant": name,
        "mode": mode,
        "seed": seed,
        "trim": trim,
        "stress": stress,
        "n": len(xx),
        "rc": rc,
        "tilt_limit_deg": TILT_DEG,
        "first_exit": int(np.argmax(exited)) if exited.any() else None,
        "peak_roll_deg": float(np.degrees(abs(xx[:, 6]).max())),
        "xy_rmse_cm": rms(xy),
        "val_xy_cm": rms(xy[400:]) if len(xy) > 400 else None,
        "peak_xy_cm": float(xy.max()),
        "z_rmse_cm": rms(100 * err[:, 2]),
        "angles_deg": np.degrees(np.sqrt(np.mean(err[:, 6:9] ** 2, axis=0))).tolist(),
        "step_rms": rms(np.diff(xx[:, 16:], axis=0)) if len(xx) > 1 else None,
        "command": [float(xx[:, 16:].min()), float(xx[:, 16:].max())],
        "saturations": int(((xx[:, 16:] <= 0) | (xx[:, 16:] >= 1)).any(axis=1).sum()),
    }
    if len(logs):
        row.update(
            primal=float(logs[:, 8].max()),
            dual=float(logs[:, 9].max()),
            alpha=logs[-1, 10:13].tolist(),
            motor=logs[-1, 13:21].tolist(),
            body=logs[-1, 21:33].tolist(),
            shift=logs[-1, 33:].tolist(),
            cpu_us=np.percentile(times, [50, 99]).tolist(),
        )
    return (row, xx, logs) if detail else row

