"""R26 plant for the rotor-id simulator. All body vectors are FLU, world z up.
Public state [position, velocity, quaternion xyzw, body rate, mechanical rad/s].
Throttles are applied commands after any transport/voltage limits.
"""

import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import brentq

PRESETS = ("busetto", "guarded", "unguarded", "crazyflow")
PARAM = json.loads(
    Path(__file__).with_name("sources").joinpath("brushless_models.json").read_text()
)
S = np.array(PARAM["convention"]["mixer_roll_pitch_yaw"]).T


class Plant:
    def __init__(self, name="crazyflow", *, identified=None):
        if name not in PRESETS:
            raise ValueError(name)
        self.name = name
        if name == "crazyflow":
            p = PARAM["crazyflow_cf21B_500"]
        elif name == "busetto":
            p = PARAM[name] | PARAM[name]["paper"]
        else:
            p = PARAM["brushjax"] | PARAM["brushjax"]["paper_" + name]
        self.p = p
        self.mass = p["mass_kg"]
        self.J = np.array(p["J_kg_m2"])
        self.scale = {"crazyflow": 30 / np.pi, "busetto": 1}.get(name, 1 / 2900)
        self.fit = None if identified is None else np.asarray(identified, dtype=float)
        if self.fit is not None and (
            self.fit.shape != (22,)
            or not np.isfinite(self.fit).all()
            or np.any(self.fit[6:14] <= 0)
        ):
            raise ValueError("invalid identified prior")

    def thrust(self, s):
        return np.maximum(
            0, np.polynomial.polynomial.polyval(s * self.scale, self.p["F_N"])
        )

    def trim(self):
        return brentq(lambda s: 4 * self.thrust(s) - 9.81 * self.mass, 0, 2900)

    def motor(self, s, cmd, dt):
        if self.fit is not None:
            target = cmd * 2900 * self.fit[6:10]
            return target + (s - target) * np.exp(-dt / self.fit[10:14])
        if self.name == "busetto":
            raise ValueError(
                "Busetto requires measured speeds or identified actuator parameters"
            )
        if self.name == "crazyflow":
            # Normalized target speed -> mechanical RPM. Integrate a(u-n)+b(u²-n²) exactly.
            n = s * self.scale
            u = cmd * 2900 * self.scale
            a, b = np.moveaxis(
                np.where((u > n)[..., None], self.p["rise_ab"], self.p["fall_ab"]),
                -1,
                0,
            )
            c = a + 2 * b * u
            y = u - n
            return (
                u - y * np.exp(-dt * c) / (1 - b * y * (-np.expm1(-dt * c)) / c)
            ) / self.scale
        target = cmd * self.p["motor_gain_rad_s"]
        return target + (s - target) * np.exp(-dt / self.p["motor_tau_s"])

    def body(self, s, t, w, v, dt):
        if self.fit is not None:
            p = self.fit
            h = np.stack([v[..., 1], -v[..., 0], 0 * v[..., 0]], -1)
            a = (
                ((0.5 * (s * s + t * t) / 2900**2) @ S) * p[:3]
                + p[3:6]
                + p[16:19] * h
                + p[19:22] * w
            )
            a += np.array([-0.48, 0.5, -0.06]) * np.roll(w, 1, -1) * np.roll(w, 2, -1)
            a[..., 2] += 3 * ((t - s) @ S[:, 2]) / 2900 / dt
            return a
        yaw = lambda speed: np.polynomial.polynomial.polyval(
            speed * self.scale, self.p["yaw_Nm"]
        )
        force = 0.5 * (self.thrust(s) + self.thrust(t))
        tor = (force @ S) * self.p["lever_m"]
        Jm = self.p.get("rotor_J_kg_m2", 0.0)
        tor[..., 2] = (
            0.5 * (yaw(s) + yaw(t)) + Jm * (t - s) / np.asarray(dt)[..., None]
        ) @ S[:, 2]
        if self.name == "crazyflow":
            H = Jm * (0.5 * (s + t) @ S[:, 2])
            tor[..., 0] += w[..., 1] * H
            tor[..., 1] -= w[..., 0] * H
        return (tor - np.cross(w, self.J * w)) / self.J

    def step(self, state, dt=0.01, *, command=None, rpm=None):
        if (command is None) == (rpm is None) or not 0 < dt <= 0.02:
            raise ValueError(
                "supply applied commands or measured RPM at the end of the interval"
            )
        state = np.asarray(state, dtype=float)
        if state.shape != (17,) or not np.isfinite(state).all():
            raise ValueError("state")
        u = np.asarray(command if rpm is None else rpm, dtype=float)
        if (
            u.shape != (4,)
            or not np.isfinite(u).all()
            or np.any(u < 0)
            or np.any(u > (1 if rpm is None else 40000))
        ):
            raise ValueError("rotors")
        x, v, q, w, s = np.split(state, [3, 6, 10, 13])
        orient = Rotation.from_quat(q)
        t = self.motor(s, u, dt) if rpm is None else u * (np.pi / 30)
        vb = orient.inv().apply(v)
        wn = w + dt * self.body(s, t, w, vb, dt)
        mid = orient * Rotation.from_rotvec((wn + w) * dt * 0.25)
        force = np.array(self.p.get("body_drag_N_s_m", [0.0, 0.0, 0.0])) * vb
        force[2] += 0.5 * (self.thrust(s) + self.thrust(t)).sum()
        acc = mid.apply(force) / self.mass - [0, 0, 9.81]
        rot = orient * Rotation.from_rotvec((wn + w) * 0.5 * dt)
        return np.r_[x + dt * (v + 0.5 * dt * acc), v + dt * acc, rot.as_quat(), wn, t]


def check():
    for name in PRESETS:
        p = Plant(name)
        h = p.trim()
        state = np.r_[np.zeros(9), 1.0, np.zeros(3), np.full(4, h)]
        for _ in range(100):
            assert (
                np.max(abs(p.step(state, rpm=state[-4:] * 30 / np.pi) - state)) < 1e-8
            )
        if name != "busetto":
            u = np.full(4, h / 2900)
            assert np.max(abs(p.step(state, command=u) - state)) < 1e-8
            forced = p.step(state, command=u + 0.02 * S[:, 0])
            assert forced[10] > 0
            assert (
                np.max(abs(p.step(state, rpm=forced[-4:] * 30 / np.pi) - forced)) < 1e-7
            )
        print(name, round(h * 30 / np.pi), "rpm")


if __name__ == "__main__":
    check()
