from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def path27(amp=0.112, width=0.058, rise=0.035, yaw_deg=18, *, duration=3.61, smooth_ticks=0):
    t = np.arange(400) * 0.01
    # Smooth monotone phase with zero endpoint speed and acceleration.
    phi = 2 * np.pi * np.clip((t - 0.28) / duration, 0.0, 1.0)
    q = phi - np.sin(phi) * 0.65 - 0.175 * np.sin(2 * phi)
    if smooth_ticks:
        # Offline trajectory generation only. Compact support keeps the first
        # and last samples stationary and preserves the peak xy radius.
        from scipy.ndimage import gaussian_filter1d
        q = gaussian_filter1d(q, smooth_ticks, mode="nearest", truncate=4)
    x = amp * np.sin(q)
    y = width * np.sin(2 * q)
    z = rise * (x * x + y * y) / (amp * amp)
    yaw = np.radians(yaw_deg) * np.sin(q)
    pos = np.column_stack((np.r_[x, -x], np.r_[y, y], np.r_[z, z]))
    yaw = np.r_[yaw, -yaw]
    vel = np.gradient(pos, 0.01, axis=0)
    acc = np.gradient(vel, 0.01, axis=0)
    # FLU Euler angles matching the desired thrust direction.
    c, s = np.cos(yaw), np.sin(yaw)
    pitch = np.arctan2(c * acc[:, 0] + s * acc[:, 1], 9.81 + acc[:, 2])
    roll = np.arcsin(
        (s * acc[:, 0] - c * acc[:, 1]) / np.linalg.norm(acc + [0, 0, 9.81], axis=1)
    )
    att = np.c_[roll, pitch, yaw]
    orient = Rotation.from_euler("xyz", att)
    rate = (orient[:-1].inv() * orient[1:]).as_rotvec() / 0.01
    return np.c_[pos, vel, att, np.vstack([rate, [0, 0, 0]])]


if __name__ == "__main__":
    ref = path27()
    ref[abs(ref) < 1e-10] = 0
    print(abs(ref).max(axis=0)[:6], np.degrees(abs(ref[:, 6:]).max(axis=0)))
    with (Path(__file__).parent / "src" / "path27.h").open("w") as f:
        f.write("#pragma once\nstatic const float path27[800][12]={\n")
        for row in ref:
            f.write("{" + ",".join("%.8ef" % x for x in row) + "},\n")
        f.write("};\n")
