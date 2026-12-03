"""Rebuild the 48-dim observation from raw state using only policy_io.md rules, compare to Isaac Lab's.

This is also the reference implementation for the C++ observation builder.
"""
import csv
import sys

import numpy as np

DEFAULT_Q = np.array([0.1, -0.1, 0.1, -0.1,   # hips   FL FR RL RR
                      0.8, 0.8, 1.0, 1.0,     # thighs FL FR RL RR
                      -1.5, -1.5, -1.5, -1.5])  # calves FL FR RL RR


def quat_rotate_inverse(q_wxyz, v):
    """Rotate world vector v into the body frame (q is body orientation, w first)."""
    w, u = q_wxyz[0], -q_wxyz[1:]           # conjugate = inverse rotation
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def build_obs(r, prev_action):
    return np.concatenate([
        r["v_b"],                                                   # 0:3
        r["w_b"],                                                   # 3:6
        quat_rotate_inverse(r["quat"], np.array([0.0, 0.0, -1.0])),  # 6:9
        r["cmd"],                                                   # 9:12
        r["q"] - DEFAULT_Q,                                         # 12:24
        r["dq"],                                                    # 24:36
        prev_action,                                                # 36:48
    ])


with open(sys.argv[1]) as f:
    reader = csv.reader(f)
    header = next(reader)
    data = np.array(list(reader), dtype=float)
col = {name: i for i, name in enumerate(header)}
pick = lambda row, names: row[[col[n] for n in names]]

slices = {"lin_vel": (0, 3), "ang_vel": (3, 6), "gravity": (6, 9), "command": (9, 12),
          "joint_pos": (12, 24), "joint_vel": (24, 36), "last_act": (36, 48)}
max_err = {k: 0.0 for k in slices}
prev_action = np.zeros(12)                  # contract: zeros at start

for row in data:
    r = {
        "q": pick(row, [f"q{i}" for i in range(12)]),
        "dq": pick(row, [f"dq{i}" for i in range(12)]),
        "quat": pick(row, ["quat_w", "quat_x", "quat_y", "quat_z"]),
        "v_b": pick(row, ["vx_b", "vy_b", "vz_b"]),
        "w_b": pick(row, ["wx_b", "wy_b", "wz_b"]),
        "cmd": pick(row, ["cmd_vx", "cmd_vy", "cmd_wz"]),
    }
    mine = build_obs(r, prev_action)
    theirs = pick(row, [f"obs{i}" for i in range(48)])
    for k, (a, b) in slices.items():
        max_err[k] = max(max_err[k], np.abs(mine[a:b] - theirs[a:b]).max())
    prev_action = pick(row, [f"act{i}" for i in range(12)])

for k, e in max_err.items():
    print(f"{k:10s} max error {e:.2e}  {'OK' if e < 1e-4 else 'MISMATCH'}")