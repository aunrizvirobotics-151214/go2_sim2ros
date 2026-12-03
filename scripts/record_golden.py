"""Record golden test vectors: raw robot state, the 48-dim observation, and the policy's action."""
import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--task", default="Go2Sim2ros-Flat-Play-v0")
parser.add_argument("--policy", required=True, help="path to exported/policy.pt")
parser.add_argument("--steps", type=int, default=200)
parser.add_argument("--out", default="tests/golden/go2_flat_e001.csv")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import csv
import os

import gymnasium as gym
import torch

import go2_sim2ros.tasks  # noqa: F401
from isaaclab_tasks.utils import parse_env_cfg

env_cfg = parse_env_cfg(args.task, device="cuda:0", num_envs=1)
env = gym.make(args.task, cfg=env_cfg).unwrapped
robot = env.scene["robot"]
policy = torch.jit.load(args.policy, map_location=env.device).eval()

header = (["step"]
          + [f"q{i}" for i in range(12)] + [f"dq{i}" for i in range(12)]
          + ["quat_w", "quat_x", "quat_y", "quat_z"]
          + ["vx_b", "vy_b", "vz_b", "wx_b", "wy_b", "wz_b"]
          + ["cmd_vx", "cmd_vy", "cmd_wz"]
          + [f"obs{i}" for i in range(48)] + [f"act{i}" for i in range(12)])

os.makedirs(os.path.dirname(args.out), exist_ok=True)
obs, _ = env.reset()
with open(args.out, "w", newline="") as f, torch.no_grad():
    writer = csv.writer(f)
    writer.writerow(header)
    for step in range(args.steps):
        o = obs["policy"]
        a = policy(o)
        d = robot.data
        cmd = env.command_manager.get_command("base_velocity")
        writer.writerow([step]
                        + d.joint_pos[0].tolist() + d.joint_vel[0].tolist()
                        + d.root_quat_w[0].tolist()
                        + d.root_lin_vel_b[0].tolist() + d.root_ang_vel_b[0].tolist()
                        + cmd[0].tolist()
                        + o[0].tolist() + a[0].tolist())
        obs, *_ = env.step(a)

print(f"wrote {args.steps} rows to {args.out}")
env.close()
app.close()