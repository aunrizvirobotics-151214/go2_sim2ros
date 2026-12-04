"""Print the policy's I/O contract: everything a deployment node must reproduce."""
import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--task", default="Go2Sim2ros-Flat-Play-v0")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app  # start Isaac Sim BEFORE importing anything else

import gymnasium as gym

import go2_sim2ros.tasks  # noqa: F401  (registers our tasks)
from isaaclab_tasks.utils import parse_env_cfg

env_cfg = parse_env_cfg(args.task, device="cuda:0", num_envs=1)
env = gym.make(args.task, cfg=env_cfg).unwrapped
robot = env.scene["robot"]

print("\n=== TIMING ===")
print(f"physics dt {env.physics_dt}, decimation {env.cfg.decimation}, "
      f"policy dt {env.step_dt} -> {1 / env.step_dt:.0f} Hz")

print("\n=== JOINTS (this index order is used by observations AND actions) ===")
for i, (name, q0) in enumerate(zip(robot.joint_names, robot.data.default_joint_pos[0].tolist())):
    print(f"{i:2d}  {name:18s} default {q0:+.3f} rad")

print("\n=== ACTUATORS (PD gains on the motors) ===")
for name, act in robot.actuators.items():
    print(f"{name}: {type(act).__name__}, joints {act.joint_names}")
    print(f"   Kp {act.stiffness[0].unique().tolist()}  Kd {act.damping[0].unique().tolist()}  "
          f"effort limit {act.effort_limit[0].unique().tolist()}")

print("\n=== OBSERVATIONS (policy group, concatenated in this order) ===")
om = env.observation_manager
start = 0
for name, dim, cfg in zip(om.active_terms["policy"],
                          om.group_obs_term_dim["policy"],
                          om._group_obs_term_cfgs["policy"]):
    d = dim[0]
    print(f"[{start:2d}:{start + d:2d}]  {name:18s} scale {cfg.scale}  clip {cfg.clip}")
    start += d
print(f"total: {start}")

print("\n=== ACTIONS ===")
a = env_cfg.actions.joint_pos
print(f"{type(a).__name__}: scale {a.scale}, use_default_offset {a.use_default_offset}, "
      f"clip {getattr(a, 'clip', None)}")

print("\n=== COMMANDS ===")
c = env_cfg.commands.base_velocity
print(f"ranges {c.ranges}\nresample every {c.resampling_time_range} s")

env.close()
app.close()