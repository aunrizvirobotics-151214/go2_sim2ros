# go2_sim2ros – RL Locomotion from Isaac Lab to ROS 2

Train a velocity-tracking locomotion policy for the Unitree Go2 with PPO in Isaac Lab, export it to ONNX, and run it from a real-time C++ ROS 2 node controlling the robot in Isaac Sim.

<!-- demo GIF here -->

## Pipeline

```
Isaac Lab (PPO, RSL-RL) → policy.pt → ONNX export (verified vs. PyTorch)
                                          ↓
C++ ROS 2 node (ONNX Runtime, 50 Hz): joint states + IMU + /cmd_vel → joint commands
                                          ↓
                    Go2 in Isaac Sim (ROS 2 bridge), driven by teleop / Nav2
```

## Status

| Phase | Content | Status |
|---|---|---|
| 1 | Task specification: observations, actions, commands | done |
| 2 | Baseline Go2 policy trained in this repo | [done / in progress] |
| 4 | Deployment contract + ONNX export | [ ] |
| 5 | C++ ROS 2 policy node | [ ] |
| 6 | Closed loop: /cmd_vel, teleop, Nav2 | [ ] |
| 3 | Reward experiments, rough terrain | later |

Design decisions are logged in [docs/decisions.md](docs/decisions.md).

## Usage

Requires Isaac Lab 2.3 / Isaac Sim 5.1.

```bash
python -m pip install -e source/go2_sim2ros

# train
python scripts/rsl_rl/train.py --task=[TASK_NAME] --headless

# play a trained policy
python scripts/rsl_rl/play.py --task=[TASK_NAME]
```

[ROS 2 node build and launch instructions, once Phase 5 is done]

## Repository structure

```
source/go2_sim2ros/   Isaac Lab task config (inherits Isaac Lab's Go2 flat config)
scripts/              training, play and export scripts
docs/                 decisions and experiment logs
[ros2_ws/              C++ policy node, added in Phase 5]
```
