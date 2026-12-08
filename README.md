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
| 2 | Baseline Go2 flat-terrain policy, trained in this repo | in progress |
| 4 | Deployment contract + ONNX export | planned |
| 5 | C++ ROS 2 policy node | planned |
| 6 | Closed loop: /cmd_vel, teleop, Nav2 | planned |
| 3 | Reward experiments, rough terrain | later |

Documentation: [task specification](docs/task_spec.md) · [design decisions](docs/decisions.md) · [experiment log](docs/experiments.md)

## Usage

Requires Isaac Lab 2.3 / Isaac Sim 5.1.

```bash
# install
/path/to/IsaacLab/isaaclab.sh -p -m pip install -e source/go2_sim2ros

# train
/path/to/IsaacLab/isaaclab.sh -p scripts/rsl_rl/train.py --task Go2Sim2ros-Flat-v0 --headless

# play a trained policy
/path/to/IsaacLab/isaaclab.sh -p scripts/rsl_rl/play.py --task Go2Sim2ros-Flat-Play-v0
```

## Repository structure

```
source/go2_sim2ros/   Isaac Lab task config (inherits Isaac Lab's Go2 flat config)
scripts/              training and play scripts
docs/                 task specification, decisions and experiment logs
```
