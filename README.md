# go2_sim2ros: RL locomotion from Isaac Lab to a C++ ROS 2 controller

Train a velocity-tracking locomotion policy for the Unitree Go2 with PPO in Isaac Lab,
export it to ONNX, and run it from a real-time C++ ROS 2 node, with every step of the
deployment path verified against the training environment.

<!-- demo GIF here: Go2 walking in sim, driven by the C++ node via /cmd_vel -->

## Pipeline

```
Isaac Lab (PPO, RSL-RL) ──► policy.onnx
                               │
          C++17 core library: ObservationBuilder + PolicyRunner (ONNX Runtime)
          verified against golden data recorded from Isaac Lab / PyTorch
                               │
          ROS 2 node (50 Hz): /joint_states, /imu, /odom, /cmd_vel ──► /joint_command
                               │
          Simulator bridge: Isaac Lab scene with training-identical physics
          and DC-motor actuator model, exposed over ROS 2
```

## Highlights

- **Verified I/O contract.** Observation/action layout extracted from the running environment
  ([policy_io.md](docs/policy_io.md)); a Python reference implementation matches Isaac Lab
  to ≤ 1e-7 on recorded golden data.
- **C++17 core library, tested.** Observation builder and ONNX Runtime inference, unit-tested
  with GoogleTest against golden data: matches PyTorch to ≤ 1e-4 over 200 steps.
  Inference ≈ 35 µs on one CPU thread (0.2 % of the 20 ms control budget).
- **ROS 2 Humble node.** 50 Hz control loop on the node clock (simulation-time capable),
  measured 49.99 Hz with 0.18 ms jitter. Name-based joint mapping (sender order irrelevant),
  YAML-configured, plus safety layers: sensor gating, command timeout, command limits,
  action clipping.
- **Training-identical simulator bridge.** The sim side is built from the training config,
  so deployment tests isolate the ROS/C++ stack from physics differences.

## Status

| Phase | Content | Status |
|---|---|---|
| 1 | Task specification: observations, actions, commands | ✅ done |
| 2 | Baseline Go2 flat-terrain policy (E001) | ✅ done |
| 4 | Deployment contract, ONNX export, golden test data | ✅ done |
| 5 | C++ core library + ROS 2 policy node | ✅ done |
| 6 | Closed loop in simulation: sim bridge, teleop | 🔄 in progress |
| 7 | Nav2 integration | planned |
| 3 | Reward experiments, rough terrain | later |

## Results: baseline policy (E001)

300 PPO iterations, about 3 min on an RTX A5000. Mean reward 34.9, velocity tracking error
0.19 m/s, falls in 0.24 % of episodes.

**Known limitations** (analysis in the [experiment log](docs/experiments.md)): crouched
posture (no body-height reward), lateral walking regardless of heading (lateral command
range equals forward range), short shuffling steps. Planned experiments address each one.

## Repository structure

```
source/go2_sim2ros/       Isaac Lab task (inherits Isaac Lab's Go2 flat config)
scripts/rsl_rl/           training and play
scripts/                  contract extraction, ONNX inspection, golden-data recording/check
scripts/sim/              ROS 2 simulator bridge (Isaac Lab)
ros2_ws/src/go2_policy/   C++ core library, ROS 2 node, launch + config, GoogleTest tests
models/                   exported policy used by the tests and the node
tests/golden/             golden observation/action data recorded from Isaac Lab
docs/                     task spec, I/O contract, decisions, experiment log
```

## Usage

**Requirements:** Isaac Lab 2.3.2 / Isaac Sim 5.1 · ROS 2 Humble · ONNX Runtime 1.23.1
(path set via `ONNXRUNTIME_ROOT`).

```bash
# Train (Isaac Lab)
isaaclab.sh -p -m pip install -e source/go2_sim2ros
isaaclab.sh -p scripts/rsl_rl/train.py --task Go2Sim2ros-Flat-v0 --headless

# Build and test the C++ package (ROS 2 Humble)
cd ros2_ws
colcon build --packages-select go2_policy --symlink-install
colcon test --packages-select go2_policy && colcon test-result --verbose

# Run the policy node
source install/setup.bash
ros2 launch go2_policy policy.launch.py
```

Documentation: [task spec](docs/task_spec.md) · [I/O contract](docs/policy_io.md) ·
[decisions](docs/decisions.md) · [experiments](docs/experiments.md)
