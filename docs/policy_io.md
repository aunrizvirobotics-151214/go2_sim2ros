# Policy I/O contract: Go2 flat (E001)

Source of truth: `scripts/inspect_policy_io.py` output, task `Go2Sim2ros-Flat-Play-v0`.

## Timing
- Policy: 50 Hz (dt 0.02 s). Physics in training: 200 Hz (dt 0.005 s, decimation 4).

## Joint order (index used in observations AND actions)
| i | joint | default (rad) |
|---|---|---|
| 0 | FL_hip_joint | +0.10 |
| 1 | FR_hip_joint | −0.10 |
| 2 | RL_hip_joint | +0.10 |
| 3 | RR_hip_joint | −0.10 |
| 4 | FL_thigh_joint | +0.80 |
| 5 | FR_thigh_joint | +0.80 |
| 6 | RL_thigh_joint | +1.00 |
| 7 | RR_thigh_joint | +1.00 |
| 8–11 | FL/FR/RL/RR_calf_joint | −1.50 |

Rule: map joints **by name**. Unitree SDK and ROS /joint_states use different orders.

## Observation (48, float32, no scaling, no clipping, no noise at deploy)
| slot | term | computation |
|---|---|---|
| 0:3 | base_lin_vel | body-frame linear velocity |
| 3:6 | base_ang_vel | body-frame angular velocity (gyro) |
| 6:9 | projected_gravity | Rᵀ·(0,0,−1), R from base orientation |
| 9:12 | velocity_commands | cmd_vel: linear.x, linear.y, angular.z |
| 12:24 | joint_pos | q − default_q |
| 24:36 | joint_vel | q̇ |
| 36:48 | actions | previous raw network output (zeros at start) |

## Action (12)
- target_q = default_q + 0.25 · a. No clipping in training.
- Deployment deviation: clip a to a safe range (TBD).

## Motor control
- PD: τ = 25·(target_q − q) − 0.5·q̇, |τ| ≤ 23.5 Nm (DCMotor model in training).

## Commands (training ranges)
- vx, vy ∈ [−1, 1] m/s, ωz ∈ [−1, 1] rad/s. Stay within these at deploy.

## ONNX
- File: logs/rsl_rl/go2_sim2ros_flat/<run>/exported/policy.onnx
- Input `obs` float32 [1, 48] → output `actions` float32 [1, 12]
- Ops: Gemm + Elu only (plain MLP). No observation normalization inside or outside the model.

## Conventions
- Isaac Lab quaternions are (w, x, y, z); ROS messages are (x, y, z, w). Convert at the boundary.

## To verify when connecting Isaac Sim
- /odom twist is in the body frame (ROS convention), matching base_lin_vel.
- /imu orientation is the base orientation relative to world (gravity along −z).