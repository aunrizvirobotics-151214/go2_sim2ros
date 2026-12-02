# Experiments

## E001 · 2026-12-02 · Baseline
- **Hypothesis:** Isaac Lab's default Go2 flat config learns to track velocity commands in 300 iterations.
- **Change:** none (inherits UnitreeGo2FlatEnvCfg)
- **Command:** train.py --task Go2Sim2ros-Flat-v0 --headless --seed 42
- **Result:** mean reward __, error_vel_xy __, base_contact __, time __
- **Conclusion:** __
- **Run folder:** logs/rsl_rl/go2_sim2ros_flat/<timestamp>
- **Result:** mean reward 34.9, error_vel_xy 0.19, error_vel_yaw 0.34, falls 0.24%, 3 min
- **Conclusion:** tracks commands well and stable, but (1) crouches: no reward on body height;
  (2) moves in any direction regardless of facing: lateral range = forward range, heading
  independent of travel direction; (3) short shuffling steps: feet_air_time negative.

## Backlog (Phase 3)
- E002: add base_height_l2 → expect normal standing height
- E003: lin_vel_y range ±0.3 → expect mostly forward walking
- E004: longer training (1000 it) → expect better gait / feet_air_time > 0