#!/usr/bin/env bash
# Start the Go2 simulator bridge with the ROS 2 settings it needs.
# Usage: scripts/sim/run_sim_bridge.sh [--livestream 2] [--headless]
set -e
cd "$(dirname "$0")/../.."               # go to the repo root, wherever this is called from
source scripts/sim/ros2_env.sh
export PYTHONUNBUFFERED=1   # Isaac Sim exits hard; unbuffered output is never lost in pipes
mkdir -p /workspace/runlogs
exec /workspace/IsaacLab/isaaclab.sh -p scripts/sim/go2_sim_bridge.py "$@" \
  2>&1 | tee /workspace/runlogs/sim_bridge.log | grep --line-buffered -E "go2_sim|Error|Traceback"
