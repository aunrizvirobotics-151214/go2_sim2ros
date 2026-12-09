# Source this before starting Isaac Sim scripts that use ROS 2:
#   source scripts/sim/ros2_env.sh
export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/isaac-sim/exts/isaacsim.ros2.bridge/humble/lib
# Fast DDS over UDP only: containers don't share memory, so the shared-memory shortcut fails.
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/go2_sim2ros/scripts/sim/fastdds_udp.xml
