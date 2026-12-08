# Decisions

## 2026-12-01: Git over HTTPS with a fine-grained token
- **Context:** the container has no SSH client; no sudo to install one.
- **Decision:** HTTPS + fine-grained PAT scoped to this repo only, 90-day expiry, stored in /workspace (volume).
- **Trade-off:** token is plaintext on a shared PC → limited scope and expiry.

## 2026-12-03: C++/ROS container = existing ros2-gz image (Ubuntu 22.04, ROS 2 Humble)
- **Context:** image already built; no Jazzy image available.
- **Decision:** use Humble for the C++ node. Isaac Sim 5.1's ROS bridge supports Humble too, so both sides will be set to Humble when we connect them.
- **Trade-off:** Humble is older (EOL May 2027), but still the most widely used distro in industry.

## 2026-12-08: Fast DDS over UDP only, between containers
- **Context:** Isaac Sim (container) published, go2-ros2 (container) discovered nothing / received no data.
- **Cause:** Fast DDS sends data between processes on the same host via shared memory; separate containers don't share /dev/shm, so data was silently dropped.
- **Decision:** scripts/sim/fastdds_udp.xml forces UDPv4 transport; both containers set FASTRTPS_DEFAULT_PROFILES_FILE (isaac-sim via scripts/sim/ros2_env.sh, go2-ros2 via ~/.bashrc).
- **Alternative:** run both containers with --ipc=host (shared memory works, but couples the containers more tightly).