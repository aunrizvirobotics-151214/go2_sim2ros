#pragma once

#include <array>
#include <cstddef>

namespace go2_policy
{

constexpr std::size_t kNumJoints = 12;
constexpr std::size_t kObsDim = 48;

using Vec3 = std::array<float, 3>;
using Quat = std::array<float, 4>;              // (w, x, y, z), w first
using JointArray = std::array<float, kNumJoints>;
using Observation = std::array<float, kObsDim>;

// Raw robot state, joints in Isaac Lab order (see docs/policy_io.md).
struct RobotState
{
  JointArray q;      // joint positions [rad]
  JointArray dq;     // joint velocities [rad/s]
  Quat quat_wxyz;    // base orientation in world frame
  Vec3 lin_vel_b;    // base linear velocity, body frame [m/s]
  Vec3 ang_vel_b;    // base angular velocity, body frame [rad/s]
};

struct VelocityCommand
{
  float vx;  // forward [m/s]
  float vy;  // left [m/s]
  float wz;  // turn left [rad/s]
};

// Rotate a world-frame vector into the body frame.
Vec3 quatRotateInverse(const Quat & q_wxyz, const Vec3 & v);

// Builds the 48-dim policy observation, exactly like Isaac Lab did in training.
class ObservationBuilder
{
public:
  explicit ObservationBuilder(const JointArray & default_q);

  Observation build(
    const RobotState & state,
    const VelocityCommand & cmd,
    const JointArray & last_action) const;

private:
  JointArray default_q_;
};

}  // namespace go2_policy