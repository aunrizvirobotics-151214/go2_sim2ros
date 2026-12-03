#include "go2_policy/observation_builder.hpp"

#include <cassert>

namespace go2_policy
{
namespace
{
Vec3 cross(const Vec3 & a, const Vec3 & b)
{
  return {
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0]};
}
}  // namespace  
Vec3 quatRotateInverse(const Quat & q_wxyz, const Vec3 & v)
{
  const float w = q_wxyz[0];
  const Vec3 u = {-q_wxyz[1], -q_wxyz[2], -q_wxyz[3]};  // conjugate = inverse rotation

  const Vec3 c = cross(u, v);
  const Vec3 t = {2.0f * c[0], 2.0f * c[1], 2.0f * c[2]};

  const Vec3 ut = cross(u, t);
  return {
    v[0] + w * t[0] + ut[0],
    v[1] + w * t[1] + ut[1],
    v[2] + w * t[2] + ut[2]};
}

ObservationBuilder::ObservationBuilder(const JointArray & default_q)
: default_q_(default_q)
{
}

Observation ObservationBuilder::build(
  const RobotState & state,
  const VelocityCommand & cmd,
  const JointArray & last_action) const
{
  Observation obs{};
  std::size_t i = 0;

  // [0:3] base linear velocity, body frame
  for (float x : state.lin_vel_b) {obs[i++] = x;}

  // [3:6] base angular velocity, body frame
  for (float x : state.ang_vel_b) {obs[i++] = x;}

  // [6:9] projected gravity
  const Vec3 gravity = quatRotateInverse(state.quat_wxyz, {0.0f, 0.0f, -1.0f});
  for (float x : gravity) {obs[i++] = x;}

  // [9:12] velocity command
  obs[i++] = cmd.vx;
  obs[i++] = cmd.vy;
  obs[i++] = cmd.wz;

  // [12:24] joint positions relative to the standing pose
  for (std::size_t j = 0; j < kNumJoints; ++j) {obs[i++] = state.q[j] - default_q_[j];}

  // [24:36] joint velocities
  for (float x : state.dq) {obs[i++] = x;}

  // [36:48] previous raw action
  for (float x : last_action) {obs[i++] = x;}

  assert(i == kObsDim);
  return obs;
}
}  // namespace go2_policy