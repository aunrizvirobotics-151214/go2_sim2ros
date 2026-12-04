#include <gtest/gtest.h>

#include "go2_policy/observation_builder.hpp"
#include "golden_csv.hpp"

using namespace go2_policy;

// Standing pose from docs/policy_io.md, Isaac Lab joint order.
const JointArray kDefaultQ = {
  0.1f, -0.1f, 0.1f, -0.1f,     // hips   FL FR RL RR
  0.8f, 0.8f, 1.0f, 1.0f,       // thighs FL FR RL RR
  -1.5f, -1.5f, -1.5f, -1.5f};  // calves FL FR RL RR

// Warm-up: a level robot must see gravity straight down.
TEST(ObservationBuilder, GravityPointsDownWhenLevel)
{
  const Vec3 g = quatRotateInverse({1.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f});
  EXPECT_NEAR(g[0], 0.0f, 1e-6f);
  EXPECT_NEAR(g[1], 0.0f, 1e-6f);
  EXPECT_NEAR(g[2], -1.0f, 1e-6f);
}

// Real check: rebuild all 200 observations from raw state, compare with Isaac Lab's.
TEST(ObservationBuilder, MatchesGoldenData)
{
  const auto csv = test::loadGoldenCsv(GOLDEN_CSV);
  ASSERT_EQ(csv.rows.size(), 200u);

  const ObservationBuilder builder(kDefaultQ);
  JointArray last_action{};  // contract: zeros at start

  for (std::size_t r = 0; r < csv.rows.size(); ++r) {
    RobotState s;
    s.q = test::pickPrefixed<kNumJoints>(csv, r, "q");
    s.dq = test::pickPrefixed<kNumJoints>(csv, r, "dq");
    s.quat_wxyz = {csv.get(r, "quat_w"), csv.get(r, "quat_x"),
      csv.get(r, "quat_y"), csv.get(r, "quat_z")};
    s.lin_vel_b = {csv.get(r, "vx_b"), csv.get(r, "vy_b"), csv.get(r, "vz_b")};
    s.ang_vel_b = {csv.get(r, "wx_b"), csv.get(r, "wy_b"), csv.get(r, "wz_b")};
    const VelocityCommand cmd{csv.get(r, "cmd_vx"), csv.get(r, "cmd_vy"), csv.get(r, "cmd_wz")};

    const Observation mine = builder.build(s, cmd, last_action);
    const auto expected = test::pickPrefixed<kObsDim>(csv, r, "obs");

    for (std::size_t i = 0; i < kObsDim; ++i) {
      ASSERT_NEAR(mine[i], expected[i], 1e-4f) << "row " << r << ", obs index " << i;
    }
    last_action = test::pickPrefixed<kNumJoints>(csv, r, "act");
  }
}