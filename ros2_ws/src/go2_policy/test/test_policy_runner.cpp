#include <gtest/gtest.h>

#include "go2_policy/policy_runner.hpp"
#include "golden_csv.hpp"

using namespace go2_policy;

// Warm-up: a missing model file must fail loudly at construction.
TEST(PolicyRunner, ThrowsOnMissingFile)
{
  EXPECT_ANY_THROW(PolicyRunner runner("/does/not/exist.onnx"));
}

// Real check: same 48 inputs -> same 12 outputs as PyTorch in Isaac Lab.
TEST(PolicyRunner, MatchesGoldenData)
{
  const auto csv = test::loadGoldenCsv(GOLDEN_CSV);
  ASSERT_EQ(csv.rows.size(), 200u);

  PolicyRunner policy(POLICY_ONNX);  // not const: run() is not const

  for (std::size_t r = 0; r < csv.rows.size(); ++r) {
    const Observation obs = test::pickPrefixed<kObsDim>(csv, r, "obs");
    const JointArray mine = policy.run(obs);

    const auto expected = test::pickPrefixed<kNumJoints>(csv, r, "act");
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      ASSERT_NEAR(mine[i], expected[i], 1e-4f) << "row " << r << ", action index " << i;
    }
  }
}