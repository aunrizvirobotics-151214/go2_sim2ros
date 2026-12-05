#pragma once

#include <string>

#include <onnxruntime_cxx_api.h>

#include "go2_policy/observation_builder.hpp"

namespace go2_policy
{

// Runs the exported policy network (policy.onnx): 48 observations in, 12 actions out.
class PolicyRunner
{
public:
  explicit PolicyRunner(const std::string & model_path);

  JointArray run(const Observation & obs);

private:
  // Order matters: members are constructed top to bottom, and the session needs the env.
  Ort::Env env_;
  Ort::Session session_;
  Ort::MemoryInfo memory_info_;
};

}  // namespace go2_policy