#include "go2_policy/policy_runner.hpp"

#include <array>
#include <cstdint>
#include <stdexcept>

namespace go2_policy
{

namespace
{
// Names and shapes from docs/policy_io.md (inspect_onnx.py output).
const char * kInputName = "obs";
const char * kOutputName = "actions";
const std::array<int64_t, 2> kInputShape = {1, static_cast<int64_t>(kObsDim)};

Ort::SessionOptions makeSessionOptions()
{
  Ort::SessionOptions options;
  options.SetIntraOpNumThreads(1);  // tiny network: one thread is faster and gives steady timing
  return options;
}
}  // namespace

PolicyRunner::PolicyRunner(const std::string & model_path)
: env_(ORT_LOGGING_LEVEL_WARNING, "go2_policy"),
  session_(env_, model_path.c_str(), makeSessionOptions()),
  memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
{
  // Fail early if this is not the network we expect.
  const auto in_shape = session_.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
  const auto out_shape = session_.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
  if (in_shape.back() != static_cast<int64_t>(kObsDim) ||
    out_shape.back() != static_cast<int64_t>(kNumJoints))
  {
    throw std::runtime_error("policy.onnx has wrong input/output size: " + model_path);
  }
}

JointArray PolicyRunner::run(const Observation & obs)
{
  Observation input = obs;  // ONNX Runtime wants modifiable data; 48 floats are cheap to copy

  // 1. Wrap the numbers into a [1, 48] tensor (no copy: it points at `input`).
  Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
    memory_info_, input.data(), input.size(), kInputShape.data(), kInputShape.size());

  // 2. Run the network.
  auto outputs = session_.Run(
    Ort::RunOptions{nullptr},
    &kInputName, &input_tensor, 1,
    &kOutputName, 1);

  // 3. Copy the 12 actions out before `outputs` is destroyed.
  const float * out = outputs[0].GetTensorData<float>();
  JointArray actions{};
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    actions[i] = out[i];
  }
  return actions;
}

}  // namespace go2_policy