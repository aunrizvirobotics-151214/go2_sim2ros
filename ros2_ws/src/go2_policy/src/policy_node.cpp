#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "go2_policy/observation_builder.hpp"

namespace go2_policy
{

// ROS 2 wrapper around the tested core library (ObservationBuilder + PolicyRunner).
class PolicyNode : public rclcpp::Node
{
public:
  PolicyNode()
  : Node("policy_node")
  {
    loadParameters();
    RCLCPP_INFO(get_logger(), "policy_node started");
  }

private:
  // Read settings from the parameter file and stop early if anything is wrong.
  void loadParameters()
  {
    model_path_ = declare_parameter<std::string>("model_path", "");
    action_scale_ = static_cast<float>(declare_parameter<double>("action_scale", 0.0));
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names", std::vector<std::string>{});
    const auto default_q = declare_parameter<std::vector<double>>(
      "default_joint_pos", std::vector<double>{});

    if (model_path_.empty()) {
      throw std::runtime_error("parameter 'model_path' is not set");
    }
    if (action_scale_ <= 0.0f) {
      throw std::runtime_error("parameter 'action_scale' must be > 0");
    }
    if (joint_names_.size() != kNumJoints || default_q.size() != kNumJoints) {
      throw std::runtime_error("'joint_names' and 'default_joint_pos' need exactly 12 entries");
    }

    for (std::size_t i = 0; i < kNumJoints; ++i) {
      default_q_[i] = static_cast<float>(default_q[i]);
    }

    RCLCPP_INFO(get_logger(), "model: %s", model_path_.c_str());
    RCLCPP_INFO(get_logger(), "action scale: %.2f", action_scale_);
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      RCLCPP_INFO(get_logger(), "joint %2zu  %-16s default %+.2f",
        i, joint_names_[i].c_str(), default_q_[i]);
    }
  }

  std::string model_path_;
  float action_scale_{0.0f};
  std::vector<std::string> joint_names_;
  JointArray default_q_{};
};

}  // namespace go2_policy

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_policy::PolicyNode>());
  rclcpp::shutdown();
  return 0;
}