#include <memory>

#include <rclcpp/rclcpp.hpp>

namespace go2_policy
{

// ROS 2 wrapper around the tested core library (ObservationBuilder + PolicyRunner).
class PolicyNode : public rclcpp::Node
{
public:
  PolicyNode()
  : Node("policy_node")
  {
    RCLCPP_INFO(get_logger(), "policy_node started");
  }
};

}  // namespace go2_policy

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_policy::PolicyNode>());
  rclcpp::shutdown();
  return 0;
}