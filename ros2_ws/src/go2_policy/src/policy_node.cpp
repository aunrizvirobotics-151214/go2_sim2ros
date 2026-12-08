#include <algorithm>
#include <array>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "go2_policy/observation_builder.hpp"
#include "go2_policy/policy_runner.hpp"

namespace go2_policy
{

// From docs/policy_io.md: the policy was trained at 50 Hz.
constexpr double kPolicyDt = 0.02;

// ROS 2 wrapper around the tested core library (ObservationBuilder + PolicyRunner).
class PolicyNode : public rclcpp::Node
{
public:
  PolicyNode()
  : Node("policy_node")
  {
    loadParameters();
    createPolicy();
    createSubscribers();
    createPublisher();
    createTimer();  // last: it starts ticking immediately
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
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.0);
    action_clip_ = static_cast<float>(declare_parameter<double>("action_clip", 0.0));
    const auto limits = declare_parameter<std::vector<double>>(
      "command_limits", std::vector<double>{});

    if (model_path_.empty()) {
      throw std::runtime_error("parameter 'model_path' is not set");
    }
    if (action_scale_ <= 0.0f) {
      throw std::runtime_error("parameter 'action_scale' must be > 0");
    }
    if (joint_names_.size() != kNumJoints || default_q.size() != kNumJoints) {
      throw std::runtime_error("'joint_names' and 'default_joint_pos' need exactly 12 entries");
    }
    if (cmd_timeout_ <= 0.0 || action_clip_ <= 0.0f) {
      throw std::runtime_error("'cmd_timeout' and 'action_clip' must be > 0");
    }
    if (limits.size() != 3) {
      throw std::runtime_error("'command_limits' needs 3 entries: vx, vy, wz");
    }

    for (std::size_t i = 0; i < kNumJoints; ++i) {
      default_q_[i] = static_cast<float>(default_q[i]);
    }
    for (std::size_t i = 0; i < 3; ++i) {
      cmd_limits_[i] = static_cast<float>(limits[i]);
    }

    RCLCPP_INFO(get_logger(), "model: %s", model_path_.c_str());
    RCLCPP_INFO(get_logger(), "action scale %.2f, clip %.1f, cmd timeout %.2f s",
      action_scale_, action_clip_, cmd_timeout_);
    RCLCPP_INFO(get_logger(), "command limits: vx %.2f  vy %.2f  wz %.2f",
      cmd_limits_[0], cmd_limits_[1], cmd_limits_[2]);
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      RCLCPP_INFO(get_logger(), "joint %2zu  %-16s default %+.2f",
        i, joint_names_[i].c_str(), default_q_[i]);
    }

    // Name -> Isaac Lab index, so incoming joints are matched by name, never by position.
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      joint_index_[joint_names_[i]] = i;
    }
  }

  // Create the tested core library objects now that the settings are known.
  void createPolicy()
  {
    builder_ = std::make_unique<ObservationBuilder>(default_q_);
    policy_ = std::make_unique<PolicyRunner>(model_path_);
    RCLCPP_INFO(get_logger(), "policy loaded");
  }

  void createSubscribers()
  {
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState & msg) {onJointState(msg);});

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu", 10,
      [this](const sensor_msgs::msg::Imu & msg) {onImu(msg);});

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      [this](const nav_msgs::msg::Odometry & msg) {onOdom(msg);});

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist & msg) {onCmdVel(msg);});
  }

  void createPublisher()
  {
    joint_cmd_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_command", 10);
  }

  // Tick at 50 Hz on the node's clock (follows simulation time when use_sim_time is set).
  void createTimer()
  {
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(kPolicyDt),
      [this]() {onTimer();});
  }

  // The control loop: latest values -> observation -> network -> joint targets -> publish.
  void onTimer()
  {
    // Safety rule 1: wait until every sensor has spoken at least once.
    if (!have_joints_ || !have_imu_ || !have_odom_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "waiting for sensors: joints %s, imu %s, odom %s",
        have_joints_ ? "ok" : "missing",
        have_imu_ ? "ok" : "missing",
        have_odom_ ? "ok" : "missing");
      return;
    }

    VelocityCommand cmd = cmd_;

    // Safety rule 2: no recent /cmd_vel -> stand still.
    const bool timed_out = (now() - last_cmd_time_).seconds() > cmd_timeout_;
    if (timed_out) {
      cmd = {0.0f, 0.0f, 0.0f};
    }
    if (timed_out != cmd_timed_out_) {  // report changes, not states
      cmd_timed_out_ = timed_out;
      if (timed_out) {
        RCLCPP_WARN(get_logger(), "no /cmd_vel for %.1f s: standing still", cmd_timeout_);
      } else {
        RCLCPP_INFO(get_logger(), "/cmd_vel received: following commands");
      }
    }

    // The policy never saw commands outside its training range.
    cmd.vx = std::clamp(cmd.vx, -cmd_limits_[0], cmd_limits_[0]);
    cmd.vy = std::clamp(cmd.vy, -cmd_limits_[1], cmd_limits_[1]);
    cmd.wz = std::clamp(cmd.wz, -cmd_limits_[2], cmd_limits_[2]);

    const Observation obs = builder_->build(state_, cmd, last_action_);
    JointArray action = policy_->run(obs);

    // Safety rule 3: cut off extreme outputs (normal walking never reaches the limit).
    bool clipped = false;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      const float c = std::clamp(action[i], -action_clip_, action_clip_);
      if (c != action[i]) {
        clipped = true;
      }
      action[i] = c;
    }
    if (clipped) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "actions clipped to ±%.1f", action_clip_);
    }

    JointArray target_q{};
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      target_q[i] = default_q_[i] + action_scale_ * action[i];
    }

    last_action_ = action;  // what was actually sent (identical to raw unless clipped)

    sensor_msgs::msg::JointState out;
    out.header.stamp = now();
    out.name = joint_names_;
    out.position.assign(target_q.begin(), target_q.end());
    joint_cmd_pub_->publish(out);
  }

  // Store joint angles and speeds in Isaac Lab order, whatever order the sender uses.
  void onJointState(const sensor_msgs::msg::JointState & msg)
  {
    if (msg.position.size() != msg.name.size() || msg.velocity.size() != msg.name.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "/joint_states without positions or velocities, ignored");
      return;
    }

    std::size_t matched = 0;
    for (std::size_t k = 0; k < msg.name.size(); ++k) {
      const auto it = joint_index_.find(msg.name[k]);
      if (it == joint_index_.end()) {
        continue;  // not one of our 12 joints
      }
      const std::size_t i = it->second;  // k = sender's order, i = Isaac Lab order
      state_.q[i] = static_cast<float>(msg.position[k]);
      state_.dq[i] = static_cast<float>(msg.velocity[k]);
      ++matched;
    }

    if (matched != kNumJoints) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "/joint_states: only %zu of 12 joints found", matched);
      return;
    }
    if (!have_joints_) {
      have_joints_ = true;
      RCLCPP_INFO(get_logger(), "first complete /joint_states, in Isaac Lab order:");
      for (std::size_t i = 0; i < kNumJoints; ++i) {
        RCLCPP_INFO(get_logger(), "  %-16s q %+.3f", joint_names_[i].c_str(), state_.q[i]);
      }
    }
  }

  // Orientation (w first!) and body angular velocity from the IMU.
  void onImu(const sensor_msgs::msg::Imu & msg)
  {
    // ROS stores the quaternion as fields x, y, z, w. Our RobotState wants w FIRST.
    state_.quat_wxyz = {
      static_cast<float>(msg.orientation.w),
      static_cast<float>(msg.orientation.x),
      static_cast<float>(msg.orientation.y),
      static_cast<float>(msg.orientation.z)};
    state_.ang_vel_b = {
      static_cast<float>(msg.angular_velocity.x),
      static_cast<float>(msg.angular_velocity.y),
      static_cast<float>(msg.angular_velocity.z)};

    if (!have_imu_) {
      have_imu_ = true;
      RCLCPP_INFO(get_logger(), "first /imu: quat_wxyz (%+.3f %+.3f %+.3f %+.3f)",
        state_.quat_wxyz[0], state_.quat_wxyz[1], state_.quat_wxyz[2], state_.quat_wxyz[3]);
    }
  }

  // Body linear velocity (ROS convention: odometry twist is in the robot's body frame).
  void onOdom(const nav_msgs::msg::Odometry & msg)
  {
    state_.lin_vel_b = {
      static_cast<float>(msg.twist.twist.linear.x),
      static_cast<float>(msg.twist.twist.linear.y),
      static_cast<float>(msg.twist.twist.linear.z)};

    if (!have_odom_) {
      have_odom_ = true;
      RCLCPP_INFO(get_logger(), "first /odom: lin_vel_b (%+.3f %+.3f %+.3f)",
        state_.lin_vel_b[0], state_.lin_vel_b[1], state_.lin_vel_b[2]);
    }
  }

  // Steering command, plus the time it arrived (for the stand-still timeout).
  void onCmdVel(const geometry_msgs::msg::Twist & msg)
  {
    cmd_ = {
      static_cast<float>(msg.linear.x),
      static_cast<float>(msg.linear.y),
      static_cast<float>(msg.angular.z)};
    last_cmd_time_ = now();
  }

  // Settings
  std::string model_path_;
  float action_scale_{0.0f};
  std::vector<std::string> joint_names_;
  JointArray default_q_{};
  std::unordered_map<std::string, std::size_t> joint_index_;  // joint name -> Isaac Lab index
  double cmd_timeout_{0.0};
  float action_clip_{0.0f};
  std::array<float, 3> cmd_limits_{};  // max |vx|, |vy|, |wz|

  // Core library, created after parameters are known
  std::unique_ptr<ObservationBuilder> builder_;
  std::unique_ptr<PolicyRunner> policy_;
  JointArray last_action_{};  // action sent in the previous step (zeros at start)

  // Latest sensor values (written by callbacks, read by the 50 Hz loop)
  RobotState state_{};
  bool have_joints_{false};
  bool have_imu_{false};
  bool have_odom_{false};

  // Latest command, and when it arrived (time zero = "long ago")
  VelocityCommand cmd_{};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  bool cmd_timed_out_{false};  // for "report changes, not states"

  // Subscribers, publisher and timer (kept alive as members)
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2_policy

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_policy::PolicyNode>());
  rclcpp::shutdown();
  return 0;
}