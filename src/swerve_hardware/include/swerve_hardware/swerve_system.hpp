// ros2_control hardware plugin of the 4WS robot.
//
// The boundary to the hardware is a pair of topics, as on the Go2:
//   write() publishes swerve_msgs/LowCmd   on cmd_topic
//   read()  takes     swerve_msgs/LowState from state_topic
// The simulator (swerve_mujoco) and the real driver (swerve_driver) both
// speak these topics, so this plugin is the same for sim and robot.
//
// Joints (names fixed): steer_{fl,fr,rl,rr}: command position, state
// position + velocity; wheel_{fl,fr,rl,rr}: command velocity, state
// position + velocity.
//
// Hardware parameters (URDF <ros2_control><hardware><param>):
//   cmd_topic        default /swerve/low_cmd
//   state_topic      default /swerve/low_state
//   steer_max_speed  rad/s written to the servos (0 = servo maximum)
//   steer_max_accel  rad/s^2 written to the servos (0 = servo default)
//   state_timeout    s; older LowState is reported as stale

#pragma once

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "swerve_msgs/msg/low_cmd.hpp"
#include "swerve_msgs/msg/low_state.hpp"

namespace swerve_hardware
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class SwerveSystem : public hardware_interface::SystemInterface
{
public:
  static constexpr int kCount = 4;

  ~SwerveSystem() override;

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void start_bridge();
  void stop_bridge();
  void publish(bool enable, const rclcpp::Time & time);

  // Parameters.
  std::string cmd_topic_ = "/swerve/low_cmd";
  std::string state_topic_ = "/swerve/low_state";
  double steer_max_speed_ = 0.0;
  double steer_max_accel_ = 0.0;
  double state_timeout_ = 0.1;

  // Joint values exported to ros2_control, ordered fl, fr, rl, rr.
  std::array<double, kCount> steer_position_{}, steer_velocity_{}, steer_command_{};
  std::array<double, kCount> wheel_position_{}, wheel_velocity_{}, wheel_command_{};
  std::array<std::string, kCount> steer_names_, wheel_names_;

  // Topic bridge: its own node, spun in its own thread.
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::thread spinner_;
  rclcpp::Publisher<swerve_msgs::msg::LowCmd>::SharedPtr cmd_pub_;
  rclcpp::Subscription<swerve_msgs::msg::LowState>::SharedPtr state_sub_;

  std::mutex state_mutex_;
  swerve_msgs::msg::LowState latest_state_;
  std::chrono::steady_clock::time_point latest_state_time_;
  bool have_state_ = false;
  bool active_ = false;
  uint8_t last_error_flags_ = 0;
};

}  // namespace swerve_hardware
