// ros2_control controller for a 4WS (swerve) robot.
//
// In:  /cmd_vel (geometry_msgs/Twist), body frame.
// Out: steering position and wheel velocity commands; /odom
//      (nav_msgs/Odometry) and the odom -> base_link transform on /tf.
//
// Each update: ramp the body twist (acceleration limits), inverse
// kinematics, slow the wheels while the steering is still turning
// (pre-steer), and integrate wheel odometry from the measured joints.

#pragma once

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "swerve_controller/swerve_kinematics.hpp"

namespace swerve_controller
{

class SwerveController : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // A /cmd_vel message. seq tells the update loop that a new one arrived;
  // its time is taken from the update loop's clock (sim or real time).
  struct Command
  {
    Twist2D twist;
    uint64_t seq = 0;
  };

  struct Params
  {
    std::vector<std::string> steer_joints, wheel_joints;
    std::vector<double> wheel_x, wheel_y;
    double wheel_radius = 0.1;
    double max_steer_angle = M_PI / 2;
    double flip_hysteresis = 0.17;
    double flip_stop_angle = 1.05;
    double max_wheel_speed = 25.0;
    double max_linear_speed = 1.5;
    double max_angular_speed = 3.0;
    double max_linear_accel = 1.0;
    double max_angular_accel = 3.0;
    double hold_speed = 0.005;
    double cmd_deadband = 0.03;
    double steer_tolerance = 0.087;
    double steer_stop = 0.52;
    double cmd_vel_timeout = 0.5;
    std::string cmd_vel_topic = "/cmd_vel";
    std::string odom_topic = "/odom";
    std::string odom_frame_id = "odom";
    std::string base_frame_id = "base_link";
    bool publish_tf = true;
  };

  // Indices into command_interfaces_ / state_interfaces_, per wheel.
  struct Handles
  {
    std::vector<size_t> steer_cmd, wheel_cmd, steer_pos, wheel_vel;
  };

  void reset_state();
  void update_odometry(const rclcpp::Time & time, double dt);

  Params params_;
  Handles handles_;
  SwerveKinematics kinematics_;

  realtime_tools::RealtimeBuffer<std::shared_ptr<Command>> command_buffer_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>> odom_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>> tf_pub_;

  std::atomic<uint64_t> received_{0};   // messages received (subscriber thread)
  uint64_t last_seq_ = 0;               // last message seen by update()
  rclcpp::Time last_cmd_time_;          // update() time when it was seen
  Twist2D applied_;                     // twist commanded last update
  std::vector<double> steer_commands_;  // last steering command per wheel
  double odom_x_ = 0.0, odom_y_ = 0.0, odom_yaw_ = 0.0;
  Twist2D odom_twist_;
};

}  // namespace swerve_controller
