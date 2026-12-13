#include "swerve_controller/swerve_controller.hpp"

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace swerve_controller
{

using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;

controller_interface::CallbackReturn SwerveController::on_init()
{
  const Params d;
  auto_declare<std::vector<std::string>>(
    "steer_joints", {"steer_fl", "steer_fr", "steer_rl", "steer_rr"});
  auto_declare<std::vector<std::string>>(
    "wheel_joints", {"wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"});
  auto_declare<std::vector<double>>("wheel_x", {0.245, 0.245, -0.245, -0.245});
  auto_declare<std::vector<double>>("wheel_y", {0.245, -0.245, 0.245, -0.245});
  auto_declare<double>("wheel_radius", d.wheel_radius);
  auto_declare<double>("max_steer_angle", d.max_steer_angle);
  auto_declare<double>("flip_hysteresis", d.flip_hysteresis);
  auto_declare<double>("flip_stop_angle", d.flip_stop_angle);
  auto_declare<double>("max_wheel_speed", d.max_wheel_speed);
  auto_declare<double>("max_linear_speed", d.max_linear_speed);
  auto_declare<double>("max_angular_speed", d.max_angular_speed);
  auto_declare<double>("max_linear_accel", d.max_linear_accel);
  auto_declare<double>("max_angular_accel", d.max_angular_accel);
  auto_declare<double>("hold_speed", d.hold_speed);
  auto_declare<double>("cmd_deadband", d.cmd_deadband);
  auto_declare<double>("steer_tolerance", d.steer_tolerance);
  auto_declare<double>("steer_stop", d.steer_stop);
  auto_declare<double>("cmd_vel_timeout", d.cmd_vel_timeout);
  auto_declare<std::string>("cmd_vel_topic", d.cmd_vel_topic);
  auto_declare<std::string>("odom_topic", d.odom_topic);
  auto_declare<std::string>("odom_frame_id", d.odom_frame_id);
  auto_declare<std::string>("base_frame_id", d.base_frame_id);
  auto_declare<bool>("publish_tf", d.publish_tf);
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  Params p;
  p.steer_joints = node->get_parameter("steer_joints").as_string_array();
  p.wheel_joints = node->get_parameter("wheel_joints").as_string_array();
  p.wheel_x = node->get_parameter("wheel_x").as_double_array();
  p.wheel_y = node->get_parameter("wheel_y").as_double_array();
  p.wheel_radius = node->get_parameter("wheel_radius").as_double();
  p.max_steer_angle = node->get_parameter("max_steer_angle").as_double();
  p.flip_hysteresis = node->get_parameter("flip_hysteresis").as_double();
  p.flip_stop_angle = node->get_parameter("flip_stop_angle").as_double();
  p.max_wheel_speed = node->get_parameter("max_wheel_speed").as_double();
  p.max_linear_speed = node->get_parameter("max_linear_speed").as_double();
  p.max_angular_speed = node->get_parameter("max_angular_speed").as_double();
  p.max_linear_accel = node->get_parameter("max_linear_accel").as_double();
  p.max_angular_accel = node->get_parameter("max_angular_accel").as_double();
  p.hold_speed = node->get_parameter("hold_speed").as_double();
  p.cmd_deadband = node->get_parameter("cmd_deadband").as_double();
  p.steer_tolerance = node->get_parameter("steer_tolerance").as_double();
  p.steer_stop = node->get_parameter("steer_stop").as_double();
  p.cmd_vel_timeout = node->get_parameter("cmd_vel_timeout").as_double();
  p.cmd_vel_topic = node->get_parameter("cmd_vel_topic").as_string();
  p.odom_topic = node->get_parameter("odom_topic").as_string();
  p.odom_frame_id = node->get_parameter("odom_frame_id").as_string();
  p.base_frame_id = node->get_parameter("base_frame_id").as_string();
  p.publish_tf = node->get_parameter("publish_tf").as_bool();

  const size_t n = p.steer_joints.size();
  if (n == 0 || p.wheel_joints.size() != n || p.wheel_x.size() != n || p.wheel_y.size() != n) {
    RCLCPP_ERROR(node->get_logger(),
      "steer_joints, wheel_joints, wheel_x and wheel_y need the same, non-zero size");
    return CallbackReturn::ERROR;
  }
  if (p.steer_stop <= p.steer_tolerance) {
    RCLCPP_ERROR(node->get_logger(), "steer_stop must be larger than steer_tolerance");
    return CallbackReturn::ERROR;
  }
  try {
    kinematics_ = SwerveKinematics(p.wheel_x, p.wheel_y, p.wheel_radius, p.max_steer_angle,
      p.flip_hysteresis);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  params_ = p;

  cmd_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
    params_.cmd_vel_topic, rclcpp::SystemDefaultsQoS(),
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
      auto command = std::make_shared<Command>();
      command->twist = {msg->linear.x, msg->linear.y, msg->angular.z};
      command->seq = ++received_;
      command_buffer_.writeFromNonRT(command);
    });

  odom_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(
    node->create_publisher<nav_msgs::msg::Odometry>(params_.odom_topic,
    rclcpp::SystemDefaultsQoS()));
  auto & odom = odom_pub_->msg_;
  odom.header.frame_id = params_.odom_frame_id;
  odom.child_frame_id = params_.base_frame_id;
  // Rough covariance: wheel odometry on a planar robot.
  odom.pose.covariance = {};
  odom.twist.covariance = {};
  for (size_t i : {0u, 7u, 35u}) {
    odom.pose.covariance[i] = 0.01;
    odom.twist.covariance[i] = 0.01;
  }
  for (size_t i : {14u, 21u, 28u}) {
    odom.pose.covariance[i] = 1e6;  // z, roll, pitch: not measured
    odom.twist.covariance[i] = 1e6;
  }

  tf_pub_ = std::make_shared<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(
    node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::SystemDefaultsQoS()));
  tf_pub_->msg_.transforms.resize(1);
  tf_pub_->msg_.transforms[0].header.frame_id = params_.odom_frame_id;
  tf_pub_->msg_.transforms[0].child_frame_id = params_.base_frame_id;

  RCLCPP_INFO(node->get_logger(), "Configured for %zu wheels", n);
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration SwerveController::command_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : params_.steer_joints) {
    config.names.push_back(joint + "/" + HW_IF_POSITION);
  }
  for (const auto & joint : params_.wheel_joints) {
    config.names.push_back(joint + "/" + HW_IF_VELOCITY);
  }
  return config;
}

InterfaceConfiguration SwerveController::state_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : params_.steer_joints) {
    config.names.push_back(joint + "/" + HW_IF_POSITION);
  }
  for (const auto & joint : params_.wheel_joints) {
    config.names.push_back(joint + "/" + HW_IF_VELOCITY);
  }
  return config;
}

namespace
{
// Position of the interface named name in a list of loaned interfaces.
template<typename Interfaces>
bool find_interface(const Interfaces & interfaces, const std::string & name, size_t & index)
{
  for (size_t i = 0; i < interfaces.size(); ++i) {
    if (interfaces[i].get_name() == name) {
      index = i;
      return true;
    }
  }
  return false;
}
}  // namespace

CallbackReturn SwerveController::on_activate(const rclcpp_lifecycle::State &)
{
  const size_t n = params_.steer_joints.size();
  handles_ = Handles{};
  handles_.steer_cmd.resize(n);
  handles_.wheel_cmd.resize(n);
  handles_.steer_pos.resize(n);
  handles_.wheel_vel.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const std::string steer_pos = params_.steer_joints[i] + "/" + HW_IF_POSITION;
    const std::string wheel_vel = params_.wheel_joints[i] + "/" + HW_IF_VELOCITY;
    if (!find_interface(command_interfaces_, steer_pos, handles_.steer_cmd[i]) ||
      !find_interface(command_interfaces_, wheel_vel, handles_.wheel_cmd[i]) ||
      !find_interface(state_interfaces_, steer_pos, handles_.steer_pos[i]) ||
      !find_interface(state_interfaces_, wheel_vel, handles_.wheel_vel[i]))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Missing interfaces for wheel %zu", i);
      return CallbackReturn::ERROR;
    }
  }
  reset_state();
  RCLCPP_INFO(get_node()->get_logger(), "Active. Listening on %s", params_.cmd_vel_topic.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveController::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (size_t i = 0; i < handles_.wheel_cmd.size(); ++i) {
    command_interfaces_[handles_.wheel_cmd[i]].set_value(0.0);
  }
  return CallbackReturn::SUCCESS;
}

void SwerveController::reset_state()
{
  applied_ = Twist2D{};
  command_buffer_.writeFromNonRT(nullptr);
  last_seq_ = received_;
  // Start from where the wheels point now, so nothing moves on activation.
  steer_commands_.assign(params_.steer_joints.size(), 0.0);
  for (size_t i = 0; i < steer_commands_.size(); ++i) {
    const double angle = state_interfaces_[handles_.steer_pos[i]].get_value();
    steer_commands_[i] = std::isfinite(angle) ? angle : 0.0;
  }
}

controller_interface::return_type SwerveController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const double dt = std::clamp(period.seconds(), 0.0, 0.1);
  const size_t n = steer_commands_.size();

  // Target twist: the latest /cmd_vel, or zero after the timeout.
  Twist2D target;
  const auto command = *command_buffer_.readFromRT();
  if (command && command->seq != last_seq_) {
    last_seq_ = command->seq;
    last_cmd_time_ = time;
  }
  if (command && (time - last_cmd_time_).seconds() <= params_.cmd_vel_timeout) {
    target = command->twist;
  }
  const double speed = std::hypot(target.vx, target.vy);
  if (speed > params_.max_linear_speed) {
    target.vx *= params_.max_linear_speed / speed;
    target.vy *= params_.max_linear_speed / speed;
  }
  target.wz = std::clamp(target.wz, -params_.max_angular_speed, params_.max_angular_speed);
  // Deadband: a command too small to move the robot (a planner dithering
  // near zero) would only swing the steering back and forth, scrubbing the
  // tyres and twisting the chassis where odometry cannot see it.
  if (kinematics_.fastest_wheel(target) < params_.cmd_deadband) {
    target = Twist2D{};
  }

  // Ramp, inverse kinematics, wheel speed limit.
  Twist2D twist = ramp(applied_, target, params_.max_linear_accel,
      params_.max_angular_accel, dt);
  std::vector<ModuleCommand> modules = kinematics_.inverse(twist, steer_commands_,
      params_.hold_speed);

  // Stop, steer, go: a wheel would have to swing far (a flip at the
  // steering limit) while the robot moves. Brake first with the normal
  // deceleration, wheels where they are; steer once stopped.
  if (kinematics_.fastest_wheel(applied_) > params_.hold_speed) {
    bool swing = false;
    for (size_t i = 0; i < n; ++i) {
      swing = swing || (modules[i].speed != 0.0 &&
        std::abs(modules[i].angle - steer_commands_[i]) > params_.flip_stop_angle);
    }
    if (swing) {
      twist = ramp(applied_, Twist2D{}, params_.max_linear_accel, params_.max_angular_accel, dt);
      modules = kinematics_.inverse(twist, steer_commands_, params_.hold_speed);
    }
  }
  const double scale = SwerveKinematics::speed_scale(modules, params_.max_wheel_speed);

  // Pre-steer: hold the wheels back while any steering is far from its goal.
  double worst_error = 0.0;
  for (size_t i = 0; i < n; ++i) {
    if (modules[i].speed != 0.0) {
      const double measured = state_interfaces_[handles_.steer_pos[i]].get_value();
      if (std::isfinite(measured)) {
        worst_error = std::max(worst_error, std::abs(modules[i].angle - measured));
      }
    }
  }
  const double gate = steering_gate(worst_error, params_.steer_tolerance, params_.steer_stop);

  for (size_t i = 0; i < n; ++i) {
    command_interfaces_[handles_.steer_cmd[i]].set_value(modules[i].angle);
    command_interfaces_[handles_.wheel_cmd[i]].set_value(modules[i].speed * scale * gate);
    steer_commands_[i] = modules[i].angle;
  }
  applied_ = {twist.vx * scale * gate, twist.vy * scale * gate, twist.wz * scale * gate};

  update_odometry(time, dt);
  return controller_interface::return_type::OK;
}

void SwerveController::update_odometry(const rclcpp::Time & time, double dt)
{
  const size_t n = steer_commands_.size();
  std::vector<double> angles(n), speeds(n);
  for (size_t i = 0; i < n; ++i) {
    angles[i] = state_interfaces_[handles_.steer_pos[i]].get_value();
    speeds[i] = state_interfaces_[handles_.wheel_vel[i]].get_value();
    if (!std::isfinite(angles[i]) || !std::isfinite(speeds[i])) {
      return;  // no hardware data yet
    }
  }
  odom_twist_ = kinematics_.forward(angles, speeds);

  // Integrate with the heading at the middle of the step.
  const double yaw_mid = odom_yaw_ + 0.5 * odom_twist_.wz * dt;
  odom_x_ += (odom_twist_.vx * std::cos(yaw_mid) - odom_twist_.vy * std::sin(yaw_mid)) * dt;
  odom_y_ += (odom_twist_.vx * std::sin(yaw_mid) + odom_twist_.vy * std::cos(yaw_mid)) * dt;
  odom_yaw_ = wrap_angle(odom_yaw_ + odom_twist_.wz * dt);

  const double qz = std::sin(odom_yaw_ / 2.0);
  const double qw = std::cos(odom_yaw_ / 2.0);
  if (odom_pub_->trylock()) {
    auto & odom = odom_pub_->msg_;
    odom.header.stamp = time;
    odom.pose.pose.position.x = odom_x_;
    odom.pose.pose.position.y = odom_y_;
    odom.pose.pose.orientation.z = qz;
    odom.pose.pose.orientation.w = qw;
    odom.twist.twist.linear.x = odom_twist_.vx;
    odom.twist.twist.linear.y = odom_twist_.vy;
    odom.twist.twist.angular.z = odom_twist_.wz;
    odom_pub_->unlockAndPublish();
  }
  if (params_.publish_tf && tf_pub_->trylock()) {
    auto & transform = tf_pub_->msg_.transforms[0];
    transform.header.stamp = time;
    transform.transform.translation.x = odom_x_;
    transform.transform.translation.y = odom_y_;
    transform.transform.rotation.z = qz;
    transform.transform.rotation.w = qw;
    tf_pub_->unlockAndPublish();
  }
}

}  // namespace swerve_controller

PLUGINLIB_EXPORT_CLASS(swerve_controller::SwerveController,
  controller_interface::ControllerInterface)
