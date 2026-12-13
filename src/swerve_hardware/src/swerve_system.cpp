#include "swerve_hardware/swerve_system.hpp"

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <cmath>
#include <limits>

namespace swerve_hardware
{

using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;

namespace
{

const std::array<const char *, SwerveSystem::kCount> kWheels = {"fl", "fr", "rl", "rr"};

rclcpp::Logger logger() {return rclcpp::get_logger("SwerveSystem");}

double param(
  const std::unordered_map<std::string, std::string> & params, const std::string & name,
  double fallback)
{
  const auto it = params.find(name);
  return it == params.end() ? fallback : std::stod(it->second);
}

std::string param(
  const std::unordered_map<std::string, std::string> & params, const std::string & name,
  const std::string & fallback)
{
  const auto it = params.find(name);
  return it == params.end() ? fallback : it->second;
}

bool has_interfaces(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces,
  const std::vector<std::string> & names)
{
  for (const auto & name : names) {
    bool found = false;
    for (const auto & interface : interfaces) {
      found = found || interface.name == name;
    }
    if (!found) {
      return false;
    }
  }
  return true;
}

}  // namespace

SwerveSystem::~SwerveSystem()
{
  stop_bridge();
}

CallbackReturn SwerveSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & p = info_.hardware_parameters;
  try {
    cmd_topic_ = param(p, "cmd_topic", cmd_topic_);
    state_topic_ = param(p, "state_topic", state_topic_);
    steer_max_speed_ = param(p, "steer_max_speed", steer_max_speed_);
    steer_max_accel_ = param(p, "steer_max_accel", steer_max_accel_);
    state_timeout_ = param(p, "state_timeout", state_timeout_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "Bad hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  // The joints must be exactly steer_* and wheel_* for fl, fr, rl, rr.
  for (int i = 0; i < kCount; ++i) {
    steer_names_[i] = std::string("steer_") + kWheels[i];
    wheel_names_[i] = std::string("wheel_") + kWheels[i];
  }
  if (info_.joints.size() != 2 * kCount) {
    RCLCPP_ERROR(logger(), "Expected %d joints, got %zu", 2 * kCount, info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (const auto & joint : info_.joints) {
    bool steer = false, wheel = false;
    for (int i = 0; i < kCount; ++i) {
      steer = steer || joint.name == steer_names_[i];
      wheel = wheel || joint.name == wheel_names_[i];
    }
    const std::vector<std::string> command = {steer ? HW_IF_POSITION : HW_IF_VELOCITY};
    const std::vector<std::string> state = {HW_IF_POSITION, HW_IF_VELOCITY};
    if ((!steer && !wheel) || !has_interfaces(joint.command_interfaces, command) ||
      !has_interfaces(joint.state_interfaces, state))
    {
      RCLCPP_ERROR(logger(), "Joint '%s': expected steer_* (command position) or wheel_* "
        "(command velocity), both with state position and velocity", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }

  steer_command_.fill(std::numeric_limits<double>::quiet_NaN());
  wheel_command_.fill(std::numeric_limits<double>::quiet_NaN());
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> SwerveSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (int i = 0; i < kCount; ++i) {
    out.emplace_back(steer_names_[i], HW_IF_POSITION, &steer_position_[i]);
    out.emplace_back(steer_names_[i], HW_IF_VELOCITY, &steer_velocity_[i]);
    out.emplace_back(wheel_names_[i], HW_IF_POSITION, &wheel_position_[i]);
    out.emplace_back(wheel_names_[i], HW_IF_VELOCITY, &wheel_velocity_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> SwerveSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (int i = 0; i < kCount; ++i) {
    out.emplace_back(steer_names_[i], HW_IF_POSITION, &steer_command_[i]);
    out.emplace_back(wheel_names_[i], HW_IF_VELOCITY, &wheel_command_[i]);
  }
  return out;
}

void SwerveSystem::start_bridge()
{
  // Own arguments only: the controller manager's remappings and node name
  // must not apply to this node.
  node_ = rclcpp::Node::make_shared("swerve_hardware_bridge",
      rclcpp::NodeOptions().use_global_arguments(false));
  cmd_pub_ = node_->create_publisher<swerve_msgs::msg::LowCmd>(cmd_topic_, 10);
  state_sub_ = node_->create_subscription<swerve_msgs::msg::LowState>(
    state_topic_, 10, [this](swerve_msgs::msg::LowState::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      latest_state_ = *msg;
      latest_state_time_ = std::chrono::steady_clock::now();
      have_state_ = true;
    });
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  spinner_ = std::thread([this] {executor_->spin();});
}

void SwerveSystem::stop_bridge()
{
  if (executor_) {
    executor_->cancel();
  }
  if (spinner_.joinable()) {
    spinner_.join();
  }
  executor_.reset();
  state_sub_.reset();
  cmd_pub_.reset();
  node_.reset();
}

CallbackReturn SwerveSystem::on_configure(const rclcpp_lifecycle::State &)
{
  start_bridge();
  RCLCPP_INFO(logger(), "Bridge up: commands on %s, state from %s",
    cmd_topic_.c_str(), state_topic_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // Wait briefly for the hardware (or simulator), so the steering starts
  // from where it really is.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  bool have = false;
  while (!have && std::chrono::steady_clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      have = have_state_;
    }
    if (!have) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  if (!have) {
    RCLCPP_WARN(logger(), "No LowState on %s yet: is the simulator or swerve_driver running?",
      state_topic_.c_str());
  }
  read(rclcpp::Time(), rclcpp::Duration(0, 0));
  for (int i = 0; i < kCount; ++i) {
    steer_command_[i] = steer_position_[i];
    wheel_command_[i] = 0.0;
  }
  active_ = true;
  RCLCPP_INFO(logger(), "Active: hardware enabled");
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  publish(false, node_ ? node_->now() : rclcpp::Time());
  RCLCPP_INFO(logger(), "Inactive: hardware disabled");
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_bridge();
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type SwerveSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!have_state_) {
    return hardware_interface::return_type::OK;
  }
  for (int i = 0; i < kCount; ++i) {
    steer_position_[i] = latest_state_.steer_position[i];
    steer_velocity_[i] = latest_state_.steer_velocity[i];
    wheel_position_[i] = latest_state_.wheel_position[i];
    wheel_velocity_[i] = latest_state_.wheel_velocity[i];
  }

  static rclcpp::Clock steady(RCL_STEADY_TIME);
  const double age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - latest_state_time_).count();
  if (active_ && age > state_timeout_) {
    RCLCPP_WARN_THROTTLE(logger(), steady, 2000,
      "LowState is %.2f s old: hardware or simulator not responding", age);
  }
  if (latest_state_.error_flags != last_error_flags_) {
    RCLCPP_INFO(logger(), "Hardware error flags: %u", latest_state_.error_flags);
    last_error_flags_ = latest_state_.error_flags;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SwerveSystem::write(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (active_) {
    publish(true, time);
  }
  return hardware_interface::return_type::OK;
}

void SwerveSystem::publish(bool enable, const rclcpp::Time & time)
{
  if (!cmd_pub_) {
    return;
  }
  swerve_msgs::msg::LowCmd cmd;
  cmd.stamp = time;
  cmd.enable = enable;
  for (int i = 0; i < kCount; ++i) {
    // No command yet (NaN): hold the steering where it is, wheels stopped.
    cmd.steer_position[i] = std::isfinite(steer_command_[i]) ?
      steer_command_[i] : steer_position_[i];
    cmd.steer_max_speed[i] = steer_max_speed_;
    cmd.steer_max_accel[i] = steer_max_accel_;
    cmd.wheel_velocity[i] = std::isfinite(wheel_command_[i]) ? wheel_command_[i] : 0.0;
  }
  cmd_pub_->publish(cmd);
}

}  // namespace swerve_hardware

PLUGINLIB_EXPORT_CLASS(swerve_hardware::SwerveSystem, hardware_interface::SystemInterface)
