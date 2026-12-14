// Swerve (4WS) kinematics, ported from the Python prototype
// (simulate_4ws.py: wheel_commands, acceleration ramp, steering gate).
// Plain C++ + Eigen, no ROS, so it can be unit tested.
//
// Frames: body x forward, y left, z up. Wheel speed in rad/s, positive =
// rolling forward along the wheel's heading.

#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace swerve_controller
{

struct Twist2D
{
  double vx = 0.0;  // m/s
  double vy = 0.0;  // m/s
  double wz = 0.0;  // rad/s
};

struct ModuleCommand
{
  double angle = 0.0;  // rad, steering angle
  double speed = 0.0;  // rad/s, wheel speed
};

inline double wrap_angle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

class SwerveKinematics
{
public:
  SwerveKinematics() = default;

  // x, y: wheel contact points in the body frame (m). flip_hysteresis: how
  // far (rad) the wanted direction may go past the steering limit before
  // the wheel flips to the other side; meanwhile it stays at the limit.
  SwerveKinematics(
    std::vector<double> x, std::vector<double> y, double wheel_radius,
    double max_steer_angle, double flip_hysteresis = 0.0)
  : x_(std::move(x)), y_(std::move(y)), radius_(wheel_radius), max_steer_(max_steer_angle),
    hysteresis_(flip_hysteresis)
  {
    if (x_.size() != y_.size() || x_.size() < 2) {
      throw std::invalid_argument("wheel_x and wheel_y need the same size (>= 2)");
    }
    if (radius_ <= 0.0) {
      throw std::invalid_argument("wheel_radius must be positive");
    }
    // Least squares for the forward kinematics: rows [1 0 -y], [0 1 x].
    Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
    for (size_t i = 0; i < x_.size(); ++i) {
      const Eigen::Vector3d row_x(1.0, 0.0, -y_[i]);
      const Eigen::Vector3d row_y(0.0, 1.0, x_[i]);
      normal += row_x * row_x.transpose() + row_y * row_y.transpose();
    }
    normal_inverse_ = normal.inverse();
  }

  size_t size() const {return x_.size();}

  // Inverse kinematics. Each wheel can point along its velocity (speed +)
  // or the opposite way (speed -); the option inside the steering range and
  // closest to the previous angle wins, so wheels never swing 180 degrees
  // needlessly. Below hold_speed (m/s at the wheel) a wheel keeps its angle.
  std::vector<ModuleCommand> inverse(
    const Twist2D & twist, const std::vector<double> & previous_angles,
    double hold_speed) const
  {
    std::vector<ModuleCommand> out(size());
    for (size_t i = 0; i < size(); ++i) {
      const double vx = twist.vx - twist.wz * y_[i];
      const double vy = twist.vy + twist.wz * x_[i];
      const double speed = std::hypot(vx, vy);
      const double previous = previous_angles.at(i);
      if (speed < hold_speed) {
        out[i] = {previous, 0.0};
        continue;
      }
      const double forward = std::atan2(vy, vx);
      const double backward = wrap_angle(forward + M_PI);
      out[i] = pick(forward, backward, speed / radius_, previous);
    }
    return out;
  }

  // Ground speed (m/s) of the fastest wheel for a body twist.
  double fastest_wheel(const Twist2D & twist) const
  {
    double fastest = 0.0;
    for (size_t i = 0; i < size(); ++i) {
      fastest = std::max(fastest, std::hypot(twist.vx - twist.wz * y_[i],
        twist.vy + twist.wz * x_[i]));
    }
    return fastest;
  }

  // Forward kinematics: body twist that best fits the measured wheel
  // angles and speeds (least squares over all wheels).
  Twist2D forward(const std::vector<double> & angles, const std::vector<double> & speeds) const
  {
    Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < size(); ++i) {
      const double v = speeds.at(i) * radius_;
      const double vx = v * std::cos(angles.at(i));
      const double vy = v * std::sin(angles.at(i));
      rhs += Eigen::Vector3d(1.0, 0.0, -y_[i]) * vx + Eigen::Vector3d(0.0, 1.0, x_[i]) * vy;
    }
    const Eigen::Vector3d solution = normal_inverse_ * rhs;
    return {solution[0], solution[1], solution[2]};
  }

  // Largest body twist the wheels can follow: returns the factor (<= 1)
  // that brings the fastest wheel down to max_wheel_speed.
  static double speed_scale(const std::vector<ModuleCommand> & commands, double max_wheel_speed)
  {
    double fastest = 0.0;
    for (const auto & c : commands) {
      fastest = std::max(fastest, std::abs(c.speed));
    }
    return fastest > max_wheel_speed ? max_wheel_speed / fastest : 1.0;
  }

private:
  ModuleCommand pick(double forward, double backward, double speed, double previous) const
  {
    // The steering joint has hard limits: the swing is the plain difference
    // of angles, not the shortest way round the circle. Try every angle that
    // points the wheel along (speed +) or against (speed -) the wanted
    // direction, +/- one turn, and take the smallest swing inside the range.
    // Angles up to the hysteresis past the limit are accepted when they are
    // the closest: a wheel at the limit does not flip back and forth.
    const double limit = max_steer_ + hysteresis_ + 1e-9;
    bool found = false;
    ModuleCommand best{previous, 0.0};
    double best_swing = 0.0;
    for (int side = 0; side < 2; ++side) {
      const double base = side == 0 ? forward : backward;
      const double sign = side == 0 ? 1.0 : -1.0;
      for (int turn = -1; turn <= 1; ++turn) {
        const double angle = base + 2.0 * M_PI * turn;
        if (std::abs(angle) > limit) {
          continue;
        }
        const double swing = std::abs(angle - previous);
        if (!found || swing < best_swing - 1e-12) {
          found = true;
          best = {angle, sign * speed};
          best_swing = swing;
        }
      }
    }
    if (found) {
      return clamped(best.angle, best.speed);
    }
    // Neither fits a narrow steering range: steer to the limit.
    return clamped(forward, speed);
  }

  // Steer to the angle, or to the limit if it is past it, driving only the
  // part of the speed along the wheel.
  ModuleCommand clamped(double angle, double speed) const
  {
    const double limited = std::clamp(angle, -max_steer_, max_steer_);
    return {limited, speed * std::cos(angle - limited)};
  }

  std::vector<double> x_, y_;
  double radius_ = 0.1;
  double max_steer_ = M_PI / 2;
  double hysteresis_ = 0.0;
  Eigen::Matrix3d normal_inverse_ = Eigen::Matrix3d::Identity();
};

// Move current toward target with limited acceleration. All three
// components move together along the straight line to the target, so a
// twist ramping up from rest stays proportional to the target: the wheels
// point where the target needs them from the first step.
inline Twist2D ramp(
  const Twist2D & current, const Twist2D & target, double max_linear_accel,
  double max_angular_accel, double dt)
{
  const double dx = target.vx - current.vx;
  const double dy = target.vy - current.vy;
  const double dw = target.wz - current.wz;
  // Time each part needs at its acceleration limit; the slowest sets the pace.
  const double needed = std::max(std::hypot(dx, dy) / max_linear_accel,
      std::abs(dw) / max_angular_accel);
  const double k = needed > dt ? dt / needed : 1.0;
  return {current.vx + k * dx, current.vy + k * dy, current.wz + k * dw};
}

// Steering gate (pre-steer): 1 while the wheels point where they should,
// falling linearly to 0 between full_below and zero_above (rad of error).
inline double steering_gate(double error, double full_below, double zero_above)
{
  if (error <= full_below) {
    return 1.0;
  }
  if (error >= zero_above) {
    return 0.0;
  }
  return (zero_above - error) / (zero_above - full_below);
}

}  // namespace swerve_controller
