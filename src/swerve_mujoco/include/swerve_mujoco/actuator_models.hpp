// Actuator models of the 4WS robot, used by the simulator to turn low-level
// commands into joint torques the way the real hardware does.
//
// Plain C++ (no MuJoCo, no ROS) so they can be unit tested and tuned against
// bench measurements. All values in SI units at the joint.
//
//   FeetechServo  STS3215 steering servo: speed/acceleration profile to the
//                 goal, internal position loop on the quantized encoder,
//                 torque limited by a linear torque-speed curve.
//   WheelDrive    520 motor 1:30 driven by the Yahboom board, which runs the
//                 speed PID itself. Modelled as the closed loop the board
//                 gives: dead time + first-order response + acceleration
//                 limit, tracked with the torque the motor can deliver.
//                 The board's speed reading comes from encoder counts.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <utility>

namespace swerve_mujoco
{

constexpr double kTwoPi = 2.0 * M_PI;

// Torque limits of a DC motor (or servo) with a linear torque-speed curve:
// full stall torque at rest, zero torque at the no-load speed. Torque that
// opposes the motion (braking) is limited to the stall torque.
inline double limit_torque(double torque, double speed, double stall, double no_load_speed)
{
  const double ratio = speed / no_load_speed;
  const double max_positive = stall * std::clamp(1.0 - ratio, 0.0, 1.0);
  const double max_negative = stall * std::clamp(1.0 + ratio, 0.0, 1.0);
  return std::clamp(torque, -max_negative, max_positive);
}

// Delays values by a fixed time: get(now) returns the newest value pushed at
// or before now - delay.
template<typename T>
class DelayLine
{
public:
  DelayLine(double delay, T initial)
  : delay_(delay), current_(std::move(initial)) {}

  void push(double time, const T & value) {queue_.emplace_back(time, value);}

  const T & get(double now)
  {
    while (!queue_.empty() && queue_.front().first + delay_ <= now + 1e-12) {
      current_ = queue_.front().second;
      queue_.pop_front();
    }
    return current_;
  }

  void reset(const T & value)
  {
    queue_.clear();
    current_ = value;
  }

private:
  double delay_;
  T current_;
  std::deque<std::pair<double, T>> queue_;
};

struct ServoParams
{
  double stall_torque = 2.9;        // N m (STS3215 12 V: about 30 kg cm)
  double no_load_speed = 4.7;       // rad/s
  double default_max_accel = 38.96; // rad/s^2 when the command gives 0: ACC register 254
  double kp = 30.0;                 // N m/rad, internal position loop
  double kd = 1.0;                  // N m s/rad
  int deadband_ticks = 1;           // no correction within this error
  int ticks_per_rev = 4096;         // encoder resolution
  double min_position = -M_PI;      // rad, goals are clamped to this range
  double max_position = M_PI;
  // Register units of the STS series (goals are integers on the servo):
  // speed in steps/s, acceleration in 100 steps/s^2 (ACC 1..254).
  int max_accel_units = 254;
};

class FeetechServo
{
public:
  FeetechServo() = default;
  explicit FeetechServo(const ServoParams & params)
  : p_(params) {}

  // Goal as written to the servo registers: GOAL_POSITION (steps),
  // GOAL_SPEED (steps/s) and ACC (100 steps/s^2), rounded to whole register
  // units as the driver writes them. max_speed / max_accel of 0 mean "servo
  // maximum" / "servo default", as on the real servo.
  void set_goal(double position, double max_speed, double max_accel)
  {
    goal_ = quantize(std::clamp(position, p_.min_position, p_.max_position));
    const double speed_unit = tick();          // rad/s per GOAL_SPEED unit
    const double accel_unit = 100.0 * tick();  // rad/s^2 per ACC unit
    max_speed_ = max_speed > 0.0 ?
      std::max(1.0, std::round(std::min(max_speed, p_.no_load_speed) / speed_unit)) * speed_unit :
      p_.no_load_speed;
    max_accel_ = max_accel > 0.0 ?
      std::clamp(std::round(max_accel / accel_unit), 1.0, double(p_.max_accel_units)) * accel_unit :
      p_.default_max_accel;
  }

  // Torque on: the servo starts from where it is (no jump).
  void set_enabled(bool enabled)
  {
    if (enabled && !enabled_) {
      ref_position_ = measured_position_;
      ref_velocity_ = 0.0;
      goal_ = std::clamp(measured_position_, p_.min_position, p_.max_position);
    }
    enabled_ = enabled;
  }

  void reset(double position)
  {
    measured_position_ = quantize(position);
    ref_position_ = measured_position_;
    ref_velocity_ = 0.0;
    goal_ = std::clamp(measured_position_, p_.min_position, p_.max_position);
    torque_ = 0.0;
    enabled_ = false;
  }

  // One step of the servo firmware. position / velocity: true joint state.
  // Returns the torque to apply to the joint.
  double update(double position, double velocity, double dt)
  {
    measured_position_ = quantize(position);
    measured_velocity_ = velocity;
    if (!enabled_) {
      ref_position_ = measured_position_;
      ref_velocity_ = 0.0;
      torque_ = 0.0;
      return torque_;
    }
    step_profile(dt);

    const double error = ref_position_ - measured_position_;
    const bool settled = ref_position_ == goal_ && ref_velocity_ == 0.0;
    if (settled && std::abs(error) <= p_.deadband_ticks * tick() + 1e-12) {
      torque_ = 0.0;  // inside the dead band: the real servo stops driving
    } else {
      torque_ = p_.kp * error + p_.kd * (ref_velocity_ - velocity);
    }
    torque_ = limit_torque(torque_, velocity, p_.stall_torque, p_.no_load_speed);
    return torque_;
  }

  double measured_position() const {return measured_position_;}
  double measured_velocity() const {return measured_velocity_;}
  // Load as the servo reports it: torque as a fraction of the stall torque.
  double load() const {return torque_ / p_.stall_torque;}
  bool overloaded() const {return std::abs(load()) > 0.99;}
  double goal() const {return goal_;}

private:
  double tick() const {return kTwoPi / p_.ticks_per_rev;}
  double quantize(double angle) const {return std::round(angle / tick()) * tick();}

  // Trapezoidal profile: accelerate to max_speed, brake in time to stop at
  // the goal.
  void step_profile(double dt)
  {
    const double remaining = goal_ - ref_position_;
    const double brake_speed = std::sqrt(2.0 * max_accel_ * std::abs(remaining));
    const double target = std::copysign(std::min(max_speed_, brake_speed), remaining);
    const double dv = std::clamp(target - ref_velocity_, -max_accel_ * dt, max_accel_ * dt);
    ref_velocity_ += dv;
    ref_position_ += ref_velocity_ * dt;
    // Arrived (or passed it): snap to the goal.
    if ((goal_ - ref_position_) * remaining <= 0.0 ||
      std::abs(goal_ - ref_position_) < 1e-6)
    {
      ref_position_ = goal_;
      ref_velocity_ = 0.0;
    }
  }

  ServoParams p_;
  bool enabled_ = false;
  double goal_ = 0.0;
  double max_speed_ = 0.0;
  double max_accel_ = 0.0;
  double ref_position_ = 0.0;
  double ref_velocity_ = 0.0;
  double measured_position_ = 0.0;
  double measured_velocity_ = 0.0;
  double torque_ = 0.0;
};

struct WheelParams
{
  double time_constant = 0.08;   // s, closed-loop speed response of the board
  double dead_time = 0.02;       // s, board reaction delay
  double max_accel = 200.0;      // rad/s^2, ramp limit of the board (if any)
  double max_speed = 30.0;       // rad/s, setpoints are clamped to this
  double stall_torque = 1.0;     // N m at the wheel (motor x gearbox)
  double no_load_speed = 35.0;   // rad/s at the wheel (about 333 rpm)
  double tracking_gain = 1.0;    // N m s/rad, how hard the motor follows (P)
  double integral_gain = 10.0;   // N m/rad, removes the steady error under load (I)
  int counts_per_rev = 1320;     // encoder counts per wheel turn (11 x 4 x 30)
  double speed_period = 0.01;    // s, the board measures speed over this time
};

class WheelDrive
{
public:
  WheelDrive()
  : setpoint_delay_(0.0, 0.0) {}
  explicit WheelDrive(const WheelParams & params)
  : p_(params), setpoint_delay_(params.dead_time, 0.0) {}

  void set_setpoint(double time, double speed)
  {
    setpoint_delay_.push(time, std::clamp(speed, -p_.max_speed, p_.max_speed));
  }

  void reset(double position)
  {
    setpoint_delay_.reset(0.0);
    reference_ = 0.0;
    torque_ = 0.0;
    integral_ = 0.0;
    count_ = counts_at(position);
    last_count_ = count_;
    measured_speed_ = 0.0;
    since_measure_ = 0.0;
  }

  // One step of the board + motor. time: simulation time, position /
  // velocity: true wheel state. Returns the wheel torque.
  double update(double time, double position, double velocity, double dt)
  {
    // Board side: delayed setpoint, first-order response, acceleration limit.
    const double setpoint = setpoint_delay_.get(time);
    double change = (setpoint - reference_) * std::min(1.0, dt / p_.time_constant);
    change = std::clamp(change, -p_.max_accel * dt, p_.max_accel * dt);
    reference_ += change;

    // Motor side: the board's PI speed loop, limited to what the motor can
    // give. The integral holds the speed under load (the board runs a PID);
    // it stops growing while the torque is saturated (anti-windup).
    const double error = reference_ - velocity;
    const double wanted = p_.tracking_gain * error + p_.integral_gain * (integral_ + error * dt);
    torque_ = limit_torque(wanted, velocity, p_.stall_torque, p_.no_load_speed);
    if (std::abs(torque_ - wanted) < 1e-12) {
      integral_ += error * dt;
    }

    // Encoder and the board's speed measurement.
    count_ = counts_at(position);
    since_measure_ += dt;
    if (since_measure_ >= p_.speed_period - 1e-9) {
      measured_speed_ = (count_ - last_count_) * (kTwoPi / p_.counts_per_rev) / since_measure_;
      last_count_ = count_;
      since_measure_ = 0.0;
    }
    return torque_;
  }

  int32_t encoder_count() const {return count_;}
  double measured_position() const {return count_ * kTwoPi / p_.counts_per_rev;}
  double measured_speed() const {return measured_speed_;}
  double torque() const {return torque_;}

private:
  int32_t counts_at(double position) const
  {
    return static_cast<int32_t>(std::floor(position / kTwoPi * p_.counts_per_rev));
  }

  WheelParams p_;
  DelayLine<double> setpoint_delay_;
  double reference_ = 0.0;
  double torque_ = 0.0;
  double integral_ = 0.0;
  int32_t count_ = 0;
  int32_t last_count_ = 0;
  double measured_speed_ = 0.0;
  double since_measure_ = 0.0;
};

}  // namespace swerve_mujoco
