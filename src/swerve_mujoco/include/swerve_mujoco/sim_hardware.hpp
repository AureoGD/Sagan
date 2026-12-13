// The simulated hardware: 4 STS3215 steering servos and 4 wheel drives
// (Yahboom board + 520 motor) attached to the MuJoCo joints. Takes LowCmd,
// gives joint torques, reports LowState as the real hardware would.

#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <stdexcept>
#include <string>

#include "swerve_mujoco/actuator_models.hpp"
#include "swerve_msgs/msg/low_cmd.hpp"
#include "swerve_msgs/msg/low_state.hpp"

namespace swerve_mujoco
{

struct JointRef
{
  int qpos = -1;      // index in qpos
  int dof = -1;       // index in qvel
  int actuator = -1;  // index in ctrl
};

class SimHardware
{
public:
  static constexpr int kCount = 4;
  static constexpr std::array<const char *, kCount> kNames = {"fl", "fr", "rl", "rr"};

  SimHardware(const mjModel * m, ServoParams servo, const WheelParams & wheel)
  {
    for (int i = 0; i < kCount; ++i) {
      const std::string name = kNames[i];
      steer_[i] = find(m, "steer_" + name);
      wheel_[i] = find(m, "wheel_" + name);
      // Goals are clamped to the steering joint range of the model.
      const int joint = mj_name2id(m, mjOBJ_JOINT, ("steer_" + name).c_str());
      ServoParams p = servo;
      if (m->jnt_limited[joint]) {
        p.min_position = m->jnt_range[2 * joint];
        p.max_position = m->jnt_range[2 * joint + 1];
      }
      servos_[i] = FeetechServo(p);
      wheels_[i] = WheelDrive(wheel);
    }
  }

  void reset(const mjData * d)
  {
    for (int i = 0; i < kCount; ++i) {
      servos_[i].reset(d->qpos[steer_[i].qpos]);
      wheels_[i].reset(d->qpos[wheel_[i].qpos]);
    }
  }

  // A command as it reaches the hardware. active = false after a command
  // timeout: wheels stop, servos keep their last goal.
  void apply(double time, const swerve_msgs::msg::LowCmd & cmd, bool active)
  {
    enabled_ = cmd.enable;
    for (int i = 0; i < kCount; ++i) {
      servos_[i].set_enabled(cmd.enable);
      if (cmd.enable) {
        servos_[i].set_goal(cmd.steer_position[i], cmd.steer_max_speed[i],
            cmd.steer_max_accel[i]);
      }
      const double speed = cmd.enable && active ? cmd.wheel_velocity[i] : 0.0;
      wheels_[i].set_setpoint(time, speed);
    }
  }

  // One physics step: actuator models -> joint torques in d->ctrl.
  void step(mjData * d, double dt)
  {
    for (int i = 0; i < kCount; ++i) {
      d->ctrl[steer_[i].actuator] =
        servos_[i].update(d->qpos[steer_[i].qpos], d->qvel[steer_[i].dof], dt);
      d->ctrl[wheel_[i].actuator] =
        wheels_[i].update(d->time, d->qpos[wheel_[i].qpos], d->qvel[wheel_[i].dof], dt);
    }
  }

  // What the hardware reports (quantized). Flags other than overload are
  // set by the caller.
  swerve_msgs::msg::LowState state(double temperature, double battery_voltage) const
  {
    swerve_msgs::msg::LowState s;
    for (int i = 0; i < kCount; ++i) {
      s.steer_position[i] = servos_[i].measured_position();
      s.steer_velocity[i] = servos_[i].measured_velocity();
      s.steer_load[i] = servos_[i].load();
      s.steer_temperature[i] = temperature;
      s.wheel_position[i] = wheels_[i].measured_position();
      s.wheel_velocity[i] = wheels_[i].measured_speed();
      s.wheel_encoder_count[i] = wheels_[i].encoder_count();
      if (servos_[i].overloaded()) {
        s.error_flags |= swerve_msgs::msg::LowState::ERROR_STEER_OVERLOAD;
      }
    }
    s.battery_voltage = battery_voltage;
    return s;
  }

  bool enabled() const {return enabled_;}
  const FeetechServo & servo(int i) const {return servos_[i];}
  const WheelDrive & wheel(int i) const {return wheels_[i];}

private:
  static JointRef find(const mjModel * m, const std::string & joint)
  {
    const int id = mj_name2id(m, mjOBJ_JOINT, joint.c_str());
    const int actuator = mj_name2id(m, mjOBJ_ACTUATOR, (joint + "_motor").c_str());
    if (id < 0 || actuator < 0) {
      throw std::runtime_error("The model needs joint '" + joint + "' and actuator '" +
              joint + "_motor'");
    }
    return {m->jnt_qposadr[id], m->jnt_dofadr[id], actuator};
  }

  std::array<JointRef, kCount> steer_;
  std::array<JointRef, kCount> wheel_;
  std::array<FeetechServo, kCount> servos_;
  std::array<WheelDrive, kCount> wheels_;
  bool enabled_ = false;
};

}  // namespace swerve_mujoco
