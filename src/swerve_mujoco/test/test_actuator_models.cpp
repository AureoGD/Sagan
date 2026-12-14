// Unit tests of the actuator models, each driving a plain inertia.

#include <gtest/gtest.h>

#include <cmath>

#include "swerve_mujoco/actuator_models.hpp"

using swerve_mujoco::DelayLine;
using swerve_mujoco::FeetechServo;
using swerve_mujoco::limit_torque;
using swerve_mujoco::ServoParams;
using swerve_mujoco::WheelDrive;
using swerve_mujoco::WheelParams;

namespace
{

constexpr double kDt = 0.002;
constexpr double kSteerInertia = 0.012;  // kg m^2, steering axis of the model
constexpr double kWheelInertia = 0.013;  // kg m^2, wheel axle of the model

// Joint driven by a torque, with viscous friction.
struct Joint
{
  double inertia;
  double damping;
  double position = 0.0;
  double velocity = 0.0;

  void step(double torque)
  {
    velocity += (torque - damping * velocity) / inertia * kDt;
    position += velocity * kDt;
  }
};

}  // namespace

TEST(LimitTorque, FollowsTheTorqueSpeedCurve)
{
  EXPECT_DOUBLE_EQ(limit_torque(10.0, 0.0, 2.0, 4.0), 2.0);   // stall
  EXPECT_DOUBLE_EQ(limit_torque(10.0, 2.0, 2.0, 4.0), 1.0);   // half speed
  EXPECT_DOUBLE_EQ(limit_torque(10.0, 4.0, 2.0, 4.0), 0.0);   // no-load speed
  EXPECT_DOUBLE_EQ(limit_torque(-10.0, 4.0, 2.0, 4.0), -2.0); // braking
  EXPECT_DOUBLE_EQ(limit_torque(0.5, 1.0, 2.0, 4.0), 0.5);    // inside limits
}

TEST(DelayLine, ReturnsValuesAfterTheDelay)
{
  DelayLine<int> line(0.01, 0);
  line.push(0.0, 5);
  EXPECT_EQ(line.get(0.005), 0);
  EXPECT_EQ(line.get(0.010), 5);
  line.push(0.02, 7);
  EXPECT_EQ(line.get(0.025), 5);
  EXPECT_EQ(line.get(0.031), 7);
}

TEST(FeetechServo, ReachesTheGoalWithinTheSpeedLimit)
{
  FeetechServo servo{ServoParams{}};
  Joint joint{kSteerInertia, 0.05};
  servo.reset(0.0);
  servo.set_enabled(true);
  const double goal = M_PI / 4;
  const double max_speed = 2.0;
  servo.set_goal(goal, max_speed, 20.0);

  double peak_speed = 0.0;
  double reached = -1.0;
  for (int i = 0; i < 1000; ++i) {
    joint.step(servo.update(joint.position, joint.velocity, kDt));
    peak_speed = std::max(peak_speed, std::abs(joint.velocity));
    if (reached < 0 && std::abs(joint.position - goal) < 0.01) {
      reached = i * kDt;
    }
  }
  // Profile: 0.1 s to accelerate, cruise, 0.1 s to brake: about 0.49 s.
  EXPECT_GT(reached, 0.4);
  EXPECT_LT(reached, 0.7);
  EXPECT_LT(peak_speed, max_speed * 1.1);
  const double tick = 2 * M_PI / 4096;
  EXPECT_NEAR(joint.position, goal, 2 * tick);
}

TEST(FeetechServo, TorqueIsLimitedByTheStallTorque)
{
  ServoParams params;
  FeetechServo servo(params);
  servo.reset(0.0);
  servo.set_enabled(true);
  servo.set_goal(1.0, 0.0, 1000.0);
  Joint blocked{1e9, 0.0};  // cannot move
  for (int i = 0; i < 200; ++i) {
    blocked.step(servo.update(blocked.position, 0.0, kDt));
  }
  EXPECT_NEAR(std::abs(servo.load()), 1.0, 1e-9);
  EXPECT_TRUE(servo.overloaded());
}

TEST(FeetechServo, DisabledGivesNoTorqueAndEnablingDoesNotJump)
{
  FeetechServo servo{ServoParams{}};
  servo.reset(0.0);
  EXPECT_DOUBLE_EQ(servo.update(0.3, 0.0, kDt), 0.0);
  servo.set_enabled(true);
  // No new goal: the servo holds where it is instead of going back to 0.
  const double torque = servo.update(0.3, 0.0, kDt);
  EXPECT_NEAR(torque, 0.0, 1e-9);
  EXPECT_NEAR(servo.goal(), 0.3, 2 * M_PI / 4096);
}

TEST(FeetechServo, GoalsAreClampedToTheRange)
{
  FeetechServo servo{ServoParams{}};
  servo.reset(0.0);
  servo.set_enabled(true);
  servo.set_goal(4.0, 0.0, 0.0);   // past the +/-180 deg single-turn range
  EXPECT_NEAR(servo.goal(), M_PI, 1e-12);
}

TEST(FeetechServo, GoalIsWholeRegisterSteps)
{
  FeetechServo servo{ServoParams{}};
  servo.reset(0.0);
  servo.set_enabled(true);
  servo.set_goal(0.1234, 2.0, 10.0);
  const double steps = servo.goal() / (2 * M_PI / 4096);
  EXPECT_NEAR(steps, std::round(steps), 1e-9);
  EXPECT_NEAR(servo.goal(), 0.1234, 0.5 * 2 * M_PI / 4096 + 1e-12);
}

TEST(WheelDrive, FollowsTheSetpointAfterTheDeadTime)
{
  WheelParams params;
  WheelDrive wheel(params);
  Joint joint{kWheelInertia, 0.001};
  wheel.reset(0.0);
  wheel.set_setpoint(0.0, 10.0);

  double at_dead_time = 0.0, at_one_tau = 0.0;
  for (int i = 0; i < 1000; ++i) {
    const double t = i * kDt;
    joint.step(wheel.update(t, joint.position, joint.velocity, kDt));
    if (std::abs(t - params.dead_time) < kDt / 2) {
      at_dead_time = joint.velocity;
    }
    if (std::abs(t - (params.dead_time + params.time_constant)) < kDt / 2) {
      at_one_tau = joint.velocity;
    }
  }
  EXPECT_LT(std::abs(at_dead_time), 0.1);  // nothing happens before the dead time
  // First order: about 63 % after one time constant (a bit less: the motor
  // follows the reference with its own lag).
  EXPECT_GT(at_one_tau, 4.5);
  EXPECT_LT(at_one_tau, 7.0);
  EXPECT_NEAR(joint.velocity, 10.0, 0.2);
  // The board's reading is quantized by the encoder counts.
  const double step = 2 * M_PI / params.counts_per_rev / params.speed_period;
  EXPECT_NEAR(wheel.measured_speed(), 10.0, step);
}

TEST(WheelDrive, SpeedIsLimitedByTheMotor)
{
  WheelParams params;
  params.max_speed = 100.0;  // allow a setpoint above what the motor can do
  WheelDrive wheel(params);
  const double damping = 0.001;
  Joint joint{kWheelInertia, damping};
  wheel.reset(0.0);
  wheel.set_setpoint(0.0, 100.0);
  for (int i = 0; i < 3000; ++i) {
    joint.step(wheel.update(i * kDt, joint.position, joint.velocity, kDt));
  }
  // Top speed: where the motor torque stall * (1 - w / w0) equals the friction.
  const double top = params.stall_torque /
    (params.stall_torque / params.no_load_speed + damping);
  EXPECT_NEAR(joint.velocity, top, 0.05 * top);
  EXPECT_LT(joint.velocity, params.no_load_speed);
}
