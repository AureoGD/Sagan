// Unit tests of the swerve kinematics (robot geometry of the prototype).

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "swerve_controller/swerve_kinematics.hpp"

using swerve_controller::ModuleCommand;
using swerve_controller::ramp;
using swerve_controller::steering_gate;
using swerve_controller::SwerveKinematics;
using swerve_controller::Twist2D;

namespace
{

constexpr double kRadius = 0.1;
const std::vector<double> kZero(4, 0.0);

SwerveKinematics robot()
{
  return SwerveKinematics({0.245, 0.245, -0.245, -0.245}, {0.245, -0.245, 0.245, -0.245},
           kRadius, M_PI / 2);
}

double deg(double d) {return d * M_PI / 180.0;}

}  // namespace

TEST(Inverse, StraightAhead)
{
  const auto cmd = robot().inverse({0.5, 0.0, 0.0}, kZero, 0.005);
  for (const auto & c : cmd) {
    EXPECT_NEAR(c.angle, 0.0, 1e-12);
    EXPECT_NEAR(c.speed, 5.0, 1e-12);
  }
}

TEST(Inverse, SidewaysAndDiagonal)
{
  for (const auto & c : robot().inverse({0.0, 0.5, 0.0}, kZero, 0.005)) {
    EXPECT_NEAR(std::abs(c.angle), M_PI / 2, 1e-12);
    EXPECT_NEAR(std::abs(c.speed), 5.0, 1e-12);
  }
  for (const auto & c : robot().inverse({0.5, 0.5, 0.0}, kZero, 0.005)) {
    EXPECT_NEAR(c.angle, deg(45), 1e-12);
    EXPECT_NEAR(c.speed, 5.0 * std::sqrt(2.0), 1e-12);
  }
}

TEST(Inverse, TurnInPlaceStaysInsideTheSteeringRange)
{
  // Front-left wheel moves at 135 deg: outside +/-90, so it points at -45
  // and spins backwards.
  const auto cmd = robot().inverse({0.0, 0.0, 1.0}, kZero, 0.005);
  EXPECT_NEAR(cmd[0].angle, deg(-45), 1e-12);
  EXPECT_LT(cmd[0].speed, 0.0);
  for (const auto & c : cmd) {
    EXPECT_LE(std::abs(c.angle), M_PI / 2 + 1e-12);
    EXPECT_NEAR(std::abs(c.speed), 0.245 * std::sqrt(2.0) / kRadius, 1e-12);
  }
}

TEST(Inverse, PicksTheOptionClosestToThePreviousAngle)
{
  // Travel at -95 deg: -95 is out of range, so 85 deg with reversed speed.
  const double a = deg(-95);
  const std::vector<double> previous(4, deg(80));
  const auto cmd = robot().inverse({0.5 * std::cos(a), 0.5 * std::sin(a), 0.0}, previous, 0.005);
  EXPECT_NEAR(cmd[0].angle, deg(85), 1e-12);
  EXPECT_LT(cmd[0].speed, 0.0);
  // Travel at -85 deg starting from -80: stays at -85, forward.
  const double b = deg(-85);
  const auto cmd2 = robot().inverse({0.5 * std::cos(b), 0.5 * std::sin(b), 0.0},
      std::vector<double>(4, deg(-80)), 0.005);
  EXPECT_NEAR(cmd2[0].angle, b, 1e-12);
  EXPECT_GT(cmd2[0].speed, 0.0);
}

TEST(Inverse, HysteresisAvoidsFlipsAtTheLimit)
{
  const auto k = SwerveKinematics({0.245, 0.245, -0.245, -0.245},
      {0.245, -0.245, 0.245, -0.245}, kRadius, M_PI / 2, deg(10));
  const std::vector<double> at_limit(4, M_PI / 2);
  // Wanted 95 deg, wheel at +90: stays at +90, speed reduced by cos(5 deg).
  const double a = deg(95);
  const auto stay = k.inverse({0.5 * std::cos(a), 0.5 * std::sin(a), 0.0}, at_limit, 0.005);
  EXPECT_NEAR(stay[0].angle, M_PI / 2, 1e-12);
  EXPECT_NEAR(stay[0].speed, 5.0 * std::cos(deg(5)), 1e-9);
  // Wanted 105 deg: past the hysteresis, flips to -75 with reversed speed.
  const double b = deg(105);
  const auto flip = k.inverse({0.5 * std::cos(b), 0.5 * std::sin(b), 0.0}, at_limit, 0.005);
  EXPECT_NEAR(flip[0].angle, deg(-75), 1e-12);
  EXPECT_LT(flip[0].speed, 0.0);
}

TEST(Inverse, HoldsTheAngleWhenStopped)
{
  const std::vector<double> previous = {0.3, -0.2, 0.1, 0.4};
  const auto cmd = robot().inverse({0.0, 0.0, 0.0}, previous, 0.005);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_DOUBLE_EQ(cmd[i].angle, previous[i]);
    EXPECT_DOUBLE_EQ(cmd[i].speed, 0.0);
  }
}

TEST(Forward, InvertsTheInverseKinematics)
{
  const auto k = robot();
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> v(-1.0, 1.0), w(-2.0, 2.0);
  for (int trial = 0; trial < 200; ++trial) {
    const Twist2D twist{v(rng), v(rng), w(rng)};
    const auto cmd = k.inverse(twist, kZero, 1e-6);
    std::vector<double> angles, speeds;
    for (const auto & c : cmd) {
      angles.push_back(c.angle);
      speeds.push_back(c.speed);
    }
    const Twist2D back = k.forward(angles, speeds);
    EXPECT_NEAR(back.vx, twist.vx, 1e-9);
    EXPECT_NEAR(back.vy, twist.vy, 1e-9);
    EXPECT_NEAR(back.wz, twist.wz, 1e-9);
  }
}

TEST(FastestWheel, IncludesTheRotation)
{
  EXPECT_NEAR(robot().fastest_wheel({0.5, 0.0, 0.0}), 0.5, 1e-12);
  EXPECT_NEAR(robot().fastest_wheel({0.0, 0.0, 1.0}), 0.245 * std::sqrt(2.0), 1e-12);
}

TEST(SpeedScale, BringsTheFastestWheelToTheLimit)
{
  const std::vector<ModuleCommand> cmd = {{0, 10}, {0, -30}, {0, 5}, {0, 0}};
  EXPECT_DOUBLE_EQ(SwerveKinematics::speed_scale(cmd, 25.0), 25.0 / 30.0);
  EXPECT_DOUBLE_EQ(SwerveKinematics::speed_scale(cmd, 40.0), 1.0);
}

TEST(Ramp, LimitsTheAccelerationAsAVector)
{
  // From rest toward (3, 4) m/s at 1 m/s^2 for 0.1 s: 0.1 m/s along (0.6, 0.8).
  const Twist2D out = ramp({}, {3.0, 4.0, 10.0}, 1.0, 2.0, 0.1);
  EXPECT_NEAR(out.vx, 0.06, 1e-12);
  EXPECT_NEAR(out.vy, 0.08, 1e-12);
  EXPECT_NEAR(out.wz, 0.2, 1e-12);
  // Different times for the parts: they still move together.
  const Twist2D both = ramp({}, {1.0, 0.0, 1.0}, 1.0, 3.0, 0.1);
  EXPECT_NEAR(both.vx, 0.1, 1e-12);
  EXPECT_NEAR(both.wz, 0.1, 1e-12);
  // Close to the target: reaches it exactly.
  const Twist2D near = ramp({0.99, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0, 2.0, 0.1);
  EXPECT_DOUBLE_EQ(near.vx, 1.0);
}

TEST(SteeringGate, FullThenLinearThenZero)
{
  EXPECT_DOUBLE_EQ(steering_gate(deg(2), deg(5), deg(30)), 1.0);
  EXPECT_NEAR(steering_gate(deg(17.5), deg(5), deg(30)), 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(steering_gate(deg(45), deg(5), deg(30)), 0.0);
}

// Steering range +/-170 deg (+10 deg hysteresis = the servo's +/-180 deg):
// near the limit the wheel must not "wrap" across it; the swing counted is
// the physical one through zero.
TEST(SwerveKinematics, WideRangeNoWrapAcrossLimit)
{
  const auto k = SwerveKinematics({0.145, 0.145, -0.145, -0.145},
      {0.145, -0.145, 0.145, -0.145}, kRadius, deg(170), deg(10));
  // Wheel at -172 deg (in the hysteresis band). Wanted direction +172 deg
  // (= -188 deg, past the servo). Options: +172 (swing 344 deg) or reverse
  // drive at -8 deg (swing 164 deg). Expect the reverse option.
  const double vx = std::cos(deg(172)), vy = std::sin(deg(172));
  const auto c = k.inverse({vx, vy, 0.0}, {deg(-172), deg(-172), deg(-172), deg(-172)}, 0.0);
  for (const auto & m : c) {
    EXPECT_NEAR(m.angle, deg(-8), 1e-9);
    EXPECT_LT(m.speed, 0.0);
  }
  // Wheel at 160 deg, wanted 175 deg: inside the range, small swing, forward.
  const auto d = k.inverse({std::cos(deg(175)), std::sin(deg(175)), 0.0},
      {deg(160), deg(160), deg(160), deg(160)}, 0.0);
  for (const auto & m : d) {
    EXPECT_NEAR(m.angle, deg(170), 1e-9);   // in the hysteresis band: clamped to the limit
    EXPECT_GT(m.speed, 0.0);
  }
  // Wanted 120 deg from 0: forward at 120 (swing 120) beats reverse at -60?
  // No: -60 is the smaller swing (60 deg), driving backwards.
  const auto e = k.inverse({std::cos(deg(120)), std::sin(deg(120)), 0.0},
      {0.0, 0.0, 0.0, 0.0}, 0.0);
  for (const auto & m : e) {
    EXPECT_NEAR(m.angle, deg(-60), 1e-9);
    EXPECT_LT(m.speed, 0.0);
  }
}
