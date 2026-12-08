// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "deep_protocol/motion.hpp"

namespace dp = deep_protocol;

TEST(Clamp, EachAxisAndNonFinite)
{
  const dp::VelocityLimits limits{1.67, 0.4, 1.0};
  const auto v = dp::clamp({3.0, -1.0, 0.5}, limits);
  EXPECT_DOUBLE_EQ(v.vx, 1.67);
  EXPECT_DOUBLE_EQ(v.vy, -0.4);
  EXPECT_DOUBLE_EQ(v.wz, 0.5);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto z = dp::clamp({nan, inf, -inf}, limits);
  EXPECT_TRUE(dp::is_zero(z));
}

TEST(Gate, CommandThenZeroThenNothing)
{
  dp::VelocityGate gate(0.5, 1.0);
  EXPECT_FALSE(gate.output(0.0).has_value());  // no command yet: nothing is sent
  gate.command({0.3, 0.0, 0.1}, 10.0);
  ASSERT_TRUE(gate.output(10.4).has_value());
  EXPECT_DOUBLE_EQ(gate.output(10.4)->vx, 0.3);
  EXPECT_TRUE(gate.moving(10.4));
  ASSERT_TRUE(gate.output(10.6).has_value());  // cmd_timeout passed: zero
  EXPECT_TRUE(dp::is_zero(*gate.output(10.6)));
  EXPECT_FALSE(gate.moving(10.6));
  EXPECT_TRUE(gate.output(11.5).has_value());
  EXPECT_FALSE(gate.output(11.6).has_value());  // after the zero hold: the robot is left alone
}

TEST(Gate, ResetForgetsTheCommand)
{
  dp::VelocityGate gate(0.5, 1.0);
  gate.command({0.3, 0.0, 0.0}, 1.0);
  gate.reset();
  EXPECT_FALSE(gate.output(1.1).has_value());
  EXPECT_FALSE(gate.moving(1.1));
}

TEST(Odom, StraightThenTurnIntegrated)
{
  dp::OdomIntegrator odom;
  odom.update({1.0, 0.0, 0.0}, 0.0, std::nullopt);  // first sample: no step
  for (int i = 0; i < 100; ++i) {
    odom.update({1.0, 0.0, 0.0}, 0.01, std::nullopt);
  }
  EXPECT_NEAR(odom.x(), 1.0, 1e-9);
  EXPECT_NEAR(odom.y(), 0.0, 1e-9);
  for (int i = 0; i < 100; ++i) {
    odom.update({0.0, 0.0, M_PI / 2.0}, 0.01, std::nullopt);
  }
  EXPECT_NEAR(odom.yaw(), M_PI / 2.0, 1e-9);
  for (int i = 0; i < 100; ++i) {
    odom.update({0.5, 0.0, 0.0}, 0.01, std::nullopt);  // now along +y
  }
  EXPECT_NEAR(odom.x(), 1.0, 1e-9);
  EXPECT_NEAR(odom.y(), 0.5, 1e-9);
}

TEST(Odom, StrafeLeftIsPlusY)
{
  dp::OdomIntegrator odom;
  for (int i = 0; i < 10; ++i) {
    odom.update({0.0, 0.2, 0.0}, 0.1, std::nullopt);
  }
  EXPECT_NEAR(odom.y(), 0.2, 1e-9);
}

TEST(Odom, AbsoluteYawIsRelativeToTheFirst)
{
  dp::OdomIntegrator odom;
  odom.update({0.0, 0.0, 0.0}, 0.0, 2.0);
  EXPECT_NEAR(odom.yaw(), 0.0, 1e-12);
  odom.update({0.0, 0.0, 0.0}, 0.02, 2.5);
  EXPECT_NEAR(odom.yaw(), 0.5, 1e-12);
  odom.update({0.0, 0.0, 0.0}, 0.02, 2.0 + M_PI + 0.1);  // wraps
  EXPECT_NEAR(odom.yaw(), -M_PI + 0.1, 1e-9);
  odom.reset();
  EXPECT_DOUBLE_EQ(odom.x(), 0.0);
  EXPECT_DOUBLE_EQ(odom.yaw(), 0.0);
}

TEST(Odom, GapIsNoStep)
{
  dp::OdomIntegrator odom;
  odom.update({1.0, 0.0, 0.0}, 5.0, std::nullopt);
  EXPECT_DOUBLE_EQ(odom.x(), 0.0);
}

TEST(Angle, Wrap)
{
  EXPECT_NEAR(dp::wrap_angle(3.0 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(dp::wrap_angle(-3.0 * M_PI / 2.0), M_PI / 2.0, 1e-12);
  EXPECT_NEAR(dp::wrap_angle(0.1), 0.1, 1e-12);
}

TEST(Motion, AxisRatioOfTheFullScale)
{
  const deep_protocol::VelocityLimits full{2.0, 1.0, 0.0};
  const auto r = deep_protocol::axis_ratio({1.0, -3.0, 0.5}, full);
  EXPECT_DOUBLE_EQ(r.vx, 0.5);
  EXPECT_DOUBLE_EQ(r.vy, -1.0);  // clamped to the full stick
  EXPECT_DOUBLE_EQ(r.wz, 0.0);   // no full scale: nothing on that axis
  const auto nan = deep_protocol::axis_ratio({std::nan(""), 0.0, 0.0}, full);
  EXPECT_DOUBLE_EQ(nan.vx, 0.0);
}
