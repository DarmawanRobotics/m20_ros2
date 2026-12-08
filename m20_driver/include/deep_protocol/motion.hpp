// The driver's velocity and odometry logic, free of ROS and of the link: the clamp, the
// command timeout and the planar dead reckoning.
//
// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#ifndef DEEP_PROTOCOL__MOTION_HPP_
#define DEEP_PROTOCOL__MOTION_HPP_

#include <optional>

namespace deep_protocol
{

struct Velocity
{
  double vx{0.0};  // m/s, +x forward
  double vy{0.0};  // m/s, +y left
  double wz{0.0};  // rad/s, CCW
};

struct VelocityLimits
{
  double max_vx{0.0};
  double max_vy{0.0};
  double max_wz{0.0};
};

// Each axis clamped to +-max; a non-finite value becomes 0.
Velocity clamp(const Velocity & v, const VelocityLimits & limits);

bool is_zero(const Velocity & v);

// The axis command's ratios (-1..1): each axis divided by the robot's speed at full stick
// (`full_scale`, the robot's maximum), clamped to +-1. A full scale <= 0 gives 0 on that axis.
Velocity axis_ratio(const Velocity & v, const VelocityLimits & full_scale);

// What to send at each control tick: the last command while it is younger than `cmd_timeout`,
// then zero for `zero_hold` more seconds, then nothing (the robot is left alone).
class VelocityGate
{
public:
  VelocityGate(double cmd_timeout, double zero_hold);
  void command(const Velocity & v, double now);
  // Forget the last command: the next output is nothing until a new command arrives.
  void reset();
  std::optional<Velocity> output(double now) const;
  // A command younger than `cmd_timeout` that is not zero.
  bool moving(double now) const;

private:
  double cmd_timeout_;
  double zero_hold_;
  bool have_{false};
  Velocity last_;
  double stamp_{0.0};
};

// Planar odometry from body velocities; the heading from an absolute yaw when there is one
// (taken relative to the first yaw seen), else integrated from wz.
class OdomIntegrator
{
public:
  void reset();
  void update(const Velocity & body, double dt, std::optional<double> absolute_yaw);
  double x() const {return x_;}
  double y() const {return y_;}
  double yaw() const {return yaw_;}

private:
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  std::optional<double> yaw_origin_;
};

// Angle wrapped to (-pi, pi].
double wrap_angle(double angle);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__MOTION_HPP_
