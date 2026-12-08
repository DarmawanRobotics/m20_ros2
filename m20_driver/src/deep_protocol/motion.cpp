// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#include "deep_protocol/motion.hpp"

#include <algorithm>
#include <cmath>

namespace deep_protocol
{

namespace
{

double clamp_axis(double value, double limit)
{
  if (!std::isfinite(value)) {
    return 0.0;
  }
  const double bound = std::max(0.0, limit);
  return std::clamp(value, -bound, bound);
}

}  // namespace

Velocity clamp(const Velocity & v, const VelocityLimits & limits)
{
  return {clamp_axis(v.vx, limits.max_vx), clamp_axis(v.vy, limits.max_vy),
    clamp_axis(v.wz, limits.max_wz)};
}

bool is_zero(const Velocity & v)
{
  return v.vx == 0.0 && v.vy == 0.0 && v.wz == 0.0;
}

Velocity axis_ratio(const Velocity & v, const VelocityLimits & full_scale)
{
  const auto ratio = [](double value, double scale) {
      if (!std::isfinite(value) || !(scale > 0.0)) {
        return 0.0;
      }
      return std::clamp(value / scale, -1.0, 1.0);
    };
  return {ratio(v.vx, full_scale.max_vx), ratio(v.vy, full_scale.max_vy),
    ratio(v.wz, full_scale.max_wz)};
}

VelocityGate::VelocityGate(double cmd_timeout, double zero_hold)
: cmd_timeout_(cmd_timeout), zero_hold_(zero_hold)
{
}

void VelocityGate::command(const Velocity & v, double now)
{
  have_ = true;
  last_ = v;
  stamp_ = now;
}

void VelocityGate::reset()
{
  have_ = false;
  last_ = Velocity{};
}

std::optional<Velocity> VelocityGate::output(double now) const
{
  if (!have_) {
    return std::nullopt;
  }
  const double age = now - stamp_;
  if (age <= cmd_timeout_) {
    return last_;
  }
  if (age <= cmd_timeout_ + zero_hold_) {
    return Velocity{};
  }
  return std::nullopt;
}

bool VelocityGate::moving(double now) const
{
  return have_ && now - stamp_ <= cmd_timeout_ && !is_zero(last_);
}

double wrap_angle(double angle)
{
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle <= 0.0) {
    angle += 2.0 * M_PI;
  }
  return angle - M_PI;
}

void OdomIntegrator::reset()
{
  x_ = y_ = yaw_ = 0.0;
  yaw_origin_.reset();
}

void OdomIntegrator::update(const Velocity & body, double dt, std::optional<double> absolute_yaw)
{
  if (!(dt > 0.0) || dt > 1.0) {
    dt = 0.0;  // the first sample, or a gap: no step
  }
  double next_yaw = yaw_ + body.wz * dt;
  if (absolute_yaw && std::isfinite(*absolute_yaw)) {
    if (!yaw_origin_) {
      yaw_origin_ = *absolute_yaw - yaw_;
    }
    next_yaw = *absolute_yaw - *yaw_origin_;
  }
  next_yaw = wrap_angle(next_yaw);
  const double mid = yaw_ + wrap_angle(next_yaw - yaw_) / 2.0;  // midpoint heading
  x_ += (body.vx * std::cos(mid) - body.vy * std::sin(mid)) * dt;
  y_ += (body.vx * std::sin(mid) + body.vy * std::cos(mid)) * dt;
  yaw_ = next_yaw;
}

}  // namespace deep_protocol
