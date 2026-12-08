// The ROS 2 driver node: the Dharma robot driver contract v1 over the DEEP Robotics protocol.
//
// From s10_ros2 / m20s_ros2 (deep_protocol and the node), adapted for the Lynx M20 and ROS 2
// Foxy: the model table picks the protocol dialect, the transport and the velocity path.
//   velocity_via topic     cmd_vel -> the robot's /NAV_CMD (drdds/msg/NavCmd, m/s and rad/s, 10 Hz),
//                          Navigation usage mode; the M20 default
//   velocity_via axis      cmd_vel -> the axis command (normalized by axis_full_scale_*),
//                          Regular usage mode
//   velocity_via protocol  cmd_vel -> the real-unit velocity request (S10, M20 S only)
#include <signal.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"  // Foxy: .h only

#ifdef DEEP_WITH_DRDDS
#include "drdds/msg/nav_cmd.hpp"
#endif

#include "deep_protocol/client.hpp"
#include "deep_protocol/messages.hpp"
#include "deep_protocol/model.hpp"
#include "deep_protocol/motion.hpp"
#include "deep_protocol/state.hpp"

#ifndef DEEP_DEFAULT_MODEL
#error "DEEP_DEFAULT_MODEL must name the default model (s10, m20s, m20)"
#endif

namespace dp = deep_protocol;
using std::placeholders::_1;
using std::placeholders::_2;
using Trigger = std_srvs::srv::Trigger;

namespace
{

constexpr double kMotionStale = 0.5;   // s: no motion report this long, no odometry
constexpr double kImuStale = 0.5;      // s: an older /IMU sample gives no heading
constexpr double kStoppedSpeed = 0.05;  // m/s, rad/s: "stopped" for a gait switch
constexpr double kRlControlWait = 4.0;  // s in "stand" before stand_up asks for RL control

// SIGINT / SIGTERM: set here, handled by main (Foxy has no pre-shutdown callback).
std::atomic<bool> g_stop{false};

void on_signal(int)
{
  g_stop = true;
}

double steady_now()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string join(const std::vector<std::string> & items)
{
  std::string out;
  for (const auto & item : items) {
    out += (out.empty() ? "" : ", ") + item;
  }
  return out;
}

// Yaw of a quaternion; nullopt when it is not a unit quaternion (no orientation given).
std::optional<double> yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.1) {
    return std::nullopt;
  }
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

geometry_msgs::msg::Quaternion quaternion_rpy(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  geometry_msgs::msg::Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

double finite_mean(const std::vector<double> & values)
{
  double sum = 0.0;
  int count = 0;
  for (double v : values) {
    if (std::isfinite(v)) {
      sum += v;
      ++count;
    }
  }
  return count > 0 ? sum / count : dp::kUnknown;
}

}  // namespace

class DeepDriverNode : public rclcpp::Node
{
public:
  DeepDriverNode()
  : Node(std::string(DEEP_DEFAULT_MODEL) + "_driver"),
    gate_(0.5, 1.0)
  {
    read_parameters();

    const auto qos = rclcpp::QoS(10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", qos);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu", rclcpp::QoS(50));
    battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>("battery", qos);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", qos);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", qos);
    charge_pub_ = create_publisher<std_msgs::msg::String>(
      "charge_state", rclcpp::QoS(1).reliable().transient_local());
    if (publish_tf_) {
      tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }
#ifdef DEEP_WITH_DRDDS
    if (via_ == Via::kTopic) {
      nav_cmd_pub_ = create_publisher<drdds::msg::NavCmd>(nav_cmd_topic_, qos);
    }
#endif

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", qos, std::bind(&DeepDriverNode::on_cmd_vel, this, _1));
    if (imu_source_ == "topic") {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_input_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DeepDriverNode::on_imu, this, _1));
    }

    services_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    // Foxy: create_service takes an rmw QoS profile, not rclcpp::QoS.
    add_service("stand_up", &DeepDriverNode::on_stand_up);
    add_service("sit_down", &DeepDriverNode::on_sit_down);
    add_service("emergency_stop", &DeepDriverNode::on_emergency_stop);
    add_service("control_right", &DeepDriverNode::on_control_right);
    add_service("dock", &DeepDriverNode::on_dock);
    add_service("undock", &DeepDriverNode::on_undock);
    add_service("flat_gait", &DeepDriverNode::on_flat_gait);
    add_service("stairs_gait", &DeepDriverNode::on_stairs_gait);

    const double control_rate = via_ == Via::kTopic ? 10.0 : control_frequency_;
    control_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / control_rate),
      std::bind(&DeepDriverNode::on_control_tick, this));
    odom_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / odom_rate_),
      std::bind(&DeepDriverNode::on_odom_tick, this));
    slow_timer_ = create_wall_timer(
      std::chrono::seconds(1), std::bind(&DeepDriverNode::on_slow_tick, this));

    dp::Client::Callbacks callbacks;
    callbacks.on_report = [this](dp::Report report, const dp::RobotState & state) {
        on_report(report, state);
      };
    callbacks.on_link = [this](bool up, const std::string & why) {on_link(up, why);};
    client_ = std::make_unique<dp::Client>(client_config_, callbacks);
    client_->start();

    RCLCPP_INFO(
      get_logger(), "%s: %s %s:%d, cmd_vel -> %s, limits %.2f m/s, %.2f m/s, %.2f rad/s",
      model_->name.c_str(), dp::transport_name(client_config_.transport.kind).c_str(),
      client_config_.transport.host.c_str(), client_config_.transport.port,
      via_text().c_str(), limits_.max_vx, limits_.max_vy, limits_.max_wz);
  }

  ~DeepDriverNode() override
  {
    shutdown_robot();
  }

  // Zero, then close the connection; safe to call twice.
  void shutdown_robot()
  {
    if (shut_down_.exchange(true)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      gate_.reset();
    }
    if (client_ && client_->linked()) {
      send_velocity(dp::Velocity{});
      RCLCPP_INFO(get_logger(), "shutdown: zero velocity sent");
    }
    if (client_) {
      client_->stop();
    }
  }

private:
  using ServiceHandler = void (DeepDriverNode::*)(
    const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response>);

  enum class Via { kProtocol, kTopic, kAxis };

  void add_service(const std::string & name, ServiceHandler handler)
  {
    services_.push_back(
      create_service<Trigger>(
        name, std::bind(handler, this, _1, _2), rmw_qos_profile_services_default,
        services_group_));
  }

  std::string via_text() const
  {
    switch (via_) {
      case Via::kTopic: return nav_cmd_topic_;
      case Via::kAxis: return "axis command";
      default: return "protocol velocity command";
    }
  }

  // The usage mode the velocity path needs: Navigation (topic, protocol) or Regular (axis).
  int control_mode() const
  {
    return via_ == Via::kAxis ? dp::usage_mode::kRegular : dp::usage_mode::kNavigation;
  }

  int flat_gait() const
  {
    return via_ == Via::kAxis ? dp::gait::kBasic : dp::gait::kFlatNavigation;
  }

  int stairs_gait() const
  {
    return via_ == Via::kAxis ? dp::gait::kStairRegular : dp::gait::kStairNavigation;
  }

  void read_parameters()
  {
    const auto model_key = declare_parameter<std::string>("model", DEEP_DEFAULT_MODEL);
    model_ = dp::find_model(model_key);
    if (model_ == nullptr) {
      throw std::invalid_argument(
              "model '" + model_key + "' unknown; known: " + join(dp::model_keys()));
    }

    client_config_.dialect = model_->dialect;
    auto & transport = client_config_.transport;
    transport.host = declare_parameter<std::string>("robot_ip", model_->default_host);
    const auto kind = declare_parameter<std::string>("transport", model_->default_transport);
    if (!dp::parse_transport(kind, transport.kind)) {
      throw std::invalid_argument("transport must be tcp, udp or tls, not '" + kind + "'");
    }
    const int model_port = dp::default_port(*model_, kind);
    transport.port = static_cast<int>(declare_parameter<int64_t>("port", 0));
    if (transport.port <= 0) {
      transport.port = model_port;
    }
    if (transport.port <= 0) {
      throw std::invalid_argument(
              "the " + model_->name + " has no documented " + kind + " port: set port");
    }
    transport.tls_verify = declare_parameter<bool>("tls_verify", false);
    transport.tls_ca_file = declare_parameter<std::string>("tls_ca_file", "");
    transport.connect_timeout = declare_parameter<double>("connect_timeout", 2.0);
    if (transport.kind == dp::TransportKind::kTls && !transport.tls_verify) {
      RCLCPP_WARN(
        get_logger(), "tls_verify is false: the robot's TLS certificate is not checked "
        "(it is self-signed); set tls_verify and tls_ca_file to check it");
    }

    double heartbeat_rate = declare_parameter<double>("heartbeat_rate", 2.0);
    if (!(heartbeat_rate >= 1.0)) {
      RCLCPP_WARN(get_logger(), "heartbeat_rate %.2f below 1 Hz: using 1 Hz", heartbeat_rate);
      heartbeat_rate = 1.0;
    }
    client_config_.heartbeat_period = 1.0 / heartbeat_rate;
    client_config_.link_timeout = declare_parameter<double>("link_timeout", 1.0);
    client_config_.reconnect_period = declare_parameter<double>("reconnect_period", 1.0);
    request_timeout_ = declare_parameter<double>("request_timeout", 3.0);
    stand_timeout_ = declare_parameter<double>("stand_timeout", 15.0);

    const double cmd_timeout = declare_parameter<double>("cmd_timeout", 0.5);
    const double zero_hold = declare_parameter<double>("zero_hold", 1.0);
    gate_ = dp::VelocityGate(cmd_timeout, zero_hold);
    control_frequency_ = std::max(1.0, declare_parameter<double>("control_frequency", 20.0));

    const auto via = declare_parameter<std::string>(
      "velocity_via", model_->default_velocity_via);
    if (via == "protocol") {
      via_ = Via::kProtocol;
    } else if (via == "topic") {
      via_ = Via::kTopic;
    } else if (via == "axis") {
      via_ = Via::kAxis;
    } else {
      throw std::invalid_argument(
              "velocity_via must be topic, axis or protocol, not '" + via + "'");
    }
    nav_cmd_topic_ = declare_parameter<std::string>("nav_cmd_topic", "/NAV_CMD");
    if (via_ == Via::kProtocol && !dp::protocol(model_->dialect).velocity.valid()) {
      throw std::invalid_argument(
              "velocity_via protocol: the " + model_->name + "'s protocol has no real-unit "
              "velocity request; use topic (/NAV_CMD) or axis");
    }
#ifndef DEEP_WITH_DRDDS
    if (via_ == Via::kTopic) {
      throw std::invalid_argument(
              "velocity_via topic needs the driver built with drdds (-DWITH_DRDDS=ON)");
    }
#endif
    axis_full_scale_.max_vx = declare_parameter<double>("axis_full_scale_vx", 0.0);
    axis_full_scale_.max_vy = declare_parameter<double>("axis_full_scale_vy", 0.0);
    axis_full_scale_.max_wz = declare_parameter<double>("axis_full_scale_wz", 0.0);
    if (via_ == Via::kAxis &&
      !(axis_full_scale_.max_vx > 0.0 && axis_full_scale_.max_vy > 0.0 &&
      axis_full_scale_.max_wz > 0.0))
    {
      throw std::invalid_argument(
              "velocity_via axis needs axis_full_scale_vx, _vy and _wz: the robot's speed at "
              "full stick, measured (the guide gives none)");
    }

    limits_.max_vx = declare_parameter<double>("max_vx", model_->max_vx);
    limits_.max_vy = declare_parameter<double>("max_vy", model_->max_vy);
    limits_.max_wz = declare_parameter<double>("max_wz", model_->max_wz);

    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", false);
    odom_rate_ = std::max(1.0, declare_parameter<double>("odom_rate", 50.0));
    odom_yaw_source_ = declare_parameter<std::string>("odom_yaw_source", "imu");
    if (odom_yaw_source_ != "imu" && odom_yaw_source_ != "integrate") {
      throw std::invalid_argument("odom_yaw_source must be imu or integrate");
    }

    imu_source_ = declare_parameter<std::string>("imu_source", "topic");
    if (imu_source_ != "topic" && imu_source_ != "protocol" && imu_source_ != "none") {
      throw std::invalid_argument("imu_source must be topic, protocol or none");
    }
    imu_input_topic_ = declare_parameter<std::string>("imu_input_topic", "/IMU");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names", model_->joint_names);
  }

  // ---- link and reports (I/O thread) ----

  void on_link(bool up, const std::string & why)
  {
    {
      std::lock_guard<std::mutex> lock(reason_mutex_);
      link_reason_ = up ? "" : why;
    }
    if (up) {
      RCLCPP_INFO(get_logger(), "robot link up: %s", why.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      gate_.reset();  // link lost: zero; nothing stale is sent after a reconnect
    }
    if (ever_linked_) {
      RCLCPP_ERROR(get_logger(), "robot link lost: %s; reconnecting", why.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "waiting for the robot: %s", why.c_str());
    }
  }

  std::string link_reason() const
  {
    std::lock_guard<std::mutex> lock(reason_mutex_);
    return link_reason_;
  }

  void on_report(dp::Report report, const dp::RobotState & state)
  {
    ever_linked_ = true;
    if (report == dp::Report::kMotion) {
      {
        std::lock_guard<std::mutex> lock(motion_mutex_);
        motion_ = dp::Velocity{state.linear_x, state.linear_y, state.angular_z};
        motion_yaw_ = state.yaw;
        motion_stamp_ = steady_now();
      }
      publish_joints(state);
      if (imu_source_ == "protocol") {
        publish_protocol_imu(state);
      }
    } else if (report == dp::Report::kBasic) {
      const auto charge = dp::charge_state_text(state.charge);
      if (!charge.empty() && charge != last_charge_state_) {
        last_charge_state_ = charge;
        std_msgs::msg::String msg;
        msg.data = charge;
        charge_pub_->publish(msg);
      }
      if (!model_checked_ && !state.model.empty()) {
        model_checked_ = true;
        if (!dp::model_matches(*model_, state.model)) {
          RCLCPP_WARN(
            get_logger(), "the robot reports model '%s'; this driver is set for %s",
            state.model.c_str(), model_->name.c_str());
        }
      }
    }
  }

  void publish_joints(const dp::RobotState & state)
  {
    if (state.joints.empty()) {
      return;
    }
    if (state.joints.size() != joint_names_.size()) {
      RCLCPP_WARN_ONCE(
        get_logger(), "the robot reports %zu joint angles, joint_names has %zu: no joint_states",
        state.joints.size(), joint_names_.size());
      return;
    }
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.name = joint_names_;
    msg.position = state.joints;
    if (model_->wheel_speed_in_joints) {
      // The M20 reports the wheels as speed (rad/s): velocity, and the angle integrated.
      const double t = steady_now();
      const double dt = last_joints_ > 0.0 && t - last_joints_ < 1.0 ? t - last_joints_ : 0.0;
      last_joints_ = t;
      wheel_angles_.resize(state.joints.size(), 0.0);
      msg.velocity.assign(state.joints.size(), std::nan(""));
      for (std::size_t i = 0; i < state.joints.size(); ++i) {
        if (dp::is_wheel_joint(i)) {
          const double speed = std::isfinite(state.joints[i]) ? state.joints[i] : 0.0;
          wheel_angles_[i] = dp::wrap_angle(wheel_angles_[i] + speed * dt);
          msg.position[i] = wheel_angles_[i];
          msg.velocity[i] = state.joints[i];
        }
      }
    }
    joint_pub_->publish(msg);
  }

  void publish_protocol_imu(const dp::RobotState & state)
  {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = now();
    msg.header.frame_id = imu_frame_;
    msg.orientation = quaternion_rpy(state.roll, state.pitch, state.yaw);
    msg.angular_velocity.x = state.omega[0];
    msg.angular_velocity.y = state.omega[1];
    msg.angular_velocity.z = state.omega[2];
    msg.linear_acceleration.x = state.acceleration[0];
    msg.linear_acceleration.y = state.acceleration[1];
    msg.linear_acceleration.z = state.acceleration[2];
    for (int i : {0, 4, 8}) {
      msg.orientation_covariance[i] = 0.01;
      msg.angular_velocity_covariance[i] = 0.001;
      msg.linear_acceleration_covariance[i] = 0.01;
    }
    if (!state.have_acceleration) {
      msg.linear_acceleration_covariance[0] = -1.0;  // not reported (M20)
    }
    imu_pub_->publish(msg);
  }

  // ---- ROS inputs ----

  // The link is up, the robot is in the usage mode of the velocity path, and its forward
  // direction is the default (M20 "Direction" Back would turn +x around).
  bool control_held(const dp::RobotState & state) const
  {
    return client_->linked() && state.usage_mode == control_mode() && state.direction == 0;
  }

  std::string control_hint(const dp::RobotState & state) const
  {
    if (state.direction != 0) {
      return "the robot's forward direction is set to Back (remote / app): set it to Front";
    }
    return "usage mode " + dp::usage_mode_text(state.usage_mode) + ", needs " +
           dp::usage_mode_text(control_mode()) + " (stand_up or control_right)";
  }

  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!control_held(client_->state())) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "cmd_vel ignored: control not held (no link, or %s)",
        control_hint(client_->state()).c_str());
      return;
    }
    const auto v = dp::clamp({msg->linear.x, msg->linear.y, msg->angular.z}, limits_);
    std::lock_guard<std::mutex> lock(gate_mutex_);
    gate_.command(v, steady_now());
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    sensor_msgs::msg::Imu out = *msg;
    out.header.frame_id = imu_frame_;
    if (out.header.stamp.sec == 0 && out.header.stamp.nanosec == 0) {
      out.header.stamp = now();
    }
    imu_pub_->publish(out);
    const auto yaw = msg->orientation_covariance[0] < 0.0 ? std::nullopt :
      yaw_of(msg->orientation);
    std::lock_guard<std::mutex> lock(motion_mutex_);
    imu_yaw_ = yaw;
    imu_stamp_ = steady_now();
  }

  // ---- timers ----

  void send_velocity(const dp::Velocity & v)
  {
#ifdef DEEP_WITH_DRDDS
    if (via_ == Via::kTopic) {
      drdds::msg::NavCmd msg;
      const auto stamp = now();
      msg.header.frame_id = 0;
      msg.header.timestamp.sec = static_cast<int32_t>(stamp.nanoseconds() / 1000000000LL);
      msg.header.timestamp.nsec = static_cast<uint32_t>(stamp.nanoseconds() % 1000000000LL);
      msg.data.x_vel = static_cast<float>(v.vx);
      msg.data.y_vel = static_cast<float>(v.vy);
      msg.data.yaw_vel = static_cast<float>(v.wz);
      nav_cmd_pub_->publish(msg);
      return;
    }
#endif
    const auto & p = client_->protocol();
    if (via_ == Via::kAxis) {
      const auto r = dp::axis_ratio(v, axis_full_scale_);
      client_->send(dp::axis(p, r.vx, r.vy, r.wz));
      return;
    }
    client_->send(dp::velocity(p, v.vx, v.vy, v.wz));
  }

  void on_control_tick()
  {
    const auto state = client_->state();
    std::optional<dp::Velocity> out;
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      if (!control_held(state)) {
        gate_.reset();  // no link or no control: nothing is sent, a stale command is dropped
        return;
      }
      out = gate_.output(steady_now());
    }
    if (out) {
      send_velocity(*out);
    }
  }

  void on_odom_tick()
  {
    dp::Velocity v;
    std::optional<double> yaw;
    const double t = steady_now();
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      if (t - motion_stamp_ > kMotionStale) {
        last_odom_ = 0.0;  // no motion reports: no odometry, no step over the gap
        return;
      }
      v = motion_;
      if (odom_yaw_source_ == "imu") {
        if (imu_source_ == "topic" && imu_yaw_ && t - imu_stamp_ <= kImuStale) {
          yaw = imu_yaw_;
        } else if (imu_source_ == "protocol") {
          yaw = motion_yaw_;
        }
      }
    }
    const double dt = last_odom_ > 0.0 ? t - last_odom_ : 0.0;
    last_odom_ = t;
    odom_.update(v, dt, yaw);

    nav_msgs::msg::Odometry msg;
    msg.header.stamp = now();
    msg.header.frame_id = odom_frame_;
    msg.child_frame_id = base_frame_;
    msg.pose.pose.position.x = odom_.x();
    msg.pose.pose.position.y = odom_.y();
    msg.pose.pose.orientation = quaternion_rpy(0.0, 0.0, odom_.yaw());
    msg.twist.twist.linear.x = v.vx;
    msg.twist.twist.linear.y = v.vy;
    msg.twist.twist.angular.z = v.wz;
    // Dead reckoning on a planar robot: x, y, yaw observed; z, roll, pitch not.
    const double unobserved = 1e3;
    msg.pose.covariance = {0.05, 0, 0, 0, 0, 0, 0, 0.05, 0, 0, 0, 0, 0, 0, unobserved, 0, 0, 0,
      0, 0, 0, unobserved, 0, 0, 0, 0, 0, 0, unobserved, 0, 0, 0, 0, 0, 0, 0.03};
    msg.twist.covariance = {0.01, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, unobserved, 0, 0, 0,
      0, 0, 0, unobserved, 0, 0, 0, 0, 0, 0, unobserved, 0, 0, 0, 0, 0, 0, 0.01};
    odom_pub_->publish(msg);

    if (tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = msg.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = odom_.x();
      tf.transform.translation.y = odom_.y();
      tf.transform.rotation = msg.pose.pose.orientation;
      tf_->sendTransform(tf);
    }
  }

  void on_slow_tick()
  {
    const auto state = client_->state();
    publish_battery(state);
    publish_diagnostics(state);
  }

  void publish_battery(const dp::RobotState & state)
  {
    sensor_msgs::msg::BatteryState msg;
    msg.header.stamp = now();
    msg.voltage = static_cast<float>(dp::kUnknown);
    msg.current = static_cast<float>(dp::kUnknown);
    msg.charge = static_cast<float>(dp::kUnknown);
    msg.capacity = static_cast<float>(dp::kUnknown);
    msg.design_capacity = static_cast<float>(dp::kUnknown);
    msg.percentage = static_cast<float>(dp::kUnknown);
    msg.temperature = static_cast<float>(dp::kUnknown);
    msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
    msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
    msg.power_supply_technology =
      sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
    msg.present = false;
    if (client_->linked() && state.have_device && !state.batteries.empty()) {
      std::vector<double> volts, levels, temps;
      bool charging = false;
      std::string serials;
      for (const auto & b : state.batteries) {
        volts.push_back(b.voltage);
        levels.push_back(b.level);
        temps.push_back(b.temperature);
        charging = charging || b.charging;
        serials += (serials.empty() || b.serial.empty() ? "" : ",") + b.serial;
      }
      const double level = finite_mean(levels);
      msg.voltage = static_cast<float>(finite_mean(volts));
      msg.percentage = static_cast<float>(
        std::isfinite(level) ? std::clamp(level / 100.0, 0.0, 1.0) : dp::kUnknown);
      msg.temperature = static_cast<float>(finite_mean(temps));
      charging = charging || dp::charge_state_text(state.charge) == "charging";
      msg.power_supply_status = charging ?
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING :
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
      msg.present = true;
      msg.serial_number = serials;
    }
    battery_pub_->publish(msg);
  }

  void publish_diagnostics(const dp::RobotState & state)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    const bool linked = client_->linked();
    const bool control = control_held(state);
    std::string faults = linked ? dp::faults_text(state.faults) : "";
    if (linked && state.hard_estop == 1) {
      faults = "hardware emergency stop pressed" + std::string(faults.empty() ? "" : ", ") +
        faults;
    }

    DiagnosticStatus status;
    const std::string ns = get_namespace();
    status.name = (ns == "/" ? "" : ns.substr(1) + "/") + "driver";
    status.hardware_id = model_->name;
    if (!linked) {
      status.level = DiagnosticStatus::ERROR;
      const auto reason = link_reason();
      status.message = "no link to the robot" + (reason.empty() ? "" : ": " + reason);
    } else if (!faults.empty()) {
      status.level = DiagnosticStatus::ERROR;
      status.message = "fault: " + faults;
    } else if (!control) {
      status.level = DiagnosticStatus::WARN;
      status.message = "control not held: " + control_hint(state);
    } else {
      status.level = DiagnosticStatus::OK;
      status.message = "ok";
    }
    const auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(kv);
      };
    std::string mode;
    if (linked && state.have_basic) {
      mode = dp::usage_mode_text(state.usage_mode) + ", " +
        dp::motion_state_text(state.motion_state, model_) + ", " + dp::gait_text(state.gait);
      if (state.sleep != 0) {
        mode += ", sleeping";
      }
    }
    add("connected", linked ? "true" : "false");
    add("control", control ? "held" : "not held");
    add("mode", mode);
    add("faults", faults);
    add(
      "model", state.model.empty() ? model_->name :
      model_->name + " (" + state.model + (state.version.empty() ? "" : " " + state.version) +
      ")");
    add("firmware", "not reported by the protocol");
    add(
      "transport", linked ? client_->stream_description() + " " +
      client_config_.transport.host + ":" + std::to_string(client_config_.transport.port) : "");
    add("velocity_via", via_text());
    add("direction", state.direction == 0 ? "front" : "back");
    add("charge", dp::charge_state_text(state.charge));
    add("messages_received", std::to_string(client_->messages_received()));

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    array.status.push_back(status);
    diag_pub_->publish(array);
  }

  // ---- services ----

  using StateCheck = std::function<bool (const dp::RobotState &)>;

  bool require_link(Trigger::Response & res)
  {
    if (client_->linked()) {
      return true;
    }
    res.success = false;
    res.message = "no link to the robot";
    return false;
  }

  // Waits until `done` holds for the reported state; false after `timeout` or without link.
  bool wait_state(const StateCheck & done, double timeout)
  {
    const double deadline = steady_now() + timeout;
    while (client_->linked()) {
      if (done(client_->state())) {
        return true;
      }
      if (steady_now() > deadline) {
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
  }

  // One request. kV1: the robot's call status response decides. The M20 answers nothing: the
  // request is sent, and `done` (when given) must hold in the status reports within
  // request_timeout.
  bool step(
    Trigger::Response & res, const std::string & what, const dp::Request & request,
    const StateCheck & done = nullptr)
  {
    const auto r = client_->call(request, request_timeout_);
    bool ok = r.ok;
    std::string why = r.message;
    if (ok && !client_->protocol().command_responses && done) {
      ok = wait_state(done, request_timeout_);
      why = "not confirmed by the robot's status report in " +
        std::to_string(static_cast<int>(request_timeout_)) + " s";
    }
    if (!ok) {
      res.success = false;
      res.message = what + " failed: " + why;
      RCLCPP_WARN(get_logger(), "%s", res.message.c_str());
    }
    return ok;
  }

  bool set_mode(Trigger::Response & res, int mode)
  {
    if (client_->state().usage_mode == mode) {
      return true;
    }
    return step(
      res, "usage mode " + dp::usage_mode_text(mode), dp::set_usage_mode(client_->protocol(), mode),
      [mode](const dp::RobotState & st) {return st.usage_mode == mode;});
  }

  bool set_gait(Trigger::Response & res, int gait_code)
  {
    return step(
      res, dp::gait_text(gait_code) + " gait", dp::set_gait(client_->protocol(), gait_code),
      [gait_code](const dp::RobotState & st) {return st.gait == gait_code;});
  }

  bool in(const std::vector<int> & states, int state) const
  {
    return std::find(states.begin(), states.end(), state) != states.end();
  }

  void stop_motion()
  {
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      gate_.reset();
    }
    if (client_->linked()) {
      send_velocity(dp::Velocity{});
    }
  }

  void on_stand_up(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    std::unique_lock<std::mutex> busy(sequence_mutex_, std::try_to_lock);
    if (!busy.owns_lock()) {
      res->success = false;
      res->message = "busy: another stand, sit or gait call runs";
      return;
    }
    if (!require_link(*res) || !set_mode(*res, control_mode()) ||
      !step(*res, "stand", dp::set_motion_state(client_->protocol(), model_->stand)))
    {
      return;
    }
    const auto & standing = model_->standing_states;
    if (!wait_state(
        [&](const dp::RobotState & st) {return in(standing, st.motion_state);},
        stand_timeout_))
    {
      res->success = false;
      res->message = "not standing after " + std::to_string(static_cast<int>(stand_timeout_)) +
        " s: motion state " + dp::motion_state_text(client_->state().motion_state, model_);
      return;
    }
    if (model_->send_rl_control && client_->state().motion_state != model_->rl_control) {
      // The M20 guide: after "Stand", switch to "RL Control" as soon as possible.
      const int rl = model_->rl_control;
      if (!wait_state(
          [rl](const dp::RobotState & st) {return st.motion_state == rl;},
          kRlControlWait) &&
        !step(
          *res, "RL control", dp::set_motion_state(client_->protocol(), rl),
          [rl](const dp::RobotState & st) {return st.motion_state == rl;}))
      {
        return;
      }
    }
    if (!set_gait(*res, flat_gait())) {
      return;
    }
    res->success = true;
    res->message = "standing (" +
      dp::motion_state_text(client_->state().motion_state, model_) + "), " +
      dp::usage_mode_text(control_mode()) + " mode, " + dp::gait_text(flat_gait()) + " gait";
  }

  void on_sit_down(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    std::unique_lock<std::mutex> busy(sequence_mutex_, std::try_to_lock);
    if (!busy.owns_lock()) {
      res->success = false;
      res->message = "busy: another stand, sit or gait call runs";
      return;
    }
    if (!require_link(*res)) {
      return;
    }
    stop_motion();
    const auto & sitting = model_->sitting_states;
    if (step(
        *res, "sit", dp::set_motion_state(client_->protocol(), model_->sit),
        [&](const dp::RobotState & st) {return in(sitting, st.motion_state);}))
    {
      res->success = true;
      res->message = "sitting down";
    }
  }

  void on_emergency_stop(
    const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    // Always accepted: no control or sequence needed. Without a link only the hardware
    // emergency stop can stop the robot.
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      gate_.reset();
    }
    if (!client_->linked()) {
      res->success = false;
      res->message = "no link to the robot: use the hardware emergency stop";
      RCLCPP_ERROR(get_logger(), "emergency_stop: %s", res->message.c_str());
      return;
    }
    send_velocity(dp::Velocity{});
    const int estop = model_->soft_estop;
    const auto r = client_->call(
      dp::set_motion_state(client_->protocol(), estop), request_timeout_);
    res->success = r.ok;
    res->message = r.ok ? "soft emergency stop sent (MotionParam " + std::to_string(estop) +
      ", " + dp::motion_state_text(estop, model_) + ")" :
      "soft emergency stop failed: " + r.message;
    if (r.ok && !client_->protocol().command_responses) {
      const bool seen = wait_state(
        [estop](const dp::RobotState & st) {return st.motion_state == estop;}, 1.0);
      res->message += seen ? ", reported by the robot" : ", not yet reported by the robot";
    }
    RCLCPP_WARN(get_logger(), "emergency_stop: %s", res->message.c_str());
  }

  void on_control_right(
    const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    if (!require_link(*res)) {
      return;
    }
    if (set_mode(*res, control_mode())) {
      const auto state = client_->state();
      res->success = state.direction == 0;
      res->message = std::string("no arbitration (the protocol has no control right); usage ") +
        "mode " + dp::usage_mode_text(control_mode()) +
        (state.direction == 0 ? "" : "; " + control_hint(state));
    }
  }

  void on_dock(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    if (!require_link(*res)) {
      return;
    }
    stop_motion();
    if (step(
        *res, "start autonomous charging",
        dp::autonomous_charge(client_->protocol(), dp::charge::kStart),
        [](const dp::RobotState & st) {return st.charge != 0;}))
    {
      res->success = true;
      res->message = "autonomous charging started: see charge_state";
    }
  }

  void on_undock(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    if (!require_link(*res)) {
      return;
    }
    if (step(
        *res, "stop autonomous charging",
        dp::autonomous_charge(client_->protocol(), dp::charge::kStop)))
    {
      res->success = true;
      res->message = "autonomous charging stopped: see charge_state";
    }
  }

  void switch_gait(Trigger::Response & res, int gait_code)
  {
    std::unique_lock<std::mutex> busy(sequence_mutex_, std::try_to_lock);
    if (!busy.owns_lock()) {
      res.success = false;
      res.message = "busy: another stand, sit or gait call runs";
      return;
    }
    if (!require_link(res)) {
      return;
    }
    const auto state = client_->state();
    if (!control_held(state)) {
      res.success = false;
      res.message = "control not held: " + control_hint(state);
      return;
    }
    bool moving = false;
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      moving = gate_.moving(steady_now());
    }
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      moving = moving || std::abs(motion_.vx) > kStoppedSpeed ||
        std::abs(motion_.vy) > kStoppedSpeed || std::abs(motion_.wz) > kStoppedSpeed;
    }
    if (moving) {
      res.success = false;
      res.message = "the robot moves: gaits switch only when it has stopped";
      return;
    }
    if (set_gait(res, gait_code)) {
      res.success = true;
      res.message = dp::gait_text(gait_code) + " gait";
    }
  }

  void on_flat_gait(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    switch_gait(*res, flat_gait());
  }

  void on_stairs_gait(
    const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    switch_gait(*res, stairs_gait());
  }

  // Parameters.
  const dp::ModelInfo * model_{nullptr};
  dp::ClientConfig client_config_;
  dp::VelocityLimits limits_;
  double request_timeout_{3.0};
  double stand_timeout_{15.0};
  double control_frequency_{20.0};
  double odom_rate_{50.0};
  Via via_{Via::kProtocol};
  dp::VelocityLimits axis_full_scale_;
  bool publish_tf_{false};
  std::string nav_cmd_topic_;
  std::string odom_frame_, base_frame_, odom_yaw_source_;
  std::string imu_source_, imu_input_topic_, imu_frame_;
  std::vector<std::string> joint_names_;

  // State.
  std::unique_ptr<dp::Client> client_;
  std::mutex gate_mutex_;
  dp::VelocityGate gate_;
  std::mutex sequence_mutex_;  // one stand / sit / gait sequence at a time
  std::mutex motion_mutex_;
  dp::Velocity motion_;
  double motion_yaw_{0.0};
  double motion_stamp_{0.0};
  std::optional<double> imu_yaw_;
  double imu_stamp_{0.0};
  dp::OdomIntegrator odom_;
  double last_odom_{0.0};
  double last_joints_{0.0};
  std::vector<double> wheel_angles_;
  std::string last_charge_state_;
  std::atomic<bool> model_checked_{false};
  std::atomic<bool> ever_linked_{false};
  std::atomic<bool> shut_down_{false};
  mutable std::mutex reason_mutex_;
  std::string link_reason_;

  // ROS.
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr charge_pub_;
#ifdef DEEP_WITH_DRDDS
  rclcpp::Publisher<drdds::msg::NavCmd>::SharedPtr nav_cmd_pub_;
#endif
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::CallbackGroup::SharedPtr services_group_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
  rclcpp::TimerBase::SharedPtr control_timer_, odom_timer_, slow_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // SIGINT / SIGTERM: send zero while the context is still up, then shut down. Foxy has no
  // pre-shutdown callback, so the node takes the signals from rclcpp.
  rclcpp::uninstall_signal_handlers();
  struct sigaction action {};
  action.sa_handler = on_signal;
  sigemptyset(&action.sa_mask);
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);

  std::shared_ptr<DeepDriverNode> node;
  try {
    node = std::make_shared<DeepDriverNode>();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger(DEEP_DEFAULT_MODEL "_driver"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  std::thread spinner([&executor] {executor.spin();});
  while (!g_stop && rclcpp::ok()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  node->shutdown_robot();
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
