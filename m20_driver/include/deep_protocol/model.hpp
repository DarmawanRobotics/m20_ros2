// The DEEP Robotics models this protocol library knows, and their differences.
//
// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#ifndef DEEP_PROTOCOL__MODEL_HPP_
#define DEEP_PROTOCOL__MODEL_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "deep_protocol/messages.hpp"

namespace deep_protocol
{

struct ModelInfo
{
  std::string key;                     // parameter value: "s10", "m20s", "m20"
  std::string name;                    // for logs and diagnostics
  std::vector<std::string> model_ids;  // BasicStatus "Model" of this robot (none: not reported)
  Dialect dialect{Dialect::kV1};       // the protocol's codes and rules

  // Connection defaults.
  std::string default_host;            // the protocol server (motion host)
  std::string default_transport;       // "tls", "tcp" or "udp"
  int tls_port{0};                     // 0: no such transport
  int tcp_port{0};
  int udp_port{0};
  std::string default_velocity_via;    // "protocol", "topic" or "axis"

  int stand{1};                        // MotionParam: stand
  int sit{4};                          // MotionParam: sit
  int soft_estop{0};                   // MotionParam: soft emergency stop / joint damping
  std::string soft_estop_name;         // its name in this model's guide
  int rl_control{17};                  // MotionState: RL control (standing, ready to walk)
  bool send_rl_control{false};         // stand_up sends RL control when the robot stays in stand
  std::vector<int> standing_states;    // MotionState values once standing
  std::vector<int> sitting_states;     // MotionState values once sat down
  double max_vx{0.0};                  // m/s, the velocity command's range (or conservative)
  double max_vy{0.0};                  // m/s
  double max_wz{0.0};                  // rad/s
  int lidars{1};                       // LiDARs merged into /LIDAR/POINTS
  bool wheel_speed_in_joints{false};   // MotorStatus.Joint gives the wheels as speed (rad/s)
  std::vector<std::string> joint_names;  // MotorStatus.Joint order, names of the URDF
};

// nullptr for an unknown key.
const ModelInfo * find_model(const std::string & key);

// Every known key, for error messages.
std::vector<std::string> model_keys();

// True when `reported` (BasicStatus "Model") belongs to `model`.
bool model_matches(const ModelInfo & model, const std::string & reported);

// The port of `transport` ("tls", "tcp", "udp") for `model`; 0 when the model has none.
int default_port(const ModelInfo & model, const std::string & transport);

// True when MotorStatus.Joint index `index` is a wheel (HipX, HipY, Knee, Wheel per leg).
bool is_wheel_joint(std::size_t index);

// Texts of the status codes, for diagnostics. `model` names its soft emergency stop.
std::string motion_state_text(int state, const ModelInfo * model = nullptr);
std::string gait_text(int gait_code);
std::string usage_mode_text(int mode);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__MODEL_HPP_
