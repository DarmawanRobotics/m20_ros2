// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#include "deep_protocol/model.hpp"

#include <algorithm>
#include <cstdio>

namespace deep_protocol
{

namespace
{

// MotorStatus.Joint order (LeftFront, RightFront, LeftBack, RightBack) x (HipX, HipY, Knee,
// Wheel), named as in DEEP Robotics' URDF (deep_robotics_model).
std::vector<std::string> joint_names()
{
  std::vector<std::string> names;
  for (const char * leg : {"fl", "fr", "hl", "hr"}) {
    for (const char * joint : {"hipx", "hipy", "knee", "wheel"}) {
      names.push_back(std::string(leg) + "_" + joint + "_joint");
    }
  }
  return names;
}

const std::vector<ModelInfo> & models()
{
  static const std::vector<ModelInfo> table = [] {
      std::vector<ModelInfo> list;

      // Lynx S10 / S10 Pro: Software Development Guide V1.0.3-0.
      ModelInfo s10;
      s10.key = "s10";
      s10.name = "DEEP Robotics Lynx S10";
      s10.model_ids = {"CD1"};
      s10.dialect = Dialect::kV1;
      s10.default_host = "10.21.33.103";
      s10.default_transport = "tls";
      s10.tls_port = 30003;
      s10.tcp_port = 30003;  // the same port once DEEP Robotics support turned encryption off
      s10.default_velocity_via = "protocol";
      s10.soft_estop = -2;  // settable: Stand 1, Sit 4, Soft Emergency Stop -2
      s10.soft_estop_name = "soft emergency stop";
      s10.standing_states = {1, 17};
      s10.sitting_states = {4, 0x1001, 0};
      s10.max_vx = 1.67;  // velocity command ranges of the guide
      s10.max_vy = 0.4;
      s10.max_wz = 1.0;
      s10.lidars = 1;  // the Pro has a second, rear LiDAR
      s10.joint_names = joint_names();
      list.push_back(s10);

      // Lynx M20 S: Software Development Guide V1.0.5-0.
      ModelInfo m20s;
      m20s.key = "m20s";
      m20s.name = "DEEP Robotics Lynx M20 S";
      m20s.model_ids = {"CA9C"};
      m20s.dialect = Dialect::kV1;
      m20s.default_host = "10.21.33.103";
      m20s.default_transport = "tls";
      m20s.tls_port = 30003;
      m20s.tcp_port = 30003;
      m20s.default_velocity_via = "protocol";
      m20s.soft_estop = 2;  // settable: Stand 1, Joint Damping 2, Sit 4 (-2 is read-only)
      m20s.soft_estop_name = "joint damping";
      m20s.standing_states = {1, 17};  // 17: RL control, entered by itself after stand
      m20s.sitting_states = {4, 0x1001, 0};
      m20s.max_vx = 1.0;  // the guide gives no range: conservative values
      m20s.max_vy = 0.5;
      m20s.max_wz = 1.0;
      m20s.lidars = 2;
      m20s.joint_names = joint_names();
      list.push_back(m20s);

      // Lynx M20 / M20 Pro: Software Development Guide V1.3.1-0 (system V1.2.0.1). The older
      // protocol: decimal codes, plain UDP 30000 / TCP 30001 on 10.21.31.103, no answers to
      // control requests, no real-unit velocity request (the ROS 2 topic /NAV_CMD instead).
      ModelInfo m20;
      m20.key = "m20";
      m20.name = "DEEP Robotics Lynx M20";
      m20.model_ids = {};  // the M20's basic status has no "Model" field
      m20.dialect = Dialect::kLegacy;
      m20.default_host = "10.21.31.103";
      m20.default_transport = "tcp";
      m20.tls_port = 0;
      m20.tcp_port = 30001;
      m20.udp_port = 30000;
      m20.default_velocity_via = "topic";
      m20.soft_estop = 2;  // settable: Idle 0, Stand 1, Soft E-stop 2, Damping 3, Sit 4, RL 17
      m20.soft_estop_name = "soft emergency stop";
      m20.send_rl_control = true;  // the guide: after "Stand", switch to "RL Control" soon
      m20.standing_states = {1, 17};
      m20.sitting_states = {4, 0, 3};
      m20.max_vx = 1.0;  // the guide gives no range: conservative values
      m20.max_vy = 0.5;
      m20.max_wz = 1.0;
      m20.lidars = 2;
      m20.wheel_speed_in_joints = true;  // "*Wheel: speed of wheel joint (rad/s)"
      m20.joint_names = joint_names();
      list.push_back(m20);

      return list;
    } ();
  return table;
}

std::string hex(int value)
{
  char text[16];
  std::snprintf(text, sizeof(text), "0x%X", static_cast<unsigned>(value));
  return text;
}

}  // namespace

const ModelInfo * find_model(const std::string & key)
{
  for (const auto & model : models()) {
    if (model.key == key) {
      return &model;
    }
  }
  return nullptr;
}

std::vector<std::string> model_keys()
{
  std::vector<std::string> keys;
  for (const auto & model : models()) {
    keys.push_back(model.key);
  }
  return keys;
}

bool model_matches(const ModelInfo & model, const std::string & reported)
{
  return model.model_ids.empty() ||
         std::find(model.model_ids.begin(), model.model_ids.end(), reported) !=
         model.model_ids.end();
}

int default_port(const ModelInfo & model, const std::string & transport)
{
  if (transport == "tls") {
    return model.tls_port;
  }
  if (transport == "tcp") {
    return model.tcp_port;
  }
  if (transport == "udp") {
    return model.udp_port;
  }
  return 0;
}

bool is_wheel_joint(std::size_t index)
{
  return index % 4 == 3;
}

std::string motion_state_text(int state, const ModelInfo * model)
{
  if (model != nullptr && state == model->soft_estop && !model->soft_estop_name.empty()) {
    return model->soft_estop_name;
  }
  switch (state) {
    case -2: return "soft emergency stop";
    case 0: return "idle";
    case 1: return "stand";
    case 2: return "joint damping";
    case 3: return "power-on damping";
    case 4: return "sit";
    case 5: return "zeroing";
    case 17: return "RL control";
    case 0x1001: return "damping sit";
    default: return "state " + std::to_string(state);
  }
}

std::string gait_text(int gait_code)
{
  switch (gait_code) {
    case 0x1001: return "basic";
    case 0x1002: return "high obstacle / stair (regular)";
    case 0x1003: return "stair (regular)";
    case 0x3002: return "flat (navigation)";
    case 0x3003: return "stair (navigation)";
    case 0xf001: return "posture";
    default: return "gait " + hex(gait_code);
  }
}

std::string usage_mode_text(int mode)
{
  switch (mode) {
    case 0: return "regular";
    case 1: return "navigation";
    case 2: return "assist";
    default: return "mode " + std::to_string(mode);
  }
}

}  // namespace deep_protocol
