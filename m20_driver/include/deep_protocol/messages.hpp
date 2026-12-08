// JSON ASDU messages of the DEEP Robotics protocol: the requests the driver sends and the
// parsing of what the robot sends back.
//
// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
//
// Body: {"PatrolDevice": {"Type": .., "Command": .., "Time": "..", "Items": {..}}}
//
// Two dialects of the protocol exist. They share the frame and the JSON body; the Type and
// Command codes, the time format, the framing and the answers differ:
//   kV1     Lynx S10 (V1.0.3-0) and Lynx M20 S (V1.0.5-0): hex codes (0x0010 0064, ...), time
//           with milliseconds, sub-packets of 1000 bytes, a call status response with
//           ErrorCode for every request but the velocity command.
//   kLegacy Lynx M20 (V1.3.1-0): decimal codes (100/100 heartbeat, 1002/x reports, ...), time
//           to the second, one frame per message, no response to a control request (the
//           result shows in the status reports).
#ifndef DEEP_PROTOCOL__MESSAGES_HPP_
#define DEEP_PROTOCOL__MESSAGES_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "deep_protocol/frame.hpp"

namespace deep_protocol
{

// A Type and Command pair; {0, 0}: the dialect has no such message.
struct Code
{
  uint32_t type{0};
  uint32_t command{0};
  bool valid() const {return type != 0 || command != 0;}
  bool operator==(const Code & other) const
  {
    return type == other.type && command == other.command;
  }
};

enum class Dialect { kV1, kLegacy };

// The codes and rules of one dialect.
struct Protocol
{
  Dialect dialect{Dialect::kV1};
  FrameLayout layout{FrameLayout::kSubPackets};
  bool time_millis{true};          // "YYYY-MM-DD HH:MM:SS.mmm" or "YYYY-MM-DD HH:MM:SS"
  bool command_responses{true};    // control requests get a call status response (ErrorCode)

  // Requests.
  Code heartbeat;
  Code usage_mode;
  Code motion_state;
  Code gait;
  Code velocity;      // real units (m/s, rad/s), Navigation Mode; kV1 only
  Code axis;          // normalized -1..1, Regular Mode
  Code charge;

  // Status reports the robot pushes to the heartbeat's sender.
  Code report_basic;
  Code report_motion;
  Code report_device;
  Code report_abnormal;
  Code report_navigation;  // vendor navigation (ignored)
};

const Protocol & protocol_v1();
const Protocol & protocol_legacy();
const Protocol & protocol(Dialect dialect);

namespace usage_mode
{
constexpr int kRegular = 0;
constexpr int kNavigation = 1;
constexpr int kAssist = 2;
}  // namespace usage_mode

namespace gait
{
constexpr int kBasic = 0x1001;          // regular (standard) motion mode
constexpr int kHighObstacle = 0x1002;   // regular motion mode (M20 S; M20: standard stair)
constexpr int kStairRegular = 0x1003;   // regular motion mode (S10, M20)
constexpr int kFlatNavigation = 0x3002;  // navigation (M20: agile) motion mode
constexpr int kStairNavigation = 0x3003;
constexpr int kPosture = 0xf001;        // M20: six-axis attitude control, never sent
}  // namespace gait

namespace charge
{
constexpr int kStop = 0;
constexpr int kStart = 1;
constexpr int kClear = 2;  // forced reset: cuts the current; never sent by the driver
}  // namespace charge

// A request to the robot.
struct Request
{
  uint32_t type{0};
  uint32_t command{0};
  nlohmann::json items = nlohmann::json::object();
  bool expects_response{true};  // false: velocity and axis commands, every kLegacy request
};

Request heartbeat(const Protocol & p);
Request set_usage_mode(const Protocol & p, int mode);
Request set_motion_state(const Protocol & p, int state);
Request set_gait(const Protocol & p, int gait_code);
// Real units: m/s, m/s, rad/s, body frame. kV1 only (Type and Command 0 on kLegacy).
Request velocity(const Protocol & p, double vx, double vy, double wz);
// Normalized -1..1 of the robot's maximum speed per axis (X forward, Y left, Yaw CCW).
Request axis(const Protocol & p, double x, double y, double yaw);
Request autonomous_charge(const Protocol & p, int value);

// "YYYY-MM-DD HH:MM:SS(.mmm)", local time zone.
std::string format_time(std::chrono::system_clock::time_point time, bool millis = true);

// The JSON body of a request.
std::string serialize(
  const Request & request, const Protocol & p,
  std::chrono::system_clock::time_point time = std::chrono::system_clock::now());

// The frame bytes of a request.
std::vector<uint8_t> encode_request(
  uint16_t message_id, const Request & request, const Protocol & p);

// A message from the robot.
struct Message
{
  uint32_t type{0};
  uint32_t command{0};
  std::string time;
  nlohmann::json items = nlohmann::json::object();
  Code code() const {return Code{type, command};}
};

// Parses a JSON body; nullopt (and `error`) when it is not a PatrolDevice message.
std::optional<Message> parse_message(const std::string & body, std::string * error = nullptr);

// The general call status response (kV1): Type/Command of the request, Items.ErrorCode.
struct Response
{
  uint32_t type{0};
  uint32_t command{0};
  int error_code{0};
  std::string error_message;
};

// nullopt for a status report of `p` or a message without ErrorCode.
std::optional<Response> as_response(const Message & message, const Protocol & p);

// Text of a general error code (0xE001..0xE00B).
std::string error_code_text(int code);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__MESSAGES_HPP_
