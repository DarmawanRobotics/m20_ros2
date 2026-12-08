// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#include "deep_protocol/messages.hpp"

#include <cctype>
#include <cstdio>
#include <ctime>
#include <stdexcept>
#include <utility>

namespace deep_protocol
{

namespace
{

Request make(const Code & code, nlohmann::json items, bool response)
{
  Request r;
  r.type = code.type;
  r.command = code.command;
  r.items = std::move(items);
  r.expects_response = response;
  return r;
}

// Type and Command are integers; the documents also write them as "0x0010 0064".
std::optional<uint32_t> code(const nlohmann::json & value)
{
  if (value.is_number_unsigned() || value.is_number_integer()) {
    return static_cast<uint32_t>(value.get<int64_t>());
  }
  if (value.is_string()) {
    std::string text;
    for (char ch : value.get<std::string>()) {
      if (!std::isspace(static_cast<unsigned char>(ch))) {
        text += ch;
      }
    }
    try {
      std::size_t used = 0;
      const auto parsed = std::stoul(text, &used, 0);
      if (used == text.size()) {
        return static_cast<uint32_t>(parsed);
      }
    } catch (const std::exception &) {
    }
  }
  return std::nullopt;
}

bool is_report(const Code & c, const Protocol & p)
{
  for (const Code * report : {&p.report_basic, &p.report_motion, &p.report_device,
      &p.report_abnormal, &p.report_navigation})
  {
    if (report->valid() && *report == c) {
      return true;
    }
  }
  return false;
}

}  // namespace

const Protocol & protocol_v1()
{
  // Lynx S10 Software Development Guide V1.0.3-0, Lynx M20 S V1.0.5-0.
  static const Protocol p = [] {
      Protocol v;
      v.dialect = Dialect::kV1;
      v.layout = FrameLayout::kSubPackets;
      v.time_millis = true;
      v.command_responses = true;
      constexpr uint32_t kReport = 0x00f00000;
      v.heartbeat = {0x00100064, 0x00000005};
      v.usage_mode = {0x00100002, 0x00500002};
      v.motion_state = {0x00100001, 0x00200002};
      v.gait = {0x00100001, 0x00300002};
      v.velocity = {0x00100001, 0x00110002};
      v.axis = {0x00100001, 0x00100002};
      v.charge = {0x00100004, 0x00100002};
      v.report_basic = {0x00100064, kReport};
      v.report_motion = {0x00100001, kReport};
      v.report_device = {0x00100002, kReport};
      v.report_abnormal = {0x0010007f, kReport};
      v.report_navigation = {0x00100003, kReport};
      return v;
    } ();
  return p;
}

const Protocol & protocol_legacy()
{
  // Lynx M20 Software Development Guide V1.3.1-0 (system V1.2.0.1).
  static const Protocol p = [] {
      Protocol v;
      v.dialect = Dialect::kLegacy;
      v.layout = FrameLayout::kSingle;
      v.time_millis = false;
      v.command_responses = false;
      v.heartbeat = {100, 100};
      v.usage_mode = {1101, 5};
      v.motion_state = {2, 22};
      v.gait = {2, 23};
      v.velocity = {};  // none: real units only on the ROS 2 topic /NAV_CMD
      v.axis = {2, 21};
      v.charge = {2, 24};
      v.report_basic = {1002, 6};
      v.report_motion = {1002, 4};
      v.report_device = {1002, 5};
      v.report_abnormal = {1002, 3};
      v.report_navigation = {};  // M20 Pro: queried, not pushed
      return v;
    } ();
  return p;
}

const Protocol & protocol(Dialect dialect)
{
  return dialect == Dialect::kLegacy ? protocol_legacy() : protocol_v1();
}

Request heartbeat(const Protocol & p)
{
  return make(p.heartbeat, nlohmann::json::object(), p.command_responses);
}

Request set_usage_mode(const Protocol & p, int mode)
{
  return make(p.usage_mode, {{"Mode", mode}}, p.command_responses);
}

Request set_motion_state(const Protocol & p, int state)
{
  return make(p.motion_state, {{"MotionParam", state}}, p.command_responses);
}

Request set_gait(const Protocol & p, int gait_code)
{
  return make(p.gait, {{"GaitParam", gait_code}}, p.command_responses);
}

Request velocity(const Protocol & p, double vx, double vy, double wz)
{
  return make(
    p.velocity,
    {{"X", vx}, {"Y", vy}, {"Z", 0.0}, {"Roll", 0.0}, {"Pitch", 0.0}, {"Yaw", wz}}, false);
}

Request axis(const Protocol & p, double x, double y, double yaw)
{
  return make(
    p.axis,
    {{"X", x}, {"Y", y}, {"Z", 0.0}, {"Roll", 0.0}, {"Pitch", 0.0}, {"Yaw", yaw}}, false);
}

Request autonomous_charge(const Protocol & p, int value)
{
  return make(p.charge, {{"Charge", value}}, p.command_responses);
}

std::string format_time(std::chrono::system_clock::time_point time, bool millis)
{
  const auto seconds = std::chrono::system_clock::to_time_t(time);
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    time.time_since_epoch()).count() % 1000;
  std::tm local{};
  localtime_r(&seconds, &local);
  char text[64];
  std::snprintf(
    text, sizeof(text), "%04d-%02d-%02d %02d:%02d:%02d", local.tm_year + 1900,
    local.tm_mon + 1, local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec);
  std::string out = text;
  if (millis) {
    std::snprintf(text, sizeof(text), ".%03d", static_cast<int>(ms < 0 ? 0 : ms));
    out += text;
  }
  return out;
}

std::string serialize(
  const Request & request, const Protocol & p, std::chrono::system_clock::time_point time)
{
  nlohmann::json body;
  body["PatrolDevice"] = {
    {"Type", request.type},
    {"Command", request.command},
    {"Time", format_time(time, p.time_millis)},
    {"Items", request.items.is_null() ? nlohmann::json::object() : request.items},
  };
  return body.dump();
}

std::vector<uint8_t> encode_request(
  uint16_t message_id, const Request & request, const Protocol & p)
{
  return encode_message(message_id, serialize(request, p), kFormatJson, p.layout);
}

std::optional<Message> parse_message(const std::string & body, std::string * error)
{
  const auto fail = [error](const std::string & why) -> std::optional<Message> {
      if (error) {
        *error = why;
      }
      return std::nullopt;
    };
  const auto json = nlohmann::json::parse(body, nullptr, false);
  if (json.is_discarded()) {
    return fail("not JSON");
  }
  if (!json.is_object() || !json.contains("PatrolDevice") || !json["PatrolDevice"].is_object()) {
    return fail("no PatrolDevice object");
  }
  const auto & device = json["PatrolDevice"];
  const auto t = device.contains("Type") ? code(device["Type"]) : std::nullopt;
  const auto c = device.contains("Command") ? code(device["Command"]) : std::nullopt;
  if (!t || !c) {
    return fail("no Type or Command");
  }
  Message message;
  message.type = *t;
  message.command = *c;
  if (device.contains("Time") && device["Time"].is_string()) {
    message.time = device["Time"].get<std::string>();
  }
  if (device.contains("Items") && device["Items"].is_object()) {
    message.items = device["Items"];
  }
  return message;
}

std::optional<Response> as_response(const Message & message, const Protocol & p)
{
  if (is_report(message.code(), p) || !message.items.contains("ErrorCode")) {
    return std::nullopt;
  }
  const auto ec = code(message.items["ErrorCode"]);
  if (!ec) {
    return std::nullopt;
  }
  Response response;
  response.type = message.type;
  response.command = message.command;
  response.error_code = static_cast<int>(*ec);
  if (message.items.contains("ErrorMessage") && message.items["ErrorMessage"].is_string()) {
    response.error_message = message.items["ErrorMessage"].get<std::string>();
  }
  return response;
}

std::string error_code_text(int code_value)
{
  switch (code_value) {
    case 0x0000: return "success";
    case 0xE001: return "unsupported data format";
    case 0xE002: return "data parsing failed";
    case 0xE003: return "unsupported protocol type";
    case 0xE004: return "missing necessary fields";
    case 0xE005: return "mismatched data type";
    case 0xE006: return "mismatched request client";
    case 0xE007: return "no operation permission";
    case 0xE008: return "operation not allowed";
    case 0xE009: return "operation failure";
    case 0xE00A: return "unsupported function";
    case 0xE00B: return "internal error";
    default: {
        char text[16];
        std::snprintf(text, sizeof(text), "0x%04X", static_cast<unsigned>(code_value));
        return std::string("error ") + text;
      }
  }
}

}  // namespace deep_protocol
