// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
#include "deep_protocol/state.hpp"

#include <algorithm>
#include <cstdio>

namespace deep_protocol
{

namespace
{

using nlohmann::json;

// Reads a number (or a bool as 0/1); `fallback` when missing or of another type.
double number(const json & object, const char * key, double fallback)
{
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const auto & value = object[key];
  if (value.is_number()) {
    return value.get<double>();
  }
  if (value.is_boolean()) {
    return value.get<bool>() ? 1.0 : 0.0;
  }
  return fallback;
}

int integer(const json & object, const char * key, int fallback)
{
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const auto & value = object[key];
  if (value.is_number_integer() || value.is_number_unsigned()) {
    return static_cast<int>(value.get<int64_t>());
  }
  if (value.is_number_float()) {
    return static_cast<int>(value.get<double>());
  }
  if (value.is_boolean()) {
    return value.get<bool>() ? 1 : 0;
  }
  return fallback;
}

std::string text(const json & object, const char * key)
{
  if (object.is_object() && object.contains(key) && object[key].is_string()) {
    return object[key].get<std::string>();
  }
  return "";
}

std::vector<double> numbers(const json & array)
{
  std::vector<double> out;
  if (!array.is_array()) {
    return out;
  }
  for (const auto & value : array) {
    out.push_back(value.is_number() ? value.get<double>() : kUnknown);
  }
  return out;
}

void apply_basic(const json & items, RobotState & s)
{
  const auto & basic = items.contains("BasicStatus") ? items["BasicStatus"] : items;
  s.motion_state = integer(basic, "MotionState", s.motion_state);
  s.gait = integer(basic, "Gait", s.gait);
  s.hard_estop = integer(basic, "HES", s.hard_estop);
  s.usage_mode = integer(basic, "ControlUsageMode", s.usage_mode);
  s.sleep = integer(basic, "Sleep", s.sleep);
  s.charge = integer(basic, "Charge", s.charge);
  s.direction = integer(basic, "Direction", s.direction);
  const auto model = text(basic, "Model");
  if (!model.empty()) {
    s.model = model;
  }
  const auto version = text(basic, "Version");
  if (!version.empty()) {
    s.version = version;
  }
  s.have_basic = true;
}

void apply_motion(const json & items, RobotState & s)
{
  if (items.contains("MotionStatus")) {
    const auto & m = items["MotionStatus"];
    s.linear_x = number(m, "LinearX", 0.0);
    s.linear_y = number(m, "LinearY", 0.0);
    // kV1: AngularZ the body yaw rate; the M20 reports it as OmegaZ only.
    s.angular_z = number(m, "AngularZ", number(m, "OmegaZ", 0.0));
    s.roll = number(m, "Roll", 0.0);
    s.pitch = number(m, "Pitch", 0.0);
    s.yaw = number(m, "Yaw", 0.0);
    s.acceleration = {number(m, "AccX", 0.0), number(m, "AccY", 0.0), number(m, "AccZ", 0.0)};
    s.have_acceleration = m.contains("AccX") || m.contains("AccZ");
    s.omega = {number(m, "OmegaX", 0.0), number(m, "OmegaY", 0.0), number(m, "OmegaZ", 0.0)};
    s.height = number(m, "Height", 0.0);
    s.motion_state = integer(m, "MotionState", s.motion_state);
    s.gait = integer(m, "Gait", s.gait);
  }
  if (items.contains("MotorStatus") && items["MotorStatus"].is_object()) {
    const auto & motor = items["MotorStatus"];
    if (motor.contains("Joint")) {
      s.joints = numbers(motor["Joint"]);
    }
  }
  s.have_motion = true;
}

void apply_device(const json & items, RobotState & s)
{
  if (items.contains("BatteryList") && items["BatteryList"].is_array()) {
    s.batteries.clear();
    for (const auto & entry : items["BatteryList"]) {
      Battery b;
      b.voltage = number(entry, "Voltage", kUnknown);
      b.level = number(entry, "BatteryLevel", kUnknown);
      b.temperature = number(entry, "battery_temperature", kUnknown);
      b.charging = number(entry, "charge", 0.0) != 0.0;
      b.serial = text(entry, "serial");
      s.batteries.push_back(b);
    }
  }
  if (items.contains("DeviceTemperature") && items["DeviceTemperature"].is_object()) {
    const auto & t = items["DeviceTemperature"];
    if (t.contains("Motor")) {
      s.motor_temperatures = numbers(t["Motor"]);
    }
  }
  s.have_device = true;
}

void apply_abnormal(const json & items, RobotState & s)
{
  s.faults.clear();
  if (items.contains("ErrorList") && items["ErrorList"].is_array()) {
    for (const auto & entry : items["ErrorList"]) {
      if (integer(entry, "Type", 1) == 2) {
        continue;  // TYPE_STOP: the fault cleared
      }
      Fault f;
      f.code = integer(entry, "Code", integer(entry, "errorCode", 0));
      f.name = text(entry, "Name");
      if (f.name.empty()) {
        f.name = m20_fault_name(f.code);
      }
      if (entry.contains("component")) {
        char bits[32];
        std::snprintf(
          bits, sizeof(bits), " [component 0x%X]",
          static_cast<unsigned>(integer(entry, "component", 0)));
        f.name += bits;
      }
      if (entry.contains("Severities") && entry["Severities"].is_array()) {
        for (const auto & value : entry["Severities"]) {
          if (value.is_number()) {
            f.severity = std::max(f.severity, value.get<int>());
          }
        }
      }
      if (f.severity == 0) {
        f.severity = f.name.find("Warning") != std::string::npos ? 3 : 4;
      }
      s.faults.push_back(f);
    }
  }
  s.have_faults = true;
}

}  // namespace

Report apply_report(const Message & message, const Protocol & p, RobotState & state)
{
  const Code code = message.code();
  if (p.report_basic.valid() && code == p.report_basic) {
    apply_basic(message.items, state);
    return Report::kBasic;
  }
  if (p.report_motion.valid() && code == p.report_motion) {
    apply_motion(message.items, state);
    return Report::kMotion;
  }
  if (p.report_device.valid() && code == p.report_device) {
    apply_device(message.items, state);
    return Report::kDevice;
  }
  if (p.report_abnormal.valid() && code == p.report_abnormal) {
    apply_abnormal(message.items, state);
    return Report::kAbnormal;
  }
  if (p.report_navigation.valid() && code == p.report_navigation) {
    return Report::kNavigation;
  }
  return Report::kNone;
}

std::string m20_fault_name(int code)
{
  switch (code) {
    case 0x8001: return "Motor Temperature Warning";
    case 0x8002: return "Motor Over-temperature Protection";
    case 0x8003: return "Motor Temperature Critical Shutdown";
    case 0x8007: return "Joint Driver Over-temperature";
    case 0x8008: return "Driver Undervoltage Protection";
    case 0x8009: return "Driver Overvoltage Protection";
    case 0x8012: return "Joint Driver Communication Timeout";
    case 0x8016: return "No Encoder Value";
    case 0x8020: return "Driver Overcurrent Protection";
    case 0x8021: return "Temperature Sensor Disconnected";
    case 0x8022: return "Joint Angle Limit Exceeded";
    case 0x8024: return "Joint Data is NaN";
    case 0x8025: return "Joint Data Update Error";
    case 0x8027: return "Body Attitude Error";
    case 0x8028: return "Driver Status Error";
    case 0x8029: return "Motion Attitude Error";
    case 0x8030: return "Joint Driver Over-temperature Warning";
    case 0x8102: return "Low Battery Warning";
    case 0x8103: return "Protected Battery Level";
    case 0x8106: return "Battery Output Minimum Voltage Protection";
    case 0x8107: return "Battery Discharge Over-temperature Protection";
    case 0x8108: return "Battery Cell Undervoltage Protection";
    case 0x8112: return "Battery Discharge Low-temperature Protection";
    case 0x8115: return "Battery Charging Over-temperature Protection";
    case 0x8116: return "Battery Charge Low-temperature Protection";
    case 0x8117: return "Battery Cell Overvoltage Protection";
    case 0x8118: return "Battery Pack Overvoltage Protection";
    case 0x8119: return "Battery Pack Undervoltage Protection";
    case 0x8120: return "Battery Charging Overcurrent Protection";
    case 0x8121: return "Battery Discharge Overcurrent Protection";
    case 0x8122: return "Short Circuit Protection";
    case 0x8123: return "Battery Front-end Detection IC Error";
    case 0x8124: return "Battery Software MOS Lock";
    case 0x8125: return "Battery Discharge Over-temperature Warning";
    case 0x8126: return "Battery Discharge Low-temperature Warning";
    case 0x8127: return "Battery Charging Over-temperature Warning";
    case 0x8128: return "Battery Charging Low-temperature Warning";
    case 0x8129: return "Battery Output Minimum Voltage Warning";
    case 0x8201: return "CPU Usage Overload Warning";
    case 0x8202: return "CPU Temperature Overheat Warning";
    case 0x8211: return "CPU Usage Overload Protection";
    case 0x8212: return "CPU Temperature Overheat Protection";
    case 0x8501: return "Charging: positioning data timeout";
    case 0x8502: return "Charging: reflector localization failed to start";
    case 0x8503: return "Charging: abnormal positioning";
    case 0x8506: return "Charging: no current at the dock";
    case 0x8507: return "Charging Obstacle Stop Error";
    case 0x8509: return "Charging: dock entry timeout";
    case 0x8510: return "Charging: dock withdrawal timeout";
    default: return "";
  }
}

std::string charge_state_text(int charge)
{
  switch (charge) {
    case 0: return "idle";
    case 1: return "docking";       // goToPile
    case 2: return "charging";
    case 3: return "undocking";     // exitPile
    case 4: return "error";
    case 5: return "error";         // onPiling: on the dock but no current (0x1007)
    case 6: return "charging";      // line_charging: charging by cable
    default: return "";
  }
}

std::string faults_text(const std::vector<Fault> & faults)
{
  std::string out;
  for (const auto & f : faults) {
    char code_text[16];
    std::snprintf(code_text, sizeof(code_text), "0x%04X", static_cast<unsigned>(f.code));
    const char * level = f.severity >= 5 ? "FATAL" : f.severity >= 4 ? "ERROR" : "WARN";
    if (!out.empty()) {
      out += ", ";
    }
    out += std::string(code_text) + (f.name.empty() ? "" : " " + f.name) + " (" + level + ")";
  }
  return out;
}

}  // namespace deep_protocol
