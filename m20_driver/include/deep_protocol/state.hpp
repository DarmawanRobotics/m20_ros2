// The robot state assembled from the status reports the robot pushes after each heartbeat.
//
// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
//
// Reports (Type/Command per dialect, see messages.hpp):
//   Basic status   2 Hz: MotionState, Gait, HES, ControlUsageMode, Charge, Sleep, Version;
//                  kV1 also Model; M20 also Direction, PowerManagement, OOA
//   Motion status  10 Hz: LinearX/Y, AngularZ (M20: OmegaZ), Roll/Pitch/Yaw, Acc and Omega
//                  (kV1), Height, MotorStatus.Joint[16] (M20: the wheels as speed, rad/s)
//   Device status  2 Hz: BatteryList, DeviceTemperature, DevEnable, CPU
//   Abnormal       2 Hz and on change: ErrorList (kV1: Code, Name, Severities, Type;
//                  M20: errorCode, component)
//   Navigation     kV1 1 Hz (vendor navigation, ignored)
#ifndef DEEP_PROTOCOL__STATE_HPP_
#define DEEP_PROTOCOL__STATE_HPP_

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "deep_protocol/messages.hpp"

namespace deep_protocol
{

constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();

struct Battery
{
  double voltage{kUnknown};      // V
  double level{kUnknown};        // %, 0..100
  double temperature{kUnknown};  // deg C
  bool charging{false};
  std::string serial;
};

struct Fault
{
  int code{0};
  std::string name;
  int severity{0};  // 3 WARN, 4 ERROR, 5 FATAL (the highest of its resources)
};

struct RobotState
{
  // Basic status.
  bool have_basic{false};
  int motion_state{0};
  int gait{0};
  int hard_estop{0};    // HES: 1 triggered
  int usage_mode{-1};   // ControlUsageMode
  int sleep{0};
  int charge{-1};       // Charge 0..6
  int direction{0};     // M20 Direction: 0 front, 1 back (+X is the e-stop side)
  std::string model;    // "CD1", "CA9C"
  std::string version;  // "STD", "PRO"

  // Motion status.
  bool have_motion{false};
  double linear_x{0.0};   // m/s, body frame
  double linear_y{0.0};   // m/s
  double angular_z{0.0};  // rad/s
  double roll{0.0};       // rad
  double pitch{0.0};
  double yaw{0.0};
  std::array<double, 3> acceleration{{0.0, 0.0, 0.0}};  // m/s^2
  std::array<double, 3> omega{{0.0, 0.0, 0.0}};         // rad/s
  bool have_acceleration{false};  // the M20 reports no acceleration
  double height{0.0};     // m
  std::vector<double> joints;  // rad (M20 wheels: rad/s), MotorStatus.Joint order

  // Device status.
  bool have_device{false};
  std::vector<Battery> batteries;
  std::vector<double> motor_temperatures;

  // Abnormal status: the faults active in the last report.
  bool have_faults{false};
  std::vector<Fault> faults;
};

enum class Report { kNone, kBasic, kMotion, kDevice, kAbnormal, kNavigation };

// Applies a status report of protocol `p` to `state`; kNone when `message` is not one.
Report apply_report(const Message & message, const Protocol & p, RobotState & state);

// Name of an M20 abnormal-status error code (0x8001...); "" when unknown.
std::string m20_fault_name(int code);

// Charge (basic status) as the contract's charge_state: idle, docking, charging, undocking,
// error; "" when unknown.
std::string charge_state_text(int charge);

// Faults as one line: "0x8101 low_battery (WARN), ..."; "" when none.
std::string faults_text(const std::vector<Fault> & faults);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__STATE_HPP_
