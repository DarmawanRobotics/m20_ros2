// From s10_ros2 / m20s_ros2 (deep_protocol), adapted for the Lynx M20 and ROS 2 Foxy.
//
// The JSON of the requests and reports as the Software Development Guides print them: the
// Lynx S10 (V1.0.3-0) and the Lynx M20 S (V1.0.5-0) for the kV1 dialect, the Lynx M20
// (V1.3.1-0) for the kLegacy dialect.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <regex>
#include <string>

#include "deep_protocol/messages.hpp"
#include "deep_protocol/model.hpp"
#include "deep_protocol/state.hpp"

namespace dp = deep_protocol;
using nlohmann::json;

namespace
{

const dp::Protocol & v1 = dp::protocol_v1();
const dp::Protocol & m20 = dp::protocol_legacy();

json device_of(const dp::Request & request, const dp::Protocol & p = v1)
{
  return json::parse(dp::serialize(request, p))["PatrolDevice"];
}

dp::Message message(const std::string & body)
{
  std::string error;
  const auto parsed = dp::parse_message(body, &error);
  EXPECT_TRUE(parsed.has_value()) << error;
  return parsed.value_or(dp::Message{});
}

}  // namespace

TEST(Requests, CodesMatchTheGuide)
{
  auto d = device_of(dp::heartbeat(v1));
  EXPECT_EQ(d["Type"], 1048676);
  EXPECT_EQ(d["Command"], 5);
  EXPECT_TRUE(d["Items"].is_object());
  EXPECT_TRUE(d["Items"].empty());

  d = device_of(dp::set_usage_mode(v1, dp::usage_mode::kNavigation));
  EXPECT_EQ(d["Type"], 1048578);
  EXPECT_EQ(d["Command"], 5242882);
  EXPECT_EQ(d["Items"]["Mode"], 1);

  d = device_of(dp::set_motion_state(v1, -2));
  EXPECT_EQ(d["Type"], 1048577);
  EXPECT_EQ(d["Command"], 2097154);
  EXPECT_EQ(d["Items"]["MotionParam"], -2);

  d = device_of(dp::set_gait(v1, dp::gait::kFlatNavigation));
  EXPECT_EQ(d["Type"], 1048577);
  EXPECT_EQ(d["Command"], 3145730);
  EXPECT_EQ(d["Items"]["GaitParam"], 12290);
  EXPECT_EQ(device_of(dp::set_gait(v1, dp::gait::kStairNavigation))["Items"]["GaitParam"], 12291);

  const auto v = dp::velocity(v1, 0.5, -0.2, 0.3);
  EXPECT_FALSE(v.expects_response);
  d = device_of(v);
  EXPECT_EQ(d["Type"], 1048577);
  EXPECT_EQ(d["Command"], 1114114);
  EXPECT_DOUBLE_EQ(d["Items"]["X"], 0.5);
  EXPECT_DOUBLE_EQ(d["Items"]["Y"], -0.2);
  EXPECT_DOUBLE_EQ(d["Items"]["Yaw"], 0.3);
  for (const char * key : {"Z", "Roll", "Pitch"}) {
    EXPECT_DOUBLE_EQ(d["Items"][key], 0.0) << key;
  }

  d = device_of(dp::autonomous_charge(v1, dp::charge::kStart));
  EXPECT_EQ(d["Type"], 1048580);
  EXPECT_EQ(d["Command"], 1048578);
  EXPECT_EQ(d["Items"]["Charge"], 1);
}

TEST(Requests, TimeFormat)
{
  const auto text = dp::format_time(std::chrono::system_clock::now());
  EXPECT_TRUE(
    std::regex_match(
      text,
      std::regex(R"(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3})"))) <<
    text;
}

TEST(Parse, RejectsWhatIsNotAMessage)
{
  EXPECT_FALSE(dp::parse_message("not json").has_value());
  EXPECT_FALSE(dp::parse_message("{\"Other\":{}}").has_value());
  EXPECT_FALSE(dp::parse_message("{\"PatrolDevice\":{\"Type\":1}}").has_value());
}

TEST(Parse, AcceptsHexCodesAsWritten)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":"0x0010 0064","Command":"0x00f0 0000","Items":{}}})");
  EXPECT_EQ(m.code(), v1.report_basic);
}

TEST(Parse, CallStatusResponse)
{
  const auto ok = message(
    R"({"PatrolDevice":{"Type":1048577,"Command":2097154,"Time":"2026-01-01 00:00:00.000",
        "Items":{"ErrorCode":0,"ErrorMessage":"Success"}}})");
  const auto r = dp::as_response(ok, v1);
  ASSERT_TRUE(r.has_value());
  EXPECT_EQ(r->type, 1048577u);
  EXPECT_EQ(r->command, 2097154u);
  EXPECT_EQ(r->error_code, 0);
  EXPECT_EQ(r->error_message, "Success");

  const auto denied = message(
    R"({"PatrolDevice":{"Type":1048578,"Command":5242882,"Items":{"ErrorCode":57351}}})");
  EXPECT_EQ(dp::as_response(denied, v1)->error_code, 0xE007);
  EXPECT_EQ(dp::error_code_text(0xE007), "no operation permission");
  EXPECT_EQ(dp::error_code_text(0x1234), "error 0x1234");
}

TEST(Reports, BasicStatusS10)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1048676,"Command":15728640,"Time":"2026-01-01 00:00:00",
        "Items":{"BasicStatus":{"MotionState":1,"Gait":12290,"HES":0,"ControlUsageMode":1,
        "PowerManagement":0,"Sleep":false,"Model":"CD1","Version":"PRO","Charge":2}}}})");
  EXPECT_FALSE(dp::as_response(m, v1).has_value());
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, v1, s), dp::Report::kBasic);
  EXPECT_TRUE(s.have_basic);
  EXPECT_EQ(s.motion_state, 1);
  EXPECT_EQ(s.gait, 0x3002);
  EXPECT_EQ(s.usage_mode, 1);
  EXPECT_EQ(s.sleep, 0);
  EXPECT_EQ(s.model, "CD1");
  EXPECT_EQ(s.version, "PRO");
  EXPECT_EQ(dp::charge_state_text(s.charge), "charging");
}

TEST(Reports, MotionStatusWithJoints)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1048577,"Command":15728640,"Items":{
        "MotionStatus":{"AccX":0.1,"AccY":0,"AccZ":9.8,"AngularZ":0.25,"Gait":12290,
        "Height":0.35,"LinearX":0.5,"LinearY":-0.1,"MotionState":17,"OmegaX":0,"OmegaY":0,
        "OmegaZ":0.25,"Payload":0,"Pitch":0.01,"RemainMile":3.2,"Roll":0,"Yaw":1.5},
        "MotorStatus":{"Joint":[0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15]}}}})");
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, v1, s), dp::Report::kMotion);
  EXPECT_DOUBLE_EQ(s.linear_x, 0.5);
  EXPECT_DOUBLE_EQ(s.linear_y, -0.1);
  EXPECT_DOUBLE_EQ(s.angular_z, 0.25);
  EXPECT_DOUBLE_EQ(s.yaw, 1.5);
  EXPECT_DOUBLE_EQ(s.acceleration[2], 9.8);
  EXPECT_EQ(s.motion_state, 17);
  ASSERT_EQ(s.joints.size(), 16u);
  EXPECT_DOUBLE_EQ(s.joints[15], 15.0);
}

TEST(Reports, DeviceStatusBatteries)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1048578,"Command":15728640,"Items":{
        "BatteryList":[{"Voltage":76.5,"BatteryLevel":80,"battery_temperature":31.0,
        "charge":false,"serial":"A1"},{"Voltage":76.1,"BatteryLevel":78,
        "battery_temperature":30.0,"charge":true,"serial":"A2"}],
        "DeviceTemperature":{"Motor":[40,41],"Driver":[30,31]},
        "DevEnable":{"Lidar":1,"Video":1},"CPU":{"AOS":{"AvgUtil":25}}}}})");
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, v1, s), dp::Report::kDevice);
  ASSERT_EQ(s.batteries.size(), 2u);
  EXPECT_DOUBLE_EQ(s.batteries[0].voltage, 76.5);
  EXPECT_DOUBLE_EQ(s.batteries[0].level, 80.0);
  EXPECT_FALSE(s.batteries[0].charging);
  EXPECT_TRUE(s.batteries[1].charging);
  EXPECT_EQ(s.batteries[1].serial, "A2");
  EXPECT_EQ(s.motor_temperatures.size(), 2u);
}

TEST(Reports, AbnormalStatusKeepsActiveFaults)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1048703,"Command":15728640,"Items":{"ErrorList":[
        {"Code":32783,"Details":"","Grouped":false,"Name":"joint_position_over_limit",
         "Resources":["11","13"],"Severities":[4,4],"Source":["rl_deploy","rl_deploy"],
         "SourceIds":[11,13],"Timestamp":{"Nanosec":969825624,"Sec":1774507557},"Type":1},
        {"Code":33025,"Name":"low_battery","Severities":[3],"Type":1},
        {"Code":32789,"Name":"joint_data_update_error","Severities":[4],"Type":2}]}}})");
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, v1, s), dp::Report::kAbnormal);
  ASSERT_EQ(s.faults.size(), 2u);
  EXPECT_EQ(s.faults[0].code, 0x800F);
  EXPECT_EQ(s.faults[0].severity, 4);
  EXPECT_EQ(
    dp::faults_text(s.faults),
    "0x800F joint_position_over_limit (ERROR), 0x8101 low_battery (WARN)");

  const auto clear = message(
    R"({"PatrolDevice":{"Type":1048703,"Command":15728640,"Items":{"ErrorList":[]}}})");
  dp::apply_report(clear, v1, s);
  EXPECT_TRUE(s.faults.empty());
  EXPECT_EQ(dp::faults_text(s.faults), "");
}

TEST(Reports, NavigationAndUnknownReports)
{
  dp::RobotState s;
  EXPECT_EQ(
    dp::apply_report(
      message(R"({"PatrolDevice":{"Type":1048579,"Command":15728640,"Items":{}}})"), v1, s),
    dp::Report::kNavigation);
  EXPECT_EQ(
    dp::apply_report(
      message(R"({"PatrolDevice":{"Type":1048677,"Command":15728640,"Items":{}}})"), v1, s),
    dp::Report::kNone);
  EXPECT_EQ(
    dp::apply_report(
      message(R"({"PatrolDevice":{"Type":1048676,"Command":5,"Items":{"ErrorCode":0}}})"), v1, s),
    dp::Report::kNone);
}

TEST(Reports, ChargeStates)
{
  EXPECT_EQ(dp::charge_state_text(0), "idle");
  EXPECT_EQ(dp::charge_state_text(1), "docking");
  EXPECT_EQ(dp::charge_state_text(2), "charging");
  EXPECT_EQ(dp::charge_state_text(3), "undocking");
  EXPECT_EQ(dp::charge_state_text(4), "error");
  EXPECT_EQ(dp::charge_state_text(5), "error");
  EXPECT_EQ(dp::charge_state_text(6), "charging");
  EXPECT_EQ(dp::charge_state_text(-1), "");
}

TEST(Models, Table)
{
  const auto * s10 = dp::find_model("s10");
  const auto * m20s = dp::find_model("m20s");
  ASSERT_NE(s10, nullptr);
  ASSERT_NE(m20s, nullptr);
  EXPECT_EQ(dp::find_model("x30"), nullptr);
  EXPECT_EQ(s10->soft_estop, -2);
  EXPECT_EQ(m20s->soft_estop, 2);
  EXPECT_TRUE(dp::model_matches(*s10, "CD1"));
  EXPECT_TRUE(dp::model_matches(*m20s, "CA9C"));
  EXPECT_FALSE(dp::model_matches(*s10, "CA9C"));
  EXPECT_DOUBLE_EQ(s10->max_vx, 1.67);
  EXPECT_DOUBLE_EQ(s10->max_vy, 0.4);
  EXPECT_DOUBLE_EQ(s10->max_wz, 1.0);
  EXPECT_EQ(m20s->lidars, 2);
  ASSERT_EQ(s10->joint_names.size(), 16u);
  EXPECT_EQ(s10->joint_names.front(), "fl_hipx_joint");
  EXPECT_EQ(s10->joint_names[3], "fl_wheel_joint");
  EXPECT_EQ(s10->joint_names.back(), "hr_wheel_joint");
  EXPECT_EQ(dp::motion_state_text(17), "RL control");
  EXPECT_EQ(dp::motion_state_text(2, m20s), "joint damping");
  EXPECT_EQ(dp::gait_text(0x3003), "stair (navigation)");
  EXPECT_EQ(dp::usage_mode_text(1), "navigation");
}

// ---- Lynx M20 (kLegacy) ----

TEST(M20Requests, CodesMatchTheGuide)
{
  auto d = device_of(dp::heartbeat(m20), m20);
  EXPECT_EQ(d["Type"], 100);
  EXPECT_EQ(d["Command"], 100);
  EXPECT_TRUE(d["Items"].empty());

  d = device_of(dp::set_usage_mode(m20, dp::usage_mode::kNavigation), m20);
  EXPECT_EQ(d["Type"], 1101);
  EXPECT_EQ(d["Command"], 5);
  EXPECT_EQ(d["Items"]["Mode"], 1);

  d = device_of(dp::set_motion_state(m20, 1), m20);
  EXPECT_EQ(d["Type"], 2);
  EXPECT_EQ(d["Command"], 22);
  EXPECT_EQ(d["Items"]["MotionParam"], 1);

  d = device_of(dp::set_gait(m20, dp::gait::kFlatNavigation), m20);
  EXPECT_EQ(d["Type"], 2);
  EXPECT_EQ(d["Command"], 23);
  EXPECT_EQ(d["Items"]["GaitParam"], 0x3002);

  const auto a = dp::axis(m20, 0.5, -0.25, 1.0);
  EXPECT_FALSE(a.expects_response);
  d = device_of(a, m20);
  EXPECT_EQ(d["Type"], 2);
  EXPECT_EQ(d["Command"], 21);
  EXPECT_DOUBLE_EQ(d["Items"]["X"], 0.5);
  EXPECT_DOUBLE_EQ(d["Items"]["Y"], -0.25);
  EXPECT_DOUBLE_EQ(d["Items"]["Yaw"], 1.0);
  for (const char * key : {"Z", "Roll", "Pitch"}) {
    EXPECT_DOUBLE_EQ(d["Items"][key], 0.0) << key;
  }

  d = device_of(dp::autonomous_charge(m20, dp::charge::kStart), m20);
  EXPECT_EQ(d["Type"], 2);
  EXPECT_EQ(d["Command"], 24);
  EXPECT_EQ(d["Items"]["Charge"], 1);
}

TEST(M20Requests, NoAnswersNoVelocityRequest)
{
  EXPECT_FALSE(m20.command_responses);
  EXPECT_FALSE(dp::set_usage_mode(m20, 1).expects_response);
  EXPECT_FALSE(dp::set_motion_state(m20, 4).expects_response);
  EXPECT_FALSE(dp::autonomous_charge(m20, 0).expects_response);
  EXPECT_TRUE(dp::set_motion_state(v1, 4).expects_response);
  EXPECT_FALSE(m20.velocity.valid());
  EXPECT_TRUE(v1.velocity.valid());
}

TEST(M20Requests, TimeToTheSecondAndOneFrame)
{
  const auto text = dp::format_time(std::chrono::system_clock::now(), false);
  EXPECT_TRUE(std::regex_match(text, std::regex(R"(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2})"))) <<
    text;
  const auto body = dp::serialize(dp::heartbeat(m20), m20);
  const auto time = json::parse(body)["PatrolDevice"]["Time"].get<std::string>();
  EXPECT_EQ(time.size(), 19u) << time;

  const auto bytes = dp::encode_request(7, dp::heartbeat(m20), m20);
  ASSERT_EQ(bytes.size(), dp::kHeaderSize + body.size());
  EXPECT_EQ(bytes[6], 7);
  EXPECT_EQ(bytes[8], dp::kFormatJson);
  for (std::size_t i = 9; i < dp::kHeaderSize; ++i) {
    EXPECT_EQ(bytes[i], 0) << "reserved byte " << i;
  }
}

TEST(M20Reports, BasicStatus)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1002,"Command":6,"Time":"2023-01-01 00:00:00",
        "Items":{"BasicStatus":{"MotionState":17,"Gait":12290,"Charge":0,"HES":0,
        "ControlUsageMode":1,"Direction":0,"OOA":0,"PowerManagement":0,"Sleep":0,
        "Version":"STD"}}}})");
  EXPECT_FALSE(dp::as_response(m, m20).has_value());
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, m20, s), dp::Report::kBasic);
  EXPECT_EQ(s.motion_state, 17);
  EXPECT_EQ(s.gait, 0x3002);
  EXPECT_EQ(s.usage_mode, 1);
  EXPECT_EQ(s.direction, 0);
  EXPECT_EQ(s.version, "STD");
  EXPECT_TRUE(s.model.empty());
  // A kV1 code means nothing to the M20 and the other way round.
  EXPECT_EQ(dp::apply_report(m, v1, s), dp::Report::kNone);
}

TEST(M20Reports, MotionStatusOmegaZAndWheelSpeeds)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1002,"Command":4,"Time":"2023-01-01 00:00:00","Items":{
        "MotionStatus":{"Roll":0.0,"Pitch":0.01,"Yaw":0.5,"OmegaZ":-0.3,"LinearX":0.4,
        "LinearY":0.1,"Height":0.4,"Payload":0.0,"RemainMile":5.0},
        "MotorStatus":{"Joint":[0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15],
        "LeftFrontHipX":0.0}}}})");
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, m20, s), dp::Report::kMotion);
  EXPECT_DOUBLE_EQ(s.linear_x, 0.4);
  EXPECT_DOUBLE_EQ(s.linear_y, 0.1);
  EXPECT_DOUBLE_EQ(s.angular_z, -0.3);
  EXPECT_DOUBLE_EQ(s.yaw, 0.5);
  EXPECT_FALSE(s.have_acceleration);
  ASSERT_EQ(s.joints.size(), 16u);
  EXPECT_TRUE(dp::is_wheel_joint(3));
  EXPECT_TRUE(dp::is_wheel_joint(15));
  EXPECT_FALSE(dp::is_wheel_joint(2));
}

TEST(M20Reports, DeviceStatusBatteries)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1002,"Command":5,"Time":"2023-01-01 00:00:00","Items":{
        "BatteryList":[{"Voltage":75.0,"BatteryLevel":90.0,"battery_temperature":25.0,
        "charge":false,"serial":"R"},{"Voltage":74.0,"BatteryLevel":88.0,
        "battery_temperature":26.0,"charge":false,"serial":"F"}],
        "BatteryStatus":{"VoltageLeft":74.0,"VoltageRight":75.0}}}})");
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, m20, s), dp::Report::kDevice);
  ASSERT_EQ(s.batteries.size(), 2u);
  EXPECT_DOUBLE_EQ(s.batteries[1].level, 88.0);
}

TEST(M20Reports, AbnormalStatus)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1002,"Command":3,"Time":"2023-01-01 00:00:00","Items":{
        "ErrorList":[{"errorCode":32770,"component":33},{"errorCode":33026,"component":1}]}}})");
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, m20, s), dp::Report::kAbnormal);
  ASSERT_EQ(s.faults.size(), 2u);
  EXPECT_EQ(s.faults[0].code, 0x8002);
  EXPECT_EQ(s.faults[0].severity, 4);
  EXPECT_EQ(s.faults[1].severity, 3);
  EXPECT_EQ(
    dp::faults_text(s.faults),
    "0x8002 Motor Over-temperature Protection [component 0x21] (ERROR), "
    "0x8102 Low Battery Warning [component 0x1] (WARN)");
  dp::apply_report(
    message(R"({"PatrolDevice":{"Type":1002,"Command":3,"Items":{"ErrorList":[]}}})"), m20, s);
  EXPECT_TRUE(s.faults.empty());
}

TEST(M20Models, Table)
{
  const auto * model = dp::find_model("m20");
  ASSERT_NE(model, nullptr);
  EXPECT_EQ(model->dialect, dp::Dialect::kLegacy);
  EXPECT_EQ(model->default_host, "10.21.31.103");
  EXPECT_EQ(model->default_transport, "tcp");
  EXPECT_EQ(dp::default_port(*model, "tcp"), 30001);
  EXPECT_EQ(dp::default_port(*model, "udp"), 30000);
  EXPECT_EQ(dp::default_port(*model, "tls"), 0);
  EXPECT_EQ(model->default_velocity_via, "topic");
  EXPECT_EQ(model->soft_estop, 2);
  EXPECT_EQ(dp::motion_state_text(2, model), "soft emergency stop");
  EXPECT_TRUE(model->send_rl_control);
  EXPECT_TRUE(model->wheel_speed_in_joints);
  EXPECT_TRUE(dp::model_matches(*model, ""));  // the M20 reports no Model
  EXPECT_EQ(model->joint_names.size(), 16u);
  EXPECT_EQ(dp::default_port(*dp::find_model("m20s"), "tls"), 30003);
}
