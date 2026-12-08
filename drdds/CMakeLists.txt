cmake_minimum_required(VERSION 3.8)
project(drdds)

# The robot's own message package, rebuilt from the layouts the Lynx M20 Software Development
# Guide V1.3.1-0 prints (section 2.3.1, /NAV_CMD): only what the driver needs for velocity_via
# topic, the M20 driver's default.
# Package, message and field names must match the robot's exactly (DDS type names).
# Skip this package (colcon build --packages-skip drdds) where the robot's drdds is installed.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Timestamp.msg"
  "msg/MetaType.msg"
  "msg/NavCmdValue.msg"
  "msg/NavCmd.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
