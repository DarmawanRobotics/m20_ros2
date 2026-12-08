cmake_minimum_required(VERSION 3.5)
project(drdds)

# The DEEP Robotics drdds messages m20_driver needs for velocity_via nav_cmd (/NAV_CMD,
# drdds/msg/NavCmd), rebuilt from the layouts the Lynx M20 Software Development Guide V1.3.1-0
# prints (section 2.3.1). Package, message and field names match the robot's (DDS type names).
#
# Off by default: CI and computers without /NAV_CMD build nothing here, and a robot that has
# its own drdds keeps using it. Build the messages where the robot's drdds is not installed:
#   colcon build --cmake-args -DM20_BUILD_DRDDS=ON
option(M20_BUILD_DRDDS "Build the drdds messages for velocity_via nav_cmd" OFF)

find_package(ament_cmake REQUIRED)

if(NOT M20_BUILD_DRDDS)
  message(STATUS "drdds: messages not built (M20_BUILD_DRDDS=OFF): velocity_via nav_cmd uses "
    "the robot's own drdds, if any")
  # no messages, no Python module, no libraries: the robot's drdds in an underlay stays the one
  # Python and the type support load
  ament_package()
  return()
endif()

find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Timestamp.msg"
  "msg/MetaType.msg"
  "msg/NavCmdValue.msg"
  "msg/NavCmd.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
