cmake_minimum_required(VERSION 3.8)
project(m20_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# velocity_via: topic publishes cmd_vel on the robot's /NAV_CMD (drdds/msg/NavCmd): the M20's
# only real-unit velocity input, so on by default. Off (velocity_via axis only, no drdds):
# colcon build --cmake-args -DWITH_DRDDS=OFF, with DEEP_WITHOUT_DRDDS=1 in the environment (it
# drops the drdds dependency from package.xml).
option(WITH_DRDDS "Build the /NAV_CMD (drdds/msg/NavCmd) velocity path" ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(nlohmann_json 3 REQUIRED)
find_package(Threads REQUIRED)

# The DEEP Robotics protocol, free of ROS (from s10_ros2 / m20s_ros2, adapted for the M20).
add_library(deep_protocol STATIC
  src/deep_protocol/client.cpp
  src/deep_protocol/frame.cpp
  src/deep_protocol/messages.cpp
  src/deep_protocol/model.cpp
  src/deep_protocol/motion.cpp
  src/deep_protocol/state.cpp
  src/deep_protocol/transport.cpp)
target_include_directories(deep_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(deep_protocol PUBLIC
  nlohmann_json::nlohmann_json OpenSSL::SSL OpenSSL::Crypto Threads::Threads)
set_target_properties(deep_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(m20_driver_node src/driver_node.cpp)
target_compile_definitions(m20_driver_node PRIVATE DEEP_DEFAULT_MODEL="m20")
target_link_libraries(m20_driver_node deep_protocol)
ament_target_dependencies(m20_driver_node
  rclcpp std_msgs std_srvs geometry_msgs nav_msgs sensor_msgs diagnostic_msgs tf2_ros)
if(WITH_DRDDS)
  find_package(drdds REQUIRED)
  target_compile_definitions(m20_driver_node PRIVATE DEEP_WITH_DRDDS=1)
  ament_target_dependencies(m20_driver_node drdds)
  message(STATUS "m20_driver: velocity_via topic available (drdds)")
endif()

install(TARGETS m20_driver_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_deep_protocol
    test/test_frame.cpp
    test/test_messages.cpp
    test/test_motion.cpp
    test/test_client.cpp
    TIMEOUT 120)
  target_link_libraries(test_deep_protocol deep_protocol)

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
