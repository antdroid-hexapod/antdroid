cmake_minimum_required(VERSION 3.8)
project(antdroid_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(msg_files
  "msg/Gait.msg"
  "msg/Balance.msg"
  "msg/PoseCommand.msg"
  "msg/MoveLeg.msg"
  "msg/CalibrateServo.msg"
  "msg/ServoTargets.msg"
  "msg/HexapodStatus.msg"
)

set(srv_files
  "srv/SetServoPower.srv"
  "srv/CalibrationControl.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
