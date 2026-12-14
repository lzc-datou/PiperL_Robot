cmake_minimum_required(VERSION 3.16)
project(piper_servo_tracking)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/VisionMotion.srv" "srv/PlanJointTarget.srv" "srv/JointPlanCommand.srv"
  "srv/SelectGamepadControl.srv" "srv/SelectGamepadTcp.srv" "srv/GamepadCalibrationReturn.srv" "msg/GamepadInput.msg"
  "srv/GamepadTeachReturn.srv" "srv/SetGamepadStep.srv" "srv/SelectGamepadFrame.srv"
  "srv/ExecutePreparedPlan.srv"
  "srv/SelectVisualTarget.srv" "msg/ArucoMarker.msg" "msg/ArucoFrame.msg"
  "msg/SimTrackingFrame.msg" "msg/SimTrackingResult.msg"
  DEPENDENCIES std_msgs trajectory_msgs geometry_msgs)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(moveit_ros_visualization REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
ament_python_install_package(servo_tracking PACKAGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
find_package(moveit_core REQUIRED)
find_package(pybind11 REQUIRED)
pybind11_add_module(_piper_clearance NO_EXTRAS connector_distance.cpp)
target_link_libraries(_piper_clearance PRIVATE moveit_core::moveit_collision_detection_fcl)
target_compile_options(_piper_clearance PRIVATE -O2)
install(TARGETS _piper_clearance LIBRARY DESTINATION ${PYTHON_INSTALL_DIR})
add_library(piper_servo_panel SHARED rviz_panel/panel.cpp rviz_panel/panel.hpp
  rviz_panel/workspace_display.cpp rviz_panel/target_ghost_display.cpp rviz_panel/sim_tracking_display.cpp
  "${CMAKE_CURRENT_SOURCE_DIR}/../common/rviz_theme.qrc")
ament_target_dependencies(piper_servo_panel rclcpp rviz_common rviz_default_plugins pluginlib std_msgs std_srvs geometry_msgs visualization_msgs)
target_link_libraries(piper_servo_panel Qt5::Widgets
  moveit_ros_visualization::moveit_robot_state_rviz_plugin_core)
rosidl_get_typesupport_target(servo_panel_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(piper_servo_panel "${servo_panel_typesupport}")
if(rviz_common_VERSION VERSION_EQUAL "14.1.23")
  target_compile_definitions(piper_servo_panel PRIVATE PIPER_RVIZ_NANOSECOND_DELTA)
endif()
pluginlib_export_plugin_description_file(rviz_common rviz_panel/plugins.xml)
install(TARGETS piper_servo_panel LIBRARY DESTINATION lib)
install(PROGRAMS bin/servo_backend bin/servo_guard bin/gamepad_backend
  "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/gamepad_control/bin/gamepad_input"
  DESTINATION lib/${PROJECT_NAME})
install(FILES task.launch.py DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/gamepad_control/config/config.yaml"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/gamepad_control/config/flydigi_direwolf2.yaml"
  DESTINATION share/${PROJECT_NAME}/config/gamepad)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
