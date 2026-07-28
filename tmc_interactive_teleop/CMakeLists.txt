cmake_minimum_required(VERSION 3.5)
project(tmc_interactive_teleop)

find_package(ament_cmake REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(tmc_interactive_teleop_msgs REQUIRED)
find_package(tmc_utils REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread)

add_library(interactive_teleop SHARED
  src/interactive_teleop.cpp
  src/plugin_loader.cpp)

ament_target_dependencies(interactive_teleop
  sensor_msgs
  visualization_msgs
  tmc_interactive_teleop_msgs
  geometry_msgs
  interactive_markers
  std_msgs
  pluginlib
  rclcpp
  rcl_interfaces
  realtime_tools
  tmc_utils
  Boost
)

target_include_directories(interactive_teleop
  PUBLIC include)


add_executable(interactive_teleop_node
  src/interactive_teleop_node.cpp
  src/interactive_teleop_node_main.cpp
)

target_include_directories(interactive_teleop_node
  PUBLIC include)

target_link_libraries(interactive_teleop_node
  interactive_teleop )

install(
  TARGETS
  interactive_teleop_node
  interactive_teleop
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  pluginlib_export_plugin_description_file(tmc_interactive_teleop test/interactive_teleop_plugins_test.xml)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  add_library(interactive_teleop_plugins_test SHARED
    test/plugins/interactive_teleop_plugins-test.cpp
    test/plugins/marker_control-test.cpp
    test/plugins/joystick_control-test.cpp
    test/plugins/one_time_control-test.cpp
  )

  ament_target_dependencies(interactive_teleop_plugins_test
    interactive_markers
    std_msgs
    pluginlib
    rclcpp
    realtime_tools
  )

  target_include_directories(interactive_teleop_plugins_test PUBLIC include)

  # interactive_teleop_node-test
  ament_add_gtest_executable(interactive_teleop_node_test test/interactive_teleop_node-test.cpp)
  target_link_libraries(interactive_teleop_node_test interactive_teleop interactive_teleop_plugins_test)
  target_include_directories(interactive_teleop_node_test PUBLIC include test/plugins )

  ament_add_pytest_test(interactive_teleop_node_test_py "test/interactive_teleop_node-test.py"
    PYTHON_EXECUTABLE "${_PYTHON_EXECUTABLE}"
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
  )

  # interactive_teleop_test
  ament_add_gtest(interactive_teleop_test test/interactive_teleop-test.cpp
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
  )
  target_link_libraries(interactive_teleop_test interactive_teleop  interactive_teleop_plugins_test)
  target_include_directories(interactive_teleop_test PUBLIC include test/plugins)

  # plugin_loader_test
  ament_add_gtest(plugin_loader_test test/plugin_loader-test.cpp
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
  )
  target_link_libraries(plugin_loader_test interactive_teleop interactive_teleop_plugins_test)
  target_include_directories(plugin_loader_test PUBLIC include test/plugins)

  # xml_property_parser_test
  ament_add_gtest(xml_property_parser_test
    test/xml_property_parser-test.cpp
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}/test )
  target_include_directories(xml_property_parser_test PUBLIC include)

  install(
    TARGETS
    interactive_teleop_plugins_test
    interactive_teleop_node_test
    RUNTIME DESTINATION bin
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
  )

endif()

ament_export_dependencies(
  sensor_msgs
  visualization_msgs
  tmc_interactive_teleop_msgs
  geometry_msgs
  interactive_markers
  std_msgs
  pluginlib
  rclcpp
  rcl_interfaces
  Boost
)

ament_export_include_directories(
  include
)
ament_export_libraries(interactive_teleop)
ament_package()
