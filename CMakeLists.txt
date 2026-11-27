cmake_minimum_required(VERSION 3.16)
project(robot4ws_gazebo_plugins)
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ----------------------------------------------------------------------------
# Dependencies
# ----------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robot4ws_msgs REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)

find_package(gz-sim REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# ----------------------------------------------------------------------------
# Include paths
# ----------------------------------------------------------------------------
include_directories(
  include
)

# ----------------------------------------------------------------------------
# Build your plugins
# ----------------------------------------------------------------------------
add_library(JointsControllerPlugin SHARED
  src/JointsControllerPlugin.cc
)

add_library(JointsControllerPluginDynamixel SHARED
  src/JointsControllerPluginDynamixel.cc
)

set(COMMON_DEPENDENCIES
  gz-sim::gz-sim
  ament_index_cpp::ament_index_cpp
)

target_link_libraries(JointsControllerPlugin
  PRIVATE
    ${COMMON_DEPENDENCIES}
    gz-transport::gz-transport
    gz-msgs::gz-msgs
    yaml-cpp
)

target_link_libraries(JointsControllerPluginDynamixel
  PRIVATE
    ${COMMON_DEPENDENCIES}
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
    ${robot4ws_msgs_TARGETS}
    ${rosidl_typesupport_cpp_TARGETS}
    ${rosidl_typesupport_introspection_cpp_TARGETS}
    yaml-cpp
)

# ----------------------------------------------------------------------------
# Install
# ----------------------------------------------------------------------------
install(
  TARGETS JointsControllerPlugin
  LIBRARY DESTINATION lib
)

install(
  TARGETS JointsControllerPluginDynamixel
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include/
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# ----------------------------------------------------------------------------
# Export
# ----------------------------------------------------------------------------
ament_package()
