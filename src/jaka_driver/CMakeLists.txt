cmake_minimum_required(VERSION 3.8)
project(jaka_driver)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(jaka_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Optionally find additional dependencies
# find_package(Boost REQUIRED)

# Declare ROS 2 message and service dependencies
find_package(rosidl_default_generators REQUIRED)

# Declare executable targets
add_executable(jaka_driver src/jaka_driver.cpp src/trajectory_server.cpp src/controller_status.cpp src/trajectory.cpp)
add_executable(client src/client.cpp)

# Link libraries
ament_target_dependencies(jaka_driver
  rclcpp_action
  trajectory_msgs
  rclcpp
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  jaka_msgs
  action_msgs
  control_msgs
)
ament_target_dependencies(client
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  jaka_msgs
  action_msgs
  control_msgs
)

# The SDK 2.3.4 headers are shared by the two Linux builds.
if(CMAKE_LIBRARY_ARCHITECTURE STREQUAL "aarch64-linux-gnu")
  set(sdk_library "${CMAKE_CURRENT_SOURCE_DIR}/lib/aarch64-linux-gnu/libjakaAPI.so")
elseif(CMAKE_LIBRARY_ARCHITECTURE STREQUAL "x86_64-linux-gnu")
  set(sdk_library "${CMAKE_CURRENT_SOURCE_DIR}/lib/libjakaAPI.so")
else()
  message(FATAL_ERROR "Unsupported JAKA SDK target: ${CMAKE_LIBRARY_ARCHITECTURE}")
endif()

foreach(target jaka_driver client)
  target_include_directories(${target} PRIVATE include)
  target_link_libraries(${target} "${sdk_library}")
endforeach()
target_link_libraries(jaka_driver nlohmann_json::nlohmann_json)

# Keep the SDK private to this package, including in merged installs.
set_target_properties(jaka_driver client PROPERTIES
  INSTALL_RPATH "$ORIGIN"
)
install(FILES "${sdk_library}"
  DESTINATION lib/${PROJECT_NAME}
)

# Install executables
install(TARGETS
  jaka_driver
  client
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
