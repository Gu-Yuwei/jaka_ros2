cmake_minimum_required(VERSION 3.8)
project(jaka_driver)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(jaka_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(jaka_driver src/jaka_driver.cpp src/command_client.cpp
  src/trajectory_server.cpp src/controller_status.cpp src/trajectory.cpp)
ament_target_dependencies(jaka_driver rclcpp rclcpp_action std_srvs geometry_msgs
  sensor_msgs jaka_msgs action_msgs control_msgs trajectory_msgs)
target_include_directories(jaka_driver SYSTEM PRIVATE include)
target_link_libraries(jaka_driver nlohmann_json::nlohmann_json)

foreach(example client servoj_demo)
  add_executable(${example} src/${example}.cpp)
  ament_target_dependencies(${example} rclcpp jaka_msgs)
endforeach()

install(TARGETS jaka_driver client servoj_demo DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.launch.py")
ament_package()
