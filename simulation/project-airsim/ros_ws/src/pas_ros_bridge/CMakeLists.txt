cmake_minimum_required(VERSION 3.16)
project(pas_ros_bridge LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# Project AirSim C++ client (static lib + headers, incl. its msgpack and
# nlohmann-json copies), installed by the project-airsim image.
set(_pas_root "$ENV{PROJECT_AIRSIM_CLIENT_ROOT}")
if(NOT _pas_root)
  set(_pas_root "/opt/projectairsim")
endif()
find_package(ProjectAirSimCppClient REQUIRED CONFIG
  HINTS "${_pas_root}/lib/cmake/ProjectAirSimCppClient")

# Pure conversion/decoding code: no rclcpp node, no network — unit-tested.
add_library(pas_bridge_core STATIC
  src/conversions.cpp
  src/decode.cpp
)
target_include_directories(pas_bridge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
# Only the client's header-only deps (msgpack, nlohmann-json) are needed here;
# take its include dir + compile definitions without linking the client lib.
target_include_directories(pas_bridge_core SYSTEM PUBLIC "${ProjectAirSimCppClient_INCLUDE_DIR}")
target_compile_definitions(pas_bridge_core PUBLIC MSGPACK_NO_BOOST)
target_link_libraries(pas_bridge_core PUBLIC
  ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS})

add_executable(pas_ros_bridge src/bridge_main.cpp)
target_link_libraries(pas_ros_bridge
  pas_bridge_core ProjectAirSim::Client
  rclcpp::rclcpp ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${rosgraph_msgs_TARGETS} ${diagnostic_msgs_TARGETS})

add_executable(pas_scene_loader src/scene_loader_main.cpp)
target_link_libraries(pas_scene_loader ProjectAirSim::Client)

install(TARGETS pas_ros_bridge pas_scene_loader
  RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions pas_bridge_core)
  ament_add_gtest(test_decode test/test_decode.cpp)
  target_link_libraries(test_decode pas_bridge_core)
endif()

ament_package()
