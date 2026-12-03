cmake_minimum_required(VERSION 3.16)
project(ros2_zenoh_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The wire/qos test is dependency-free, so it can be built on machines without
# ROS 2 or Zenoh. Use -DBRIDGE_WIRE_ONLY=ON to skip the full node entirely.
option(BRIDGE_WIRE_ONLY "Build only the pure wire/qos test (no ROS 2/Zenoh)" OFF)

enable_testing()

add_executable(wire_test
  tests/wire_test.cpp
  src/wire.cpp
)
target_include_directories(wire_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(wire_test PRIVATE cxx_std_17)
add_test(NAME wire_test COMMAND wire_test)

if(BRIDGE_WIRE_ONLY)
  message(STATUS "BRIDGE_WIRE_ONLY=ON: skipping the ROS 2/Zenoh bridge node")
  return()
endif()

# Full bridge node. Mirrors the reference implementation's dependency discovery.
find_package(rclcpp REQUIRED)
find_package(zenohc REQUIRED)
find_package(zenohcxx REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

# Upstream yaml-cpp exports `yaml-cpp::yaml-cpp`; the Debian/Ubuntu package
# exports the un-namespaced `yaml-cpp`. Accept either.
if(TARGET yaml-cpp::yaml-cpp)
  set(R2R_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(R2R_YAML_CPP_TARGET yaml-cpp)
endif()

add_executable(ros2_zenoh_bridge_node
  src/main.cpp
  src/bridge_node.cpp
  src/route.cpp
  src/wire.cpp
  src/egress.cpp
  src/ingress.cpp
)
target_include_directories(ros2_zenoh_bridge_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(ros2_zenoh_bridge_node PRIVATE cxx_std_17)
target_link_libraries(ros2_zenoh_bridge_node PRIVATE
  rclcpp::rclcpp
  zenohcxx::zenohc
  ${R2R_YAML_CPP_TARGET}
  Threads::Threads
)

install(TARGETS ros2_zenoh_bridge_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(FILES config/bridge.yaml.example
  DESTINATION share/${PROJECT_NAME}/config
)
