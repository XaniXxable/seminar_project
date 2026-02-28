cmake_minimum_required(VERSION 3.8)
project(valhalla_wayfarer)

# Ensure modern policy behavior (fixes IN_LIST errors with older defaults)
if(POLICY CMP0057)
  cmake_policy(SET CMP0057 NEW)
endif()
if(POLICY CMP0012)
  cmake_policy(SET CMP0012 NEW)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ros2_valhalla_msg REQUIRED)

# nlohmann json (system package)
find_package(nlohmann_json REQUIRED)
if (TARGET nlohmann_json::nlohmann_json)
  set(NLOHMANN_JSON_TARGET nlohmann_json::nlohmann_json)
elseif (TARGET nlohmann_json)
  set(NLOHMANN_JSON_TARGET nlohmann_json)
else()
  message(FATAL_ERROR "nlohmann_json found but no known CMake target was exported.")
endif()

# CPR vendored, use system curl to avoid meson/libpsl
set(CPR_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(CPR_BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(CPR_USE_SYSTEM_CURL ON CACHE BOOL "" FORCE)
add_subdirectory(third_party/cpr)

# Include directories
include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_executable(valhalla_wayfarer_node
  src/main.cpp
  src/wayfarer_node.cpp
  src/valhalla_client.cpp
  src/polyline_decode.cpp
  src/certainty_model.cpp
  src/filters.cpp
  src/thread_pool.cpp
  src/http_client.cpp
)

ament_target_dependencies(valhalla_wayfarer_node
  rclcpp
  rclcpp_action
  std_msgs
  ros2_valhalla_msg
)

target_link_libraries(valhalla_wayfarer_node
  cpr::cpr
  ${NLOHMANN_JSON_TARGET}
)

install(TARGETS valhalla_wayfarer_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
