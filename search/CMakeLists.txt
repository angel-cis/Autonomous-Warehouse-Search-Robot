cmake_minimum_required(VERSION 3.8)
project(search)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Set C++17 standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(navigation REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)

# Message and TF packages shared by the tracker library and the nodes that
# handle camera data, so they all build against the same set.
set(perception_deps
  rclcpp
  sensor_msgs
  vision_msgs
  visualization_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# Tracking code shared by person_localizer and search_node. The include path
# is PUBLIC, so anything that links person_tracker gets include/ as well.
# Position-independent code lets this static library go into shared libraries
# as well as executables.
add_library(person_tracker STATIC src/person_tracker.cpp)

set_target_properties(person_tracker PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(person_tracker PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

ament_target_dependencies(person_tracker ${perception_deps})

# Standalone navigation smoke test: drives two test waypoints, no perception.
add_executable(warehouse_navigation
  src/warehouse_nav.cpp
)

ament_target_dependencies(warehouse_navigation
  rclcpp
  rclcpp_action
  geometry_msgs
  navigation
  tf2
  tf2_ros
)

# install(TARGETS warehouse_navigation
#   search_node
#   DESTINATION lib/${PROJECT_NAME})

add_executable(person_localizer src/person_localizer.cpp)
# target_include_directories(person_localizer PRIVATE include) DELETE IF NOT NEEDED
ament_target_dependencies(person_localizer
  ${perception_deps}
  std_srvs
)
target_link_libraries(person_localizer person_tracker)

# install(TARGETS person_localizer
#   DESTINATION lib/${PROJECT_NAME})

add_executable(search_node src/search_node.cpp)
# target_include_directories(search_node PRIVATE include) DELETE IF NOT NEEDED
ament_target_dependencies(search_node
  ${perception_deps}
  rclcpp_action
  navigation
  nav_msgs
  nav2_msgs
)

target_link_libraries(search_node person_tracker)

# Link against the navigator target if it exists, otherwise print an error message
if(TARGET navigation::navigator) 
  target_link_libraries(search_node navigation::navigator)
elseif(TARGET navigator)
  target_link_libraries(search_node navigator)
else()
  message(FATAL_ERROR "Neither 'navigation::navigator' nor 'navigator' target found. Please ensure the navigation package is built and available.")
endif()

# Install
# install(TARGETS search_node
#   DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch)
install(TARGETS
  warehouse_navigation
  person_localizer
  search_node
  DESTINATION lib/${PROJECT_NAME}/
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
  install(DIRECTORY config
    DESTINATION share/${PROJECT_NAME}/
  )
endif()

if(BUILD_TESTING)
  enable_testing()
  # core.hpp is header-only and has no ROS includes, so the test needs only
  # the include path and no ament dependencies.
  add_executable(search_core_test test/test_core.cpp)
  target_include_directories(search_core_test PRIVATE include)
  add_test(NAME search_core_geometry_and_association COMMAND search_core_test)
endif()

ament_export_include_directories(include)
ament_package()
