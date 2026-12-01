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

install(TARGETS warehouse_navigation
  DESTINATION lib/${PROJECT_NAME})

add_executable(person_localizer src/person_localizer.cpp)
target_include_directories(person_localizer PRIVATE include)
ament_target_dependencies(person_localizer
  rclcpp
  sensor_msgs
  vision_msgs
  visualization_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(TARGETS person_localizer
  DESTINATION lib/${PROJECT_NAME})

find_package(rclcpp_action REQUIRED)
find_package(navigation REQUIRED)
find_package(geometry_msgs REQUIRED)
add_executable(search_node src/search_node.cpp)
target_include_directories(search_node PRIVATE include)
ament_target_dependencies(search_node
  rclcpp
  rclcpp_action
  navigation
  nav2_msgs
  sensor_msgs
  vision_msgs
  visualization_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# Link against the navigator target if it exists, otherwise print an error message
if(TARGET navigator) 
  target_link_libraries(search_node navigator)
elseif(TARGET navigation::navigator) 
  target_link_libraries(search_node navigation::navigator)
else()
  message(FATAL_ERROR "MRTP navigation package found, but its exported navigator target is missing. Build MRTP/src/navigation and source the overlay before building this package.")
endif()

# Install
install(TARGETS search_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(search_core_test test/test_core.cpp)
  target_include_directories(search_core_test PRIVATE include)
  add_test(NAME search_core_geometry_and_association COMMAND search_core_test)
endif()

ament_export_include_directories(include)
ament_package()
