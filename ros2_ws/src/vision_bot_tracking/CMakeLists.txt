cmake_minimum_required(VERSION 3.8)
project(vision_bot_tracking)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(Eigen3 REQUIRED)

# Detection and geometry, no ROS dependencies: unit tested on their own.
add_library(tracking_core SHARED src/detect.cpp src/geometry.cpp src/drone_filter.cpp)
target_include_directories(tracking_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(tracking_core ${OpenCV_LIBS} Eigen3::Eigen)

find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(vision_bot_interfaces REQUIRED)

# drone_detector: a component, and an executable with its own main so a node
# that cannot start exits with status 1.
add_library(detector_component SHARED src/detector_node.cpp)
target_link_libraries(detector_component tracking_core)
ament_target_dependencies(detector_component rclcpp rclcpp_components sensor_msgs
  geometry_msgs cv_bridge tf2_ros tf2_eigen vision_bot_interfaces)
rclcpp_components_register_nodes(detector_component "vision_bot_tracking::DroneDetector")
add_executable(drone_detector src/detector_main.cpp)
target_link_libraries(drone_detector detector_component)
ament_target_dependencies(drone_detector rclcpp)
install(TARGETS drone_detector DESTINATION lib/${PROJECT_NAME})

# drone_tracker, built the same way.
add_library(tracker_component SHARED src/tracker_node.cpp)
target_link_libraries(tracker_component tracking_core)
ament_target_dependencies(tracker_component rclcpp rclcpp_components vision_bot_interfaces)
rclcpp_components_register_nodes(tracker_component "vision_bot_tracking::DroneTracker")
add_executable(drone_tracker src/tracker_main.cpp)
target_link_libraries(drone_tracker tracker_component)
ament_target_dependencies(drone_tracker rclcpp)
install(TARGETS drone_tracker DESTINATION lib/${PROJECT_NAME})

install(TARGETS tracking_core detector_component tracker_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(nlohmann_json REQUIRED)
  ament_add_gtest(test_detect test/test_detect.cpp)
  target_link_libraries(test_detect tracking_core nlohmann_json::nlohmann_json)
  target_compile_definitions(test_detect PRIVATE
    FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures")
  ament_add_gtest(test_geometry test/test_geometry.cpp)
  target_link_libraries(test_geometry tracking_core)
  ament_add_gtest(test_drone_filter test/test_drone_filter.cpp TIMEOUT 120)
  target_link_libraries(test_drone_filter tracking_core)

  # The nodes over ROS.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_detector_node.py TIMEOUT 120)
  add_launch_test(test/test_tracker_node.py TIMEOUT 120)
endif()

ament_package()
