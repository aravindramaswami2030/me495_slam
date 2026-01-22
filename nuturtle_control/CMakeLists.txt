cmake_minimum_required(VERSION 3.20)
project(nuturtle_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 23)

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nuturtlebot_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(turtlelib REQUIRED)

add_executable(turtle_control_node src/turtle_control.cpp)
target_link_libraries(turtle_control_node PUBLIC
  rclcpp::rclcpp
  turtlelib::turtlelib
  ${geometry_msgs_TARGETS}
  ${nuturtlebot_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
)

add_executable(circle_node src/circle.cpp)
target_link_libraries(circle_node PUBLIC
  rclcpp::rclcpp
  turtlelib::turtlelib
  ${geometry_msgs_TARGETS}
  ${nuturtlebot_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
)

add_executable(odometry_node src/odometry.cpp)
target_link_libraries(odometry_node PUBLIC
  rclcpp::rclcpp
  turtlelib::turtlelib
  ${geometry_msgs_TARGETS}
  ${nuturtlebot_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
)

# Install folders.
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

install(TARGETS
  turtle_control_node
  circle_node
  odometry_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
