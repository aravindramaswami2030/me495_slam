cmake_minimum_required(VERSION 3.20)
project(nuslam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(Armadillo REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(turtlelib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(ekf_slam src/ekf_slam.cpp)
target_link_libraries(ekf_slam PUBLIC
  rclcpp::rclcpp
  turtlelib::turtlelib
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${ARMADILLO_LIBRARIES}
  ${visualization_msgs_TARGETS}
)

add_executable(landmarks src/landmarks.cpp)
target_link_libraries(landmarks PUBLIC
  rclcpp::rclcpp
  turtlelib::turtlelib
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${ARMADILLO_LIBRARIES}
  ${visualization_msgs_TARGETS}
)


# Install folders.
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

install(TARGETS
  ekf_slam
  landmarks
  DESTINATION lib/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(Catch2 3 REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  add_executable(test_circle_fit tests/circle_tests.cpp)
  target_link_libraries(test_circle_fit Catch2::Catch2WithMain turtlelib::turtlelib)

  # register the test with CTest, telling it what executable to run
  add_test(NAME test_circle_fit COMMAND test_circle_fit)
endif()

ament_package()
