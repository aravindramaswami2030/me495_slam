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
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_srvs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/InitialPose.srv"
  "srv/Control.srv"
)
ament_export_dependencies(rosidl_default_runtime)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(turtle_control src/turtle_control.cpp)
target_link_libraries(turtle_control PUBLIC
  rclcpp::rclcpp
  turtlelib::turtlelib
  ${geometry_msgs_TARGETS}
  ${nuturtlebot_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${builtin_interfaces_TARGETS}

)

add_executable(odometry src/odometry.cpp)
target_link_libraries(odometry PUBLIC
  rclcpp::rclcpp
  turtlelib::turtlelib
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${cpp_typesupport_target}
)

add_executable(circle src/circle.cpp)
target_link_libraries(circle PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${cpp_typesupport_target}
)

# Install folders.
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

install(TARGETS
  turtle_control
  circle
  odometry
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(catch_ros2 REQUIRED)
  include(CTest)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # catch_ros2 integration test code
  # turtle_control_test
  add_executable(turtle_control_test
    tests/turtle_control_test.cpp
  )
  target_link_libraries(turtle_control_test
    catch_ros2::catch_ros2_with_node_main
    rclcpp::rclcpp
    turtlelib::turtlelib
    tf2::tf2
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
    ${geometry_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${nuturtlebot_msgs_TARGETS}
  )

  # turtle_odom_test
  add_executable(turtle_odom_test
    tests/turtle_odom_test.cpp
  )
  target_link_libraries(turtle_odom_test
    catch_ros2::catch_ros2_with_node_main
    rclcpp::rclcpp
    turtlelib::turtlelib
    tf2::tf2
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
    ${geometry_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${nuturtlebot_msgs_TARGETS}
    ${cpp_typesupport_target}
  )

  # turtle_circle test
  add_executable(turtle_circle_test
    tests/turtle_circle_test.cpp
  )
  target_link_libraries(turtle_circle_test
    catch_ros2::catch_ros2_with_node_main
    rclcpp::rclcpp
    ${geometry_msgs_TARGETS}
  )
  # install the targets and launch files
  install(TARGETS
    turtle_control_test
    turtle_odom_test
    turtle_circle_test
    DESTINATION lib/${PROJECT_NAME}
  )
  install(FILES
    tests/turtle_control_test.launch.xml
    tests/turtle_odom_test.launch.xml
    tests/turtle_circle_test.launch.xml
    DESTINATION share/${PROJECT_NAME}
  )
  catch_ros2_add_integration_test(turtle_control_test.launch.xml
    LAUNCH_FILE turtle_control_test.launch.xml
  )
  catch_ros2_add_integration_test(turtle_odom_test.launch.xml
    LAUNCH_FILE turtle_odom_test.launch.xml
  )
  catch_ros2_add_integration_test(turtle_circle_test.launch.xml
    LAUNCH_FILE turtle_circle_test.launch.xml
  )



endif()

ament_package()
