/// \file
/// \brief Sets up simulator for turtlebot3_burger robot
///
/// PARAMETERS:
///   rate (double): Simulation update rate in Hz, default is 100.0 hz
///   x0 (double): Initial x position of the robot in the world frame, default is 0.0
///   y0 (double): Initial y position of the robot in the world frame, default is 0.0
///   theta0 (double): Initial orientation of the robot in radians, default is 0.0
///   arena_x (double): Length of the arena in the x-direction, default is 5.0
///   arena_y (double): Length of the arena in the y-direction, default is 5.0
///   obstacles.x (std::vector<double>): x positions of circular obstacles in the world frame
///   obstacles.y (std::vector<double>): y positions of circular obstacles in the world frame
///   obstacles.r (double): Radius of circular obstacle (all must be the same)
///
/// PUBLISHES:
///   ~/timestep (std_msgs::msg::UInt64): Current simulation timestep
///   ~/real_walls (visualization_msgs::msg::MarkerArray): Visualization of arena walls
///   ~/real_obstacles (visualization_msgs::msg::MarkerArray): Visualization of obstacles

/// SERVERS:
///   ~/reset (std_srvs::srv::Empty): Resets the simulator to its initial state
///

#include <chrono>
#include <memory>
#include <string>
#include <format>
#include <vector>
#include <stdexcept>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nuturtle_control/srv/control.hpp"
#include "std_srvs/srv/empty.hpp"

using namespace std::chrono_literals;

class Circle : public rclcpp::Node
{
public:
  /// \brief Constructs the NuSimulator node
  ///
  /// Initializes ROS parameters, publishers, services, timers, and TF broadcasters.
  /// Publishes the arena walls and obstacles upon startup.
  /// Sets the initial pose of the robot.
  Circle()
  : Node("circle")
  {
    // ros parameters
    frequency = declare_parameter("frequency", 100.0);
    // setup timers
    timer_ = create_timer(1.0ms / frequency, std::bind(&Circle::timer_callback, this));
    // setup publishers
    vel_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    // setup services
    control_srv_ = create_service<nuturtle_control::srv::Control>("control",
      std::bind(&Circle::control_callback,this,std::placeholders::_1,std::placeholders::_2));
    reverse_srv_ = create_service<std_srvs::srv::Empty>("reverse",
        std::bind(&Circle::reverse_callback, this, std::placeholders::_1,
      std::placeholders::_2));
    stop_srv_ = create_service<std_srvs::srv::Empty>("stop",
        std::bind(&Circle::stop_callback, this, std::placeholders::_1,
      std::placeholders::_2));
  }

private:
  double frequency;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_publisher_;
  rclcpp::Service<nuturtle_control::srv::Control>::SharedPtr control_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reverse_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr stop_srv_;
  geometry_msgs::msg::Twist robot_twist;

  void control_callback(
    const std::shared_ptr<nuturtle_control::srv::Control::Request> request, 
    std::shared_ptr<nuturtle_control::srv::Control::Response>)
  {
    robot_twist.linear.x = ((request -> velocity) * (request -> radius));
    robot_twist.angular.z = request -> velocity;
  }

  void reverse_callback(
    const std::shared_ptr<std_srvs::srv::Empty::Request>,
    std::shared_ptr<std_srvs::srv::Empty::Response>) 
  {
    robot_twist.linear.x *= -1;
    robot_twist.angular.z *= -1;
  }

  void stop_callback(
    const std::shared_ptr<std_srvs::srv::Empty::Request>,
    std::shared_ptr<std_srvs::srv::Empty::Response>) 
  {
    robot_twist.linear.x = 0.0;
    robot_twist.angular.z = 0.0;
  }

  void timer_callback()
  {
    vel_publisher_ -> publish(robot_twist);
  }


};
/// \brief Entry point for the NuSimulator ROS2 node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Circle>());
  rclcpp::shutdown();
  return 0;
}
