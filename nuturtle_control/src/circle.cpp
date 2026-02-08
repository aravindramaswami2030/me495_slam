/// \file
/// \brief Publishes control inputs to drive the robot in a circle (cw or ccw)
///
/// @section PARAMETERS:
///   frequency (double): frequency to send control inputs. Default is 100 hz
///
/// @section PUBLISHES:
///   cmd_vel (geometry_msgs::msg::Twist): twist for the robot to execute
///  
/// @section SERVERS:
///   control (nuturtle_control::srv::Control): Robot will execute a circle at the given radius and speed
///   reverse (std_srvs::srv::Empty): Reverse the direction of travel along the circle 
///   stop (std_srvs::srv::Empty): Stop the robot at the current position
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
  /// \brief Constructs the Circle Node
  ///
  /// Initializes ROS parameters, publishers and services
  Circle()
  : Node("circle")
  {
    // ros parameters
    frequency = declare_parameter("frequency", 100.0);
    // setup timers
    timer_ = create_timer(1.0s / frequency, std::bind(&Circle::timer_callback, this));
    // setup publishers
    vel_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    // setup services
    control_srv_ = create_service<nuturtle_control::srv::Control>("control",
      std::bind(&Circle::control_callback, this, std::placeholders::_1, std::placeholders::_2));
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
    robot_twist.linear.x = ((request->velocity) * (request->radius));
    robot_twist.angular.z = request->velocity;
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
    vel_publisher_->publish(robot_twist);
  }


};
/// \brief Entry point for the Circle ROS2 node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Circle>());
  rclcpp::shutdown();
  return 0;
}
