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
#include <algorithm>
#include "rclcpp/rclcpp.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nuturtlebot_msgs/msg/wheel_commands.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nuturtlebot_msgs/msg/sensor_data.hpp"
#include "turtlelib/diff_drive.hpp"
#include "turtlelib/se2d.hpp"

using namespace std::chrono_literals;

class TurtleControl : public rclcpp::Node
{
public:
  /// \brief Constructs the NuSimulator node
  ///
  /// Initializes ROS parameters, publishers, services, timers, and TF broadcasters.
  /// Publishes the arena walls and obstacles upon startup.
  /// Sets the initial pose of the robot.
  TurtleControl()
  : Node("turtle_control"), dd_robot(0.0,0.0)
  {
    // get all ros parameters
    radius = declare_parameter<double>("wheel_radius", 0.033);
    track_width = declare_parameter<double>("track_width", 0.16);
    encoder_tick_conv = declare_parameter<double>("encoder_ticks_per_rad", 651.898646904);
    motor_tick_conv = declare_parameter<double>("motor_cmd_per_rad_sec", 0.024);
    motor_cmd_max = declare_parameter<double>("motor_cmd_max", 265);
    if ((radius == -11.0) || (track_width == -11.0) || (encoder_tick_conv == -11.0) || (motor_tick_conv == - 11.0) || (motor_cmd_max == -11.0)){
      RCLCPP_ERROR_STREAM(get_logger(), "Parameter is not supplied correctly:");
      rclcpp::shutdown();
    }
    dd_robot = turtlelib::DiffDrive(track_width, radius);
    // setup publishers
    wheel_cmd_publisher_ = create_publisher<nuturtlebot_msgs::msg::WheelCommands>("wheel_cmd", 10);
    joint_states_publisher_ = create_publisher<sensor_msgs::msg::JointState>("joint_states",10);
    vel_subscription_ = create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10,std::bind(&TurtleControl::vel_callback, this, std::placeholders::_1));
    sens_data_subscription_ = create_subscription<nuturtlebot_msgs::msg::SensorData>("sensor_data", 10,std::bind(&TurtleControl::sens_data_callback, this, std::placeholders::_1));


  }

private:
  double radius;
  double track_width;
  double encoder_tick_conv;
  double motor_tick_conv;
  double motor_cmd_max;
  double prev_left = 0.0;
  double prev_right = 0.0;
  rclcpp::Time curr_time;
  bool first_joint_state = true;
  turtlelib::DiffDrive dd_robot;
  rclcpp::Publisher<nuturtlebot_msgs::msg::WheelCommands>::SharedPtr wheel_cmd_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr vel_subscription_;
  rclcpp::Subscription<nuturtlebot_msgs::msg::SensorData>::SharedPtr sens_data_subscription_;
  turtlelib::WheelVelocity wheel_speeds = turtlelib::WheelVelocity();

  void vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    try{
        auto twist = turtlelib::Twist2D(msg -> angular.z, msg -> linear.x, msg -> linear.y);
        wheel_speeds = dd_robot.inverse_kinematics(twist);
        auto wheel_cmd = nuturtlebot_msgs::msg::WheelCommands();
        wheel_cmd.left_velocity = std::clamp(wheel_speeds.phi_l_dot * motor_tick_conv, -motor_cmd_max, motor_cmd_max);
        wheel_cmd.right_velocity = std::clamp(wheel_speeds.phi_r_dot * motor_tick_conv, -motor_cmd_max, motor_cmd_max);
        wheel_cmd_publisher_ -> publish(wheel_cmd);
    }
    catch (const std::exception & e) {
        RCLCPP_INFO_STREAM(get_logger(), std::format("{}", e.what()));
    }
  }

  void sens_data_callback(const nuturtlebot_msgs::msg::SensorData::SharedPtr msg)
  {
    if (first_joint_state) {
      curr_time = rclcpp::Time(msg -> stamp);
      prev_left = msg -> left_encoder;
      prev_right = msg -> right_encoder;
      first_joint_state = false;
      return;
    }
    auto dt = (rclcpp::Time(msg -> stamp) - curr_time).seconds();
    // safety check for bad data, just return from callback if we get negative dt
    if (dt < 0) {
      RCLCPP_INFO_STREAM(get_logger(), "commputed dt is negative, ignoring sensor data");
      return;
    }
    auto left_vel = ((msg -> left_encoder) - prev_left)/encoder_tick_conv;
    auto right_vel = ((msg -> right_encoder) - prev_right)/encoder_tick_conv;
    auto js = sensor_msgs::msg::JointState();
    js.header.stamp = msg -> stamp;
    js.name = std::vector<std::string>{"wheel_left_joint","wheel_right_joint"};
    js.position = std::vector<double>{msg -> left_encoder/encoder_tick_conv, msg -> right_encoder/encoder_tick_conv};
    js.velocity = std::vector<double>{left_vel/dt, right_vel/dt};
    joint_states_publisher_ -> publish(js);
    curr_time = rclcpp::Time(msg -> stamp); // update new current time with received time
  }


};
/// \brief Entry point for the NuSimulator ROS2 node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurtleControl>());
  rclcpp::shutdown();
  return 0;
}
