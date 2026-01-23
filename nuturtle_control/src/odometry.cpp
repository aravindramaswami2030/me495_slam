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
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "turtlelib/diff_drive.hpp"
#include "turtlelib/se2d.hpp"
#include "nuturtle_control/srv/initial_pose.hpp"

using namespace std::chrono_literals;

class Odometry : public rclcpp::Node
{
public:
  /// \brief Constructs the NuSimulator node
  ///
  /// Initializes ROS parameters, publishers, services, timers, and TF broadcasters.
  /// Publishes the arena walls and obstacles upon startup.
  /// Sets the initial pose of the robot.
  Odometry()
  : Node("odometry"), dd_robot(0.0,0.0)
  {
    // get all ros parameters
    body_id = declare_parameter<std::string>("body_id", "-1");
    odom_id = declare_parameter("odom_id", "odom");
    wheel_left = declare_parameter<std::string>("wheel_left", "-1");
    wheel_right = declare_parameter<std::string>("wheel_right", "-1");
    radius = declare_parameter<double>("wheel_radius", 0.033);
    track_width = declare_parameter<double>("track_width", 0.16);
    if ((radius == -11.0) || (track_width == -11.0) || (body_id == "-1") || (wheel_left == "-1") || (wheel_right == "-1")){
      RCLCPP_ERROR_STREAM(get_logger(), "Parameter is not supplied correctly:");
      rclcpp::shutdown();
    }
    // setup publishers and subscribers
    joint_states_subscriber_ = create_subscription<sensor_msgs::msg::JointState>("joint_states",10,std::bind(&Odometry::joint_callback, this, std::placeholders::_1));
    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    dd_robot = turtlelib::DiffDrive(track_width, radius);
    odom_data = nav_msgs::msg::Odometry();
    odom_data.header.frame_id = odom_id;
    odom_data.child_frame_id = body_id;
    // setup services
    // setup service
    init_pose_srv_ = create_service<nuturtle_control::srv::InitialPose>("initial_pose",
      std::bind(&Odometry::initial_pose_callback,this,std::placeholders::_1,std::placeholders::_2));
  }

private:
  std::string body_id;
  std::string odom_id;
  std::string wheel_left;
  std::string wheel_right;
  double radius;
  double track_width;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_subscriber_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  nav_msgs::msg::Odometry odom_data;
  turtlelib::DiffDrive dd_robot;
    rclcpp::Service<nuturtle_control::srv::InitialPose>::SharedPtr init_pose_srv_;

  void joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    // update odom state and publish data
    odom_data.header.stamp = msg -> header.stamp;
    auto tw = dd_robot.forward_kinematics(turtlelib::WheelPosition(msg -> position.at(0), msg -> position.at(1)));
    auto r_twist = geometry_msgs::msg::Twist();
    r_twist.linear.x = tw.x;
    r_twist.angular.z = tw.omega;
    odom_data.pose.pose.position.x = dd_robot.robot_configuration().x;
    odom_data.pose.pose.position.y = dd_robot.robot_configuration().y;
    tf2::Quaternion q;
    q.setRPY(0, 0, dd_robot.robot_configuration().theta);
    odom_data.pose.pose.orientation = tf2::toMsg(q);
    odom_data.twist.twist = r_twist;
    odom_publisher_ -> publish(odom_data);
    // publish the tf frame
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = msg -> header.stamp;
    t.header.frame_id = odom_id;
    t.child_frame_id = body_id;
    t.transform.translation.x = odom_data.pose.pose.position.x;
    t.transform.translation.y = odom_data.pose.pose.position.y;
    t.transform.translation.z = 0.0;
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(t);
  }

  void initial_pose_callback(const std::shared_ptr<nuturtle_control::srv::InitialPose::Request> request, std::shared_ptr<nuturtle_control::srv::InitialPose::Response> response)
  {
    // reset odometry location
    odom_data.pose.pose.position.x = request -> x;
    odom_data.pose.pose.position.y = request -> y;
    tf2::Quaternion q;
    q.setRPY(0, 0, request -> theta);
    odom_data.pose.pose.orientation = tf2::toMsg(q);
    // reset robot config, also tracking the state
    dd_robot.reset_robot_configuration(turtlelib::RobotConfiguration(request -> x, request -> y, request -> theta));
    response->success = true;
  }

};
/// \brief Entry point for the NuSimulator ROS2 node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Odometry>());
  rclcpp::shutdown();
  return 0;
}
