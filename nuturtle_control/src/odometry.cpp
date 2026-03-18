/// \file
/// \brief Sets up odometry node for the robot and publishes odom data based on joint state data.
///
/// @section PARAMETERS:
///   body_id (std::string): Name of the robot base frame. Default is "base_footprint".
///   odom_id (std::string): Name of the odometry reference frame. Default is "odom".
///   wheel_left (std::string): Name of the left wheel joint in the robot.
///   wheel_right (std::string): Name of the right wheel joint in the robot.
///   wheel_radius (double): Radius of the wheels.
///   track_width (double): Distance between the wheels.
///   odom_topic (std::string): Topic name used to publish nav_msgs::msg::Odometry. Default is odom.
///   path_topic (std::string): Topic name used to publish nav_msgs::msg::Path. Default is odom_path.
///   publish_path (bool): Should this node publish a robot path on nav_msgs::msg::Path. Default is true
/// @section PUBLISHES:
///   odom_topic (nav_msgs::msg::Odometry): Odometry message containing
///       estimated robot pose and twist. It is in the frame of odom_id.
///   path_topic (nav_msgs::msg::Path): Robot path. It is in the frame of odom_id.
///   tf_broadcaster (tf2_ros::TransformBroadcaster): Publishes transform between
///       odom_id and body_id frames.
///
/// @section SUBSCRIBES:
///   joint_states (sensor_msgs::msg::JointState): Wheel joint states used to compute
///       differential drive forward kinematics.
///
/// @section SERVERS:
///   initial_pose (nuturtle_control::srv::InitialPose): Resets the odometry
///       to the specified pose.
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
#include "nav_msgs/msg/path.hpp"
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
  /// \brief Constructs the Odometry node
  ///
  /// Initializes ROS parameters, publishers, subscribers, services
  Odometry()
  : Node("odometry"), dd_robot(0.0, 0.0)
  {
    // get all ros parameters
    body_id = declare_parameter<std::string>("body_id", "base_footprint");
    odom_id = declare_parameter("odom_id", "odom");
    wheel_left = declare_parameter<std::string>("wheel_left", "-1");
    wheel_right = declare_parameter<std::string>("wheel_right", "-1");
    radius = declare_parameter<double>("wheel_radius", -11.0);
    track_width = declare_parameter<double>("track_width", -11.0);
    odom_topic = declare_parameter<std::string>("odom_topic", "odom");
    path_topic = declare_parameter<std::string>("path_topic", "odom_path");
    publish_path = declare_parameter<bool>("publish_path", true);
    if ((radius == -11.0) || (track_width == -11.0) || (wheel_left == "-1") ||
      (wheel_right == "-1"))
    {
      RCLCPP_ERROR_STREAM(get_logger(), "Parameter is not supplied correctly:");
      RCLCPP_ERROR_STREAM(get_logger(), body_id);
      RCLCPP_ERROR_STREAM(get_logger(), odom_id);
      RCLCPP_ERROR_STREAM(get_logger(), wheel_left);
      RCLCPP_ERROR_STREAM(get_logger(), wheel_right);
      RCLCPP_ERROR_STREAM(get_logger(), radius);
      RCLCPP_ERROR_STREAM(get_logger(), track_width);
      rclcpp::shutdown();
    }
    // setup publishers and subscribers
    joint_states_subscriber_ = create_subscription<sensor_msgs::msg::JointState>("joint_states", 10,
      std::bind(&Odometry::joint_callback, this, std::placeholders::_1));
    // setup the robot path publisher if neccessary
    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    if (publish_path) {
      odom_robot_path_publisher_ = create_publisher<nav_msgs::msg::Path>(path_topic, 10);
      odom_robot_path_msg = nav_msgs::msg::Path();
      odom_robot_path_msg.header.frame_id = odom_id;
    }
    odom_data = nav_msgs::msg::Odometry();
    odom_data.header.frame_id = odom_id;
    odom_data.child_frame_id = body_id;
    dd_robot = turtlelib::DiffDrive(track_width, radius);
    // setup services
    init_pose_srv_ = create_service<nuturtle_control::srv::InitialPose>("initial_pose",
      std::bind(&Odometry::initial_pose_callback, this, std::placeholders::_1,
      std::placeholders::_2));
    path_timer = create_timer(1s, std::bind(&Odometry::path_timer_cb, this));
  }

private:
  std::string body_id;
  std::string odom_id;
  std::string wheel_left;
  std::string wheel_right;
  double radius;
  double track_width;
  std::string odom_topic;
  std::string path_topic;
  bool publish_path;
  int path_counter = 0;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_subscriber_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr odom_robot_path_publisher_;
  nav_msgs::msg::Odometry odom_data;
  turtlelib::DiffDrive dd_robot;
  nav_msgs::msg::Path odom_robot_path_msg;
  rclcpp::Service<nuturtle_control::srv::InitialPose>::SharedPtr init_pose_srv_;
  std::vector<geometry_msgs::msg::PoseStamped> odom_robot_path;
  rclcpp::TimerBase::SharedPtr path_timer;

  void path_timer_cb()
  {
    if (publish_path) {
      odom_robot_path_publisher_->publish(odom_robot_path_msg);
    }
  }

  void joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    // update odom state and publish data
    odom_data.header.stamp = msg->header.stamp;
    auto tw = dd_robot.forward_kinematics(turtlelib::WheelPosition(msg->position.at(0),
      msg->position.at(1)));
    auto r_twist = geometry_msgs::msg::Twist();
    r_twist.linear.x = tw.x;
    r_twist.angular.z = tw.omega;
    odom_data.pose.pose.position.x = dd_robot.robot_configuration().x;
    odom_data.pose.pose.position.y = dd_robot.robot_configuration().y;
    tf2::Quaternion q;
    q.setRPY(0, 0, dd_robot.robot_configuration().theta);
    odom_data.pose.pose.orientation = tf2::toMsg(q);
    odom_data.twist.twist = r_twist;
    odom_publisher_->publish(odom_data);
    // publish the tf frame
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = msg->header.stamp;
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
    // publish odometry robot path if user specified
    if (publish_path) {
      path_counter++;
      if ((path_counter % 100) == 0) {
        geometry_msgs::msg::PoseStamped odom_pose;
        odom_pose.header.stamp = msg->header.stamp;
        odom_pose.header.frame_id = odom_topic;
        odom_pose.pose.position.x = odom_data.pose.pose.position.x;
        odom_pose.pose.position.y = odom_data.pose.pose.position.y;
        odom_pose.pose.orientation = odom_data.pose.pose.orientation;
        odom_robot_path.push_back(odom_pose);
        odom_robot_path_msg.poses = odom_robot_path;
        odom_robot_path_msg.header.stamp = msg->header.stamp;
      }
    }
  }

  void initial_pose_callback(
    const std::shared_ptr<nuturtle_control::srv::InitialPose::Request> request,
    std::shared_ptr<nuturtle_control::srv::InitialPose::Response>)
  {
    // reset odometry location
    odom_data.pose.pose.position.x = request->x;
    odom_data.pose.pose.position.y = request->y;
    tf2::Quaternion q;
    q.setRPY(0, 0, request->theta);
    odom_data.pose.pose.orientation = tf2::toMsg(q);
    // reset robot config, also tracking the state
    dd_robot.reset_robot_configuration(turtlelib::RobotConfiguration(request->x, request->y,
      request->theta));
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
