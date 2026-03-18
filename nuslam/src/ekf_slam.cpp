/// \file
/// \brief Performs EKF SLAM by combining wheel odometry and landmark observations.
///
/// @section PUBLISHES:
///   slam_obstacles (visualization_msgs::msg::MarkerArray): Estimated landmark positions in the map frame.
///   slam_path (nav_msgs::msg::Path): Estimated robot trajectory in the map frame.
///   tf_broadcaster (tf2_ros::TransformBroadcaster): Transform between map and odom frames.
///
/// @section SUBSCRIBES:
///   joint_states (sensor_msgs::msg::JointState): Wheel encoder data for odometry propagation.
///   sensor_topic (visualization_msgs::msg::MarkerArray): Landmark observations for EKF updates.
///
/// @section PARAMETERS:
///   wheel_left (std::string): Name of the left wheel joint.
///   wheel_right (std::string): Name of the right wheel joint.
///   wheel_radius (double): Radius of the wheels.
///   track_width (double): Distance between the wheels.
///   obstacles.r (double): Expected radius of cylindrical landmarks.
///   sensor_topic (std::string): Topic providing landmark observations.
///   max_landmarks (int): Maximum number of landmarks tracked in the EKF.
///

#include <chrono>
#include <memory>
#include <string>
#include <format>
#include <vector>
#include <stdexcept>
#include <cmath>
#include "armadillo"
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
#include "turtlelib/ekf.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;

class Slam : public rclcpp::Node
{
public:
  /// \brief Constructs the slam node
  ///
  /// Initializes ROS parameters, publishers, subscribers, services
  Slam()
  : Node("slam"),
    dd_robot(0.0, 0.0),
    slam_dd_robot(0.0, 0.0),
    ekf(8, arma::Mat<double>(3, 3, arma::fill::eye) * 0.01,
      arma::Mat<double>(2, 2, arma::fill::eye) * 0.01)
  {
    // get all ros parameters
    wheel_left = declare_parameter<std::string>("wheel_left", "-1");
    wheel_right = declare_parameter<std::string>("wheel_right", "-1");
    radius = declare_parameter<double>("wheel_radius", -11.0);
    track_width = declare_parameter<double>("track_width", -11.0);
    obstacle_radius = declare_parameter<double>("obstacles.r", 0.038);
    sensor_topic = declare_parameter<std::string>("sensor_topic", "/fake_sensor");
    N = declare_parameter<int>("max_landmarks", 4);
    if ((radius == -11.0) || (track_width == -11.0) || (wheel_left == "-1") ||
      (wheel_right == "-1"))
    {
      RCLCPP_ERROR_STREAM(get_logger(), "Parameter is not supplied correctly:");
      RCLCPP_ERROR_STREAM(get_logger(), wheel_left);
      RCLCPP_ERROR_STREAM(get_logger(), wheel_right);
      RCLCPP_ERROR_STREAM(get_logger(), radius);
      RCLCPP_ERROR_STREAM(get_logger(), track_width);
      RCLCPP_ERROR_STREAM(get_logger(), N);
      rclcpp::shutdown();
    }
    // setup publishers and subscribers
    joint_states_subscriber_ = create_subscription<sensor_msgs::msg::JointState>("joint_states", 10,
      std::bind(&Slam::joint_callback, this, std::placeholders::_1));
    fake_sensor_subscriber_ =
      create_subscription<visualization_msgs::msg::MarkerArray>(sensor_topic, 10,
        std::bind(&Slam::sensor_callback, this, std::placeholders::_1));
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("slam_obstacles", 10);
    dd_robot = turtlelib::DiffDrive(track_width, radius);
    slam_dd_robot = turtlelib::DiffDrive(track_width, radius);
    // setup publishing the slam robot path
    odom_robot_path_publisher_ = create_publisher<nav_msgs::msg::Path>("slam_path", 10);
    odom_robot_path_msg = nav_msgs::msg::Path();
    odom_robot_path_msg.header.frame_id = "map";
    // initialize ekf estimate
    ekf_est.header.stamp = now();
    ekf_est.child_frame_id = "odom";
    ekf_est.header.frame_id = "map";
    // setup timer to publish
    path_timer = create_timer(0.25s, std::bind(&Slam::path_timer_cb, this));
    ekf_timer = create_timer(0.01s, std::bind(&Slam::ekf_timer_cb, this));
  }

private:
  std::string wheel_left;
  std::string wheel_right;
  double radius;
  double track_width;
  double obstacle_radius;
  std::string sensor_topic;
  int N;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_subscriber_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr fake_sensor_subscriber_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  turtlelib::DiffDrive dd_robot;
  turtlelib::DiffDrive slam_dd_robot;
  turtlelib::WheelPosition current_wheel_pos;
  turtlelib::EKFSLAM ekf;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr odom_robot_path_publisher_;
  nav_msgs::msg::Path odom_robot_path_msg;
  std::vector<geometry_msgs::msg::PoseStamped> odom_robot_path;
  rclcpp::TimerBase::SharedPtr path_timer;
  rclcpp::TimerBase::SharedPtr ekf_timer;
  geometry_msgs::msg::TransformStamped ekf_est;
  // publish ekf updates at a fixed rate (helps ensure consistentr rviz updates)
  void ekf_timer_cb()
  {
    ekf_est.header.stamp = now();
    tf_broadcaster_->sendTransform(ekf_est);
  }
  // publish robot path updates at a fixed rate
  void path_timer_cb()
  {
    odom_robot_path_publisher_->publish(odom_robot_path_msg);
  }

  void joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    // update wheel positions based on the wheel callbacks
    current_wheel_pos.phi_l = msg->position.at(0);
    current_wheel_pos.phi_r = msg->position.at(1);
    (void) dd_robot.forward_kinematics(current_wheel_pos);
  }

  void sensor_callback(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
  {
    // compute twist from odometry data
    auto twist = slam_dd_robot.forward_kinematics(current_wheel_pos);
    ekf.predict(twist);
    // loop through measurements and perform the ekf predict and update steps
    for (const auto & marker : msg->markers) {
      int id = -1;
      if (sensor_topic == "/fake_sensor") {
        id = marker.id;
      }
      double x = marker.pose.position.x;
      double y = marker.pose.position.y;
      // skip measurements where x = 0, y = 0 (since robot starts here)
      if (abs(x - 0.0) <= 1e-12 && abs(y - 0.0) <= 1e-12) {
        continue;
      }
      int action = marker.action;
      if (action != visualization_msgs::msg::Marker::DELETE) {
        auto r = std::sqrt(x * x + y * y);
        auto b = std::atan2(y, x);
        ekf.update(r, b, id);
      }
    }
    auto state = ekf.state_estimate();
    slam_dd_robot.reset_robot_configuration(turtlelib::RobotConfiguration(state(0), state(1),
      state(2)));
    if(msg->markers.size() == 0) {
      return;
    }
    // publish a transform from map to odom to incorporate the ekf updates
    auto T_mb = turtlelib::Transform2D(turtlelib::Vector2D(state(1), state(2)), state(0));
    auto T_ob = turtlelib::Transform2D(turtlelib::Vector2D(dd_robot.robot_configuration().x,
      dd_robot.robot_configuration().y), dd_robot.robot_configuration().theta);
    auto T_mo = T_mb * T_ob.inv();
    tf2::Quaternion q;
    q.setRPY(0, 0, T_mo.rotation());
    ekf_est.header.stamp = msg->markers.at(0).header.stamp;
    ekf_est.transform.translation.x = T_mo.translation().x;
    ekf_est.transform.translation.y = T_mo.translation().y;
    ekf_est.transform.translation.z = 0.0;
    ekf_est.transform.rotation.x = q.x();
    ekf_est.transform.rotation.y = q.y();
    ekf_est.transform.rotation.z = q.z();
    ekf_est.transform.rotation.w = q.w();
    visualization_msgs::msg::MarkerArray marker_array;
    int id = 0;
    auto landmarks = ekf.landmarks();
    if (landmarks(0) == -1) {
      return;
    }
    // publish the updated markers as green
    for (arma::uword i = 0; i + 1 < landmarks.n_rows; i += 2) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "map";
      marker.header.stamp = msg->markers.at(0).header.stamp;

      marker.ns = "slam_landmarks";
      marker.id = id++;
      marker.type = visualization_msgs::msg::Marker::CYLINDER;
      marker.action = visualization_msgs::msg::Marker::ADD;

      marker.pose.position.x = landmarks(i);
      marker.pose.position.y = landmarks(i + 1);
      marker.pose.position.z = 0.125;

      marker.pose.orientation.x = 0.0;
      marker.pose.orientation.y = 0.0;
      marker.pose.orientation.z = 0.0;
      marker.pose.orientation.w = 1.0;

      marker.scale.x = 2.0 * obstacle_radius;
      marker.scale.y = 2.0 * obstacle_radius;
      marker.scale.z = 0.25;

      marker.color.r = 0.0;
      marker.color.g = 1.0;
      marker.color.b = 0.0;
      marker.color.a = 1.0;
      marker_array.markers.push_back(marker);
    }
    marker_pub_->publish(marker_array);
    // publish the robot path
    geometry_msgs::msg::PoseStamped odom_pose;
    odom_pose.header.stamp = ekf_est.header.stamp;
    odom_pose.header.frame_id = "map";
    odom_pose.pose.position.x = T_mb.translation().x;
    odom_pose.pose.position.y = T_mb.translation().y;
    q.setRPY(0, 0, T_mb.rotation());
    odom_pose.pose.orientation = tf2::toMsg(q);
    odom_robot_path.push_back(odom_pose);
    odom_robot_path_msg.poses = odom_robot_path;
    odom_robot_path_msg.header.stamp = ekf_est.header.stamp;
  }
};
/// \brief Entry point for the Slam ROS2 node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Slam>());
  rclcpp::shutdown();
  return 0;
}
