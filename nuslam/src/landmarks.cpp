/// \file
/// \brief Publishes landmark locations from lidar data (either simulated or real)
///
/// @section PUBLISHES:
///   slam_obstacles (visualization_msgs::msg::MarkerArray): Estimated landmark positions in the map frame.
///   tf_broadcaster (tf2_ros::TransformBroadcaster): Publishes transform between map and odom frame.
///
/// @section SUBSCRIBES:
///   /fake_sensor (visualization_msgs::msg::MarkerArray): Relative landmark observations used for EKF updates.
///

#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include "armadillo"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "turtlelib/circle_detection.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;

class Landmarks : public rclcpp::Node
{
public:
  /// \brief Constructs the slam node
  ///
  /// Initializes ROS parameters, publishers, subscribers, services
  Landmarks()
  : Node("landmarks")
  {

    // setup publishers and subscribers
    lidar_subscriber_ = create_subscription<sensor_msgs::msg::LaserScan>("lidar", 10,
      std::bind(&Landmarks::lidar_callback, this, std::placeholders::_1));
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("lidar_obstacles", 10);
  }
private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_subscriber_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  void lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {

    // get distance and angles from laser scan messages
    auto clusters = turtlelib::cluster(msg -> ranges, msg -> angle_min, msg -> angle_increment, 0.1);
    auto circles = turtlelib::fit_circle(clusters);
    auto marker_array = visualization_msgs::msg::MarkerArray();

    // clear all the old markers
    visualization_msgs::msg::Marker delete_marker;
    delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(delete_marker);
    for (size_t i = 0; i < circles.size(); i++) {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "red/base_scan";
        marker.header.stamp = msg->header.stamp;
        marker.ns = "lidar_landmarks";
        marker.id = i;
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.pose.position.x = circles.at(i).at(0);
        marker.pose.position.y = circles.at(i).at(1);
        marker.pose.position.z = 0.0;

        marker.pose.orientation.x = 0.0;
        marker.pose.orientation.y = 0.0;
        marker.pose.orientation.z = 0.0;
        marker.pose.orientation.w = 1.0;

        marker.scale.x = 2.0 * 0.038; 
        marker.scale.y = 2.0 * 0.038;
        marker.scale.z = 0.25;   

        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 1.0;
        marker.color.a = 1.0;
        marker_array.markers.push_back(marker);
    }
    marker_pub_->publish(marker_array);
  }
  
};
/// \brief Entry point for the NuSimulator ROS2 node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Landmarks>());
  rclcpp::shutdown();
  return 0;
}