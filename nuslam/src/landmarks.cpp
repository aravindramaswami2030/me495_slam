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
    // get parameters
    min_laser_range = declare_parameter("laser_min_range", 0.120);
    max_laser_range = declare_parameter("laser_max_range", 3.5);
    // setup publishers and subscribers
    lidar_subscriber_ = create_subscription<sensor_msgs::msg::LaserScan>("lidar", 10,
      std::bind(&Landmarks::lidar_callback, this, std::placeholders::_1));
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("lidar_obstacles", 10);
    marker_pub_1 = create_publisher<visualization_msgs::msg::MarkerArray>("lidar_clusters", 10);
  }
private:
  double min_laser_range;
  double max_laser_range;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_subscriber_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_1;

  void lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {

    // get distance and angles from laser scan messages
    // remove invalid laser measurements
    auto distances = std::vector<float>();
    auto angles = std::vector<float>();
    for (size_t i = 0; i < msg -> ranges.size(); i++){
      auto angle = msg ->angle_min + i*msg -> angle_increment;
      if ((msg -> ranges.at(i) >= min_laser_range) || (msg -> ranges.at(i) <= max_laser_range)){
        distances.push_back(msg -> ranges.at(i));
        angles.push_back(angle);
      }
    }
    auto clusters = turtlelib::cluster(distances, angles, 0.05);
    auto circles = turtlelib::fit_circle(clusters);
    auto marker_array = visualization_msgs::msg::MarkerArray();

    // publish clusters
    visualization_msgs::msg::MarkerArray marker_array1;
    for (size_t i = 0; i < clusters.size(); i++) {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "red/base_scan";
        marker.header.stamp = msg -> header.stamp;
        marker.ns = "lidar_clusters";
        marker.id = i;

        marker.type = visualization_msgs::msg::Marker::POINTS;
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.scale.x = 0.05;
        marker.scale.y = 0.05;
        marker.scale.z = 0.05;

        // give clusters different colors
        marker.color.a = 1.0;
        marker.color.r = (i * 53 % 255) / 255.0;
        marker.color.g = (i * 97 % 255) / 255.0;
        marker.color.b = (i * 193 % 255) / 255.0;

        for (const auto & pt : clusters.at(i)){
            geometry_msgs::msg::Point p;
            p.x = pt.x;
            p.y = pt.y;
            p.z = 0.0;
            marker.points.push_back(p);
        }

        marker_array1.markers.push_back(marker);
    }

    marker_pub_1->publish(marker_array1);

    // publish circles 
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