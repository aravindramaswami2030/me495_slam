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
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "turtlelib/circle_detection.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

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
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    use_sim = declare_parameter<bool>("use_sim", true);
    if (use_sim){
      laser_frame = "red/base_scan";
      robot_frame = "red/base_footprint";
    }
    else {
      laser_frame = "green/base_scan";
      robot_frame = "green/base_footprint";
    }
    // setup publishers and subscribers
    rclcpp::QoS qos(10);
    qos.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
    qos.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
    lidar_subscriber_ = create_subscription<sensor_msgs::msg::LaserScan>("lidar", qos,
      std::bind(&Landmarks::lidar_callback, this, std::placeholders::_1));
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("lidar_obstacles", 10);
    marker_pub_1 = create_publisher<visualization_msgs::msg::MarkerArray>("lidar_clusters", 10);
  }
private:
  double min_laser_range;
  double max_laser_range;
  bool use_sim;
  std::string laser_frame;
  std::string robot_frame;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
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
      if ((msg -> ranges.at(i) >= min_laser_range) && (msg -> ranges.at(i) <= max_laser_range)){
        distances.push_back(msg -> ranges.at(i));
        angles.push_back(angle);
      }
    }
    RCLCPP_INFO_STREAM(get_logger(), distances.size());
    auto clusters = turtlelib::cluster(distances, angles, 0.05);
    RCLCPP_INFO_STREAM(get_logger(), clusters.size());
    auto circles = turtlelib::fit_circle(clusters);
    RCLCPP_INFO_STREAM(get_logger(), circles.size());
    auto marker_array = visualization_msgs::msg::MarkerArray();
    
    // publish clusters
    visualization_msgs::msg::MarkerArray marker_array1;
    for (size_t i = 0; i < clusters.size(); i++) {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = laser_frame;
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
        marker.header.frame_id = robot_frame;
        marker.header.stamp = msg->header.stamp;
        marker.ns = "lidar_landmarks";
        marker.id = i;
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.action = visualization_msgs::msg::Marker::ADD;
        // convert mesages to robot frame (that is what relative measurements are defined from)
        try {
          auto input_pose = geometry_msgs::msg::PointStamped();
          input_pose.header.frame_id = laser_frame;
          input_pose.header.stamp = msg->header.stamp;
          input_pose.point.x = circles.at(i).at(0);
          input_pose.point.y = circles.at(i).at(1);
          input_pose.point.z = 0.0;
          auto output_pose = tf_buffer_->transform(input_pose, robot_frame);
          marker.pose.position.x = output_pose.point.x;
          marker.pose.position.y = output_pose.point.y;
          marker.pose.position.z = 0.125;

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
        catch (tf2::TransformException & ex){
          RCLCPP_WARN_STREAM(get_logger(), ex.what());
          continue;
        }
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