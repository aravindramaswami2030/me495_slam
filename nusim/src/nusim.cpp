#include <chrono>
#include <memory>
#include <string>
#include <format>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/empty.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses a fancy C++11 lambda
* function to shorten the callback syntax, at the expense of making the
* code somewhat more difficult to understand at first glance. */

class NuSimulator : public rclcpp::Node
{
public:
  NuSimulator()
  : Node("nusimulator"), timestep(0)
  {
    declare_parameter("rate", 100.0);
    declare_parameter("x0", "0.0");
    declare_parameter("y0", "0.0");
    declare_parameter("theta0", ".0");
    declare_parameter("arena_x", "5.0");
    declare_parameter("arena_y", "5.0");
    rate = get_parameter("rate").as_double();
    x0 = get_parameter("x0").as_double();
    y0 = get_parameter("y0").as_double();
    arena_x = get_parameter("arena_x").as_double();
    arena_y = get_parameter("arena_y").as_double();
    theta0 = get_parameter("theta0").as_double();
    gt_pose.header.frame_id = "nusim/world";
    gt_pose.header.stamp = get_clock()->now();
    gt_pose.pose.position.x = x0;
    gt_pose.pose.position.y = y0;
    gt_pose.pose.position.z = 0;
    tf2::Quaternion q;
    q.setRPY(0,0,theta0);
    gt_pose.pose.orientation = tf2::toMsg(q);
    publisher_ = create_publisher<std_msgs::msg::UInt64>("~/timestep", 10);
    timer_ = create_timer(1.0ms/rate, std::bind(&NuSimulator::timer_callback, this));
    reset_service_ = this->create_service<std_srvs::srv::Empty>("~/reset",
        std::bind(&NuSimulator::reset_callback, this,std::placeholders::_1,std::placeholders::_2));
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    wall_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>("visualization_marker", 1);

    // publish walls

    // publish obstacles
  }

private:
  double timestep;
  double rate;
  double x0;
  double y0;
  double theta0;
  double arena_x;
  double arena_y;
  geometry_msgs::msg::PoseStamped gt_pose;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_service_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr wall_publisher_;

  void reset_callback(const std::shared_ptr<std_srvs::srv::Empty::Request>, std::shared_ptr<std_srvs::srv::Empty::Response>) {
    timestep = 0.0;
    gt_pose.pose.position.x = x0;
    gt_pose.pose.position.y = y0;
    tf2::Quaternion q;
    q.setRPY(0,0,theta0);
    gt_pose.pose.orientation = tf2::toMsg(q);
  }

  void timer_callback () {
    auto message = std_msgs::msg::UInt64();
    message.data = timestep;
    RCLCPP_INFO_STREAM(get_logger(), std::format("{}", message.data));
    publisher_->publish(message);
    timestep += 1.0/rate;
    // publish true robot position
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = "nusim/world";
    t.child_frame_id = "red/redbase_footprint";
    t.transform.translation.x = gt_pose.pose.position.x;
    t.transform.translation.y = gt_pose.pose.position.y;
    t.transform.translation.z = 0.0;
    auto q = gt_pose.pose.orientation;
    t.transform.rotation.x = q.x;
    t.transform.rotation.y = q.y;
    t.transform.rotation.z = q.z;
    t.transform.rotation.w = q.w;
    tf_broadcaster_->sendTransform(t);
  };
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NuSimulator>());
  rclcpp::shutdown();
  return 0;
}