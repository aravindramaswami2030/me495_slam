#include "catch_ros2/catch_ros2.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nuturtle_control/srv/initial_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_ros/buffer.hpp"
#include <optional>
#include <string>
#include <vector>
#include <cmath


TEST_CASE("odom case initial pose", "[odom-initial-pose]") {
  auto node = rclcpp::Node::make_shared("turtle_odom_test");
  // create a client and send a message
  auto client = node -> create_client<nuturtle_control::srv::InitialPose>("initial_pose");

  auto request = std::make_shared<nuturtle_control::srv::InitialPose::Request>();
  request -> x = 5.0;
  request -> y = 3.0;
  request -> theta = 0.5;

  // make sure service is up
  REQUIRE(client->wait_for_service(10s));

  auto future = client->async_send_request(request);
  // wait until message is received
  if (rclcpp::spin_until_future_complete(node -> get_node_base_interface(), future) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "service call failed :(");
    client->remove_pending_request(result_future);
    FAIL("service call failed");
  }
  auto result = future.get();

  // setup subscriber for odom topic
  auto received_msg = std::optional<nav_msgs::msg::Odometry>();
  auto sub = node->create_subscription<nav_msgs::msg::Odometry>(
    "odom", 10,
    [&received_msg](nav_msgs::msg::Odometry::SharedPtr msg) {
      received_msg = msg;
    });

  // publish joint state so odom frame is published
  auto js_pub = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
  auto js = sensor_msgs::msg::JointState();
  js.name = std::vector<std::string>{"wheel_left_joint", "wheel_right_joint"};
  js_pub->publish(js);

  // check if odom was successfully updated
  rclcpp::Time start = node->now();
  bool got_msg = false;

  while (rclcpp::ok() &&
         (node->now() - start).seconds() < duration)
  {
    // constantly publish joint states to simulate normal behavoir
    js_pub->publish(js);
    if (received_msg) {
      got_msg = true;
      break;
    }
    rclcpp::spin_some(node);
  }

  CHECK(got_msg);
  REQUIRE_THAT(received_msg -> pose.pose.position.x, Catch::Matchers::WithinRel(5.0, 0.001));
  REQUIRE_THAT(received_msg -> pose.pose.position.y, Catch::Matchers::WithinRel(3.0, 0.001));
  REQUIRE_THAT(odom.pose.pose.orientation.w, Catch::Matchers::WithinAbs(std::cos(0.25), 1e-3));
  REQUIRE_THAT(odom.pose.pose.orientation.z, Catch::Matchers::WithinAbs(std::sin(0.25), 1e-3));

}


TEST_CASE("odom tf2 listener", "[odom-tf2-test]") {
  auto node = rclcpp::Node::make_shared("turtle_odom_test");
  auto duration = 10.0;

  // setup transform listeners
  auto tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node->get_clock());
  auto tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // setup joint state message
  auto js_pub = node -> create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
  auto js_msg = sensor_msgs::msg::JointState();
  js_msg.name = std::vector<std::string>{"wheel_left_joint", "wheel_right_joint"};
  // listen for the transform stamped messages
  auto t = geometry_msgs::msg::TransformStamped;
  auto received_tf = false;
  auto start = node->now();
  while (rclcpp::ok() &&
         (node->now() - start).seconds() < duration) 
  {
    // constantly re publish joint state messages to mimic normal behavoir
    js.header.stamp = node->now();
    js_pub->publish(js);
    rclcpp::spin_some(node);
    try {
        t = tf_buffer_->lookupTransform(
            "odom", "blue/base_footprint",
            tf2::TimePointZero);
        received_tf = true;
        } catch (const tf2::TransformException & ex) {
        RCLCPP_INFO(
            node->get_logger(), "Could not transform %s to %s: %s",
            toFrameRel.c_str(), fromFrameRel.c_str(), ex.what());
        }
   }
  // check that the transform is correct
  REQUIRE(received_tf);
  REQUIRE_THAT(t.transform.translation.x, Catch::Matchers::WithinAbs(0.0, 0.001));
  REQUIRE_THAT(t.transform.translation.y, Catch::Matchers::WithinAbs(0.0, 0.001));
  REQUIRE_THAT(t.transform.rotation.w, Catch::Matchers::WithinRel(1.0, 0.001)) 
  REQUIRE_THAT(t.transform.rotation.x, Catch::Matchers::WithinAbs(0.0, 0.001)) 
  REQUIRE_THAT(t.transform.rotation.y, Catch::Matchers::WithinAbs(0.0, 0.001)) 
  REQUIRE_THAT(t.transform.rotation.z, Catch::Matchers::WithinAbs(0.0, 0.001)) 
}




