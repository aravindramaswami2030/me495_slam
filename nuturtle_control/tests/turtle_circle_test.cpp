#include "catch_ros2/catch_ros2.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <optional>

TEST_CASE("circle frequency test", "[circle - hz test]") {
    auto node = rclcpp::Node::make_shared("turtle_circle_test");
    auto count = 0;
    auto sub = node->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10,
    [&count](geometry_msgs::msg::Twist::SharedPtr) {
      count++;
    });
    auto start = node->now();
    while (node->count_publishers("cmd_vel") == 0 && (node->now() - start).seconds() < 2.0) {
    rclcpp::spin_some(node);
    }

    auto start1 = node->now();
    while (rclcpp::ok() &&
    (node->now() - start1).seconds() < 10.0)
  {
    rclcpp::spin_some(node);
  }

  REQUIRE_THAT(count, Catch::Matchers::WithinRel(1000, 0.05));
}
