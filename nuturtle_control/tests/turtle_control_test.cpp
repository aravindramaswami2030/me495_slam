#include "catch_ros2/catch_ros2.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "rclcpp/rclcpp.hpp"
#include "turtlelib/diff_drive.hpp"
#include "turtlelib/se2d.hpp"
#include "nuturtlebot_msgs/msg/wheel_commands.hpp"
#include "nuturtlebot_msgs/msg/sensor_data.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <optional>

TEST_CASE("pure translation cmd_vel", "[turtle_control-trans]") {
  auto node = rclcpp::Node::make_shared("turtle_control_test");

  double duration = 10.0;

  auto received = std::optional<nuturtlebot_msgs::msg::WheelCommands>();

  auto sub = node->create_subscription<nuturtlebot_msgs::msg::WheelCommands>(
    "wheel_cmd", 10,
    [&received](nuturtlebot_msgs::msg::WheelCommands::SharedPtr msg) {
      received = *msg;
    });

  // publish a pure translation twist
  auto pub = node->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  auto tw = geometry_msgs::msg::Twist();
  tw.linear.x = 0.1;

  rclcpp::Time start = node->now();
  bool got_msg = false;

  while (rclcpp::ok() &&
    (node->now() - start).seconds() < duration)
  {
    pub->publish(tw);
    rclcpp::spin_some(node);
    if (received) {
      got_msg = true;
      break;
    }
  }

  CHECK(got_msg);
  REQUIRE_THAT(received->left_velocity, Catch::Matchers::WithinRel(126, 0.001));
  REQUIRE_THAT(received->right_velocity, Catch::Matchers::WithinRel(126, 0.001));
}

TEST_CASE("pure rotation cmd_vel", "[turtle_control-rot]") {
  auto node = rclcpp::Node::make_shared("turtle_control_test");

  double duration = 10.0;

  auto received = std::optional<nuturtlebot_msgs::msg::WheelCommands>();

  auto sub = node->create_subscription<nuturtlebot_msgs::msg::WheelCommands>(
    "wheel_cmd", 10,
    [&received](nuturtlebot_msgs::msg::WheelCommands::SharedPtr msg) {
      received = *msg;
    });

  // publish a pure translation twist
  auto pub = node->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  auto tw = geometry_msgs::msg::Twist();
  tw.angular.z = 1.0;


  rclcpp::Time start = node->now();
  bool got_msg = false;

  while (rclcpp::ok() &&
    (node->now() - start).seconds() < duration)
  {
    pub->publish(tw);
    rclcpp::spin_some(node);
    if (received) {
      got_msg = true;
      break;
    }
  }

  CHECK(got_msg);
  REQUIRE_THAT(received->left_velocity, Catch::Matchers::WithinRel(-101, 0.001));
  REQUIRE_THAT(received->right_velocity, Catch::Matchers::WithinRel(101, 0.001));
}

TEST_CASE("sensor data to joint_states", "[turtle_control-sensor]") {
  auto node = rclcpp::Node::make_shared("turtle_control_test");

  double duration = 10.0;

  auto received = std::optional<sensor_msgs::msg::JointState>();

  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", 10,
    [&received](sensor_msgs::msg::JointState::SharedPtr msg) {
      received = *msg;
    });

    rclcpp::spin_some(node);

  // publish a pure translation twist
  auto pub = node->create_publisher<nuturtlebot_msgs::msg::SensorData>("sensor_data", 10);
  // spin until subscriber connects to this topic
  while (pub->get_subscription_count() == 0) {
    rclcpp::spin_some(node);
  }
  auto sd = nuturtlebot_msgs::msg::SensorData ();
  sd.stamp = node->get_clock()->now();
  sd.left_encoder = 10;
  sd.right_encoder = 10;
  pub->publish(sd);
  // spin node so the subscriber actually catches the message =
  for (int i = 0; i < 10; ++i) {
    rclcpp::spin_some(node);
  }

  sd.stamp = node->get_clock()->now() + rclcpp::Duration::from_seconds(2.0);
  sd.left_encoder = 150;
  sd.right_encoder = 150;
  pub->publish(sd);
  for (int i = 0; i < 10; ++i) {
    rclcpp::spin_some(node);
  }
  rclcpp::Time start = node->now();
  bool got_msg = false;

  while (rclcpp::ok() &&
    (node->now() - start).seconds() < duration)
  {
    if (received) {
      got_msg = true;
      break;
    }
    rclcpp::spin_some(node);
  }

  CHECK(got_msg);
  // check names
  REQUIRE(received->name.at(0) == "wheel_left_joint");
  REQUIRE(received->name.at(1) == "wheel_right_joint");
  // check positions (in rad)
  // these have wide tolerance because noise is injected into the system
  REQUIRE_THAT(received->position.at(0), Catch::Matchers::WithinRel(0.2100978, 0.1));
  REQUIRE_THAT(received->position.at(1), Catch::Matchers::WithinRel(0.2100978, 0.1));
  // check velocity (in rad/s)
  REQUIRE_THAT(received->velocity.at(0), Catch::Matchers::WithinRel(0.1073785, 0.1));
  REQUIRE_THAT(received->velocity.at(1), Catch::Matchers::WithinRel(0.1073785, 0.1));
}
