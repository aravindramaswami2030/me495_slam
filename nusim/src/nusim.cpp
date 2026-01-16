#include <chrono>
#include <memory>
#include <string>
#include <format>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/empty.hpp"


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
    rate = get_parameter("rate").as_double();
    publisher_ = create_publisher<std_msgs::msg::UInt64>("~/timestep", 10);
    auto timer_callback =
      [this]() -> void {
        auto message = std_msgs::msg::UInt64();
        message.data = timestep;
        RCLCPP_INFO_STREAM(get_logger(), std::format("{}", message.data));
        publisher_->publish(message);
        timestep += 1.0/rate;
      };
      timer_ = create_timer(1.0ms/rate, timer_callback);

      reset_service_ = this->create_service<std_srvs::srv::Empty>("~/reset",
        std::bind(&NuSimulator::reset_callback, this,std::placeholders::_1,std::placeholders::_2));
      
  }

private:
  double timestep;
  double rate;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_service_;

  void reset_callback(const std::shared_ptr<std_srvs::srv::Empty::Request>, std::shared_ptr<std_srvs::srv::Empty::Response>) {
    timestep = 0.0;
  }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NuSimulator>());
  rclcpp::shutdown();
  return 0;
}