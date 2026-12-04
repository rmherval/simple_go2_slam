#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <stdexcept>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "unitree_api/msg/request.hpp"
#include "unitree_api/msg/request_header.hpp"
#include "unitree_api/msg/request_identity.hpp"

using namespace std::chrono_literals;

class CmdVelBridge final : public rclcpp::Node
{
public:
  CmdVelBridge()
  : Node("go2_cmd_vel_bridge"),
    stopped_(true)
  {
    max_linear_velocity_ = declare_parameter("max_linear_velocity", 0.20);
    max_lateral_velocity_ = declare_parameter("max_lateral_velocity", 0.0);
    max_angular_velocity_ = declare_parameter("max_angular_velocity", 0.50);
    command_timeout_ = declare_parameter("command_timeout", 0.5);
    publish_stop_on_start_ = declare_parameter("publish_stop_on_start", true);
    // Commands smaller than this are treated as "stop": Move(0,0,0) keeps
    // the Go2 stepping in place, StopMove makes it stand still.
    linear_deadband_ = declare_parameter("linear_deadband", 0.02);
    angular_deadband_ = declare_parameter("angular_deadband", 0.05);

    if (max_linear_velocity_ < 0.0 || max_lateral_velocity_ < 0.0 ||
      max_angular_velocity_ < 0.0 || command_timeout_ <= 0.0)
    {
      throw std::invalid_argument("velocity limits must be non-negative and command_timeout positive");
    }

    request_publisher_ = create_publisher<unitree_api::msg::Request>(
      "/api/sport/request", rclcpp::QoS(10));
    cmd_vel_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(10),
      std::bind(&CmdVelBridge::cmdVelCallback, this, std::placeholders::_1));
    last_command_time_ = now();
    watchdog_timer_ = create_wall_timer(
      100ms, std::bind(&CmdVelBridge::watchdogCallback, this));

    RCLCPP_INFO(
      get_logger(),
      "Ready: /cmd_vel -> /api/sport/request (limits %.2f m/s, %.2f m/s lateral, %.2f rad/s)",
      max_linear_velocity_, max_lateral_velocity_, max_angular_velocity_);

    if (publish_stop_on_start_) {
      publishStop("Startup");
    }
  }

private:
  static constexpr int64_t kMoveApiId = 1008;
  static constexpr int64_t kStopMoveApiId = 1003;

  static double clampFinite(double value, double limit)
  {
    if (!std::isfinite(value)) {
      return 0.0;
    }
    return std::clamp(value, -limit, limit);
  }

  unitree_api::msg::Request makeRequest(int64_t api_id) const
  {
    unitree_api::msg::Request request;
    request.header = unitree_api::msg::RequestHeader();
    request.header.identity = unitree_api::msg::RequestIdentity();
    request.header.identity.api_id = api_id;
    request.header.policy.noreply = true;
    return request;
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    const double x = clampFinite(msg->linear.x, max_linear_velocity_);
    const double y = clampFinite(msg->linear.y, max_lateral_velocity_);
    const double z = clampFinite(msg->angular.z, max_angular_velocity_);

    last_command_time_ = now();
    if (std::abs(x) < linear_deadband_ && std::abs(y) < linear_deadband_ &&
      std::abs(z) < angular_deadband_)
    {
      if (!stopped_) {
        publishStop("Zero /cmd_vel");
      }
      return;
    }

    auto request = makeRequest(kMoveApiId);
    request.parameter =
      "{\"x\":" + std::to_string(x) +
      ",\"y\":" + std::to_string(y) +
      ",\"z\":" + std::to_string(z) + "}";
    request_publisher_->publish(request);
    stopped_ = false;
  }

  void watchdogCallback()
  {
    const double elapsed = (now() - last_command_time_).seconds();
    if (!stopped_ && elapsed >= command_timeout_) {
      publishStop("No recent /cmd_vel command");
    }
  }

  void publishStop(const char * reason)
  {
    request_publisher_->publish(makeRequest(kStopMoveApiId));
    stopped_ = true;
    RCLCPP_INFO(get_logger(), "%s; sent StopMove", reason);
  }

  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr request_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Time last_command_time_;
  double max_linear_velocity_;
  double max_lateral_velocity_;
  double max_angular_velocity_;
  double command_timeout_;
  double linear_deadband_;
  double angular_deadband_;
  bool publish_stop_on_start_;
  bool stopped_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelBridge>());
  rclcpp::shutdown();
  return 0;
}
