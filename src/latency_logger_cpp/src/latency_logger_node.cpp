#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class LatencyLoggerNode : public rclcpp::Node
{
public:
  LatencyLoggerNode()
  : Node("latency_logger_cpp"), count_(0), sum_ms_(0.0)
  {
    sub_ = this->create_subscription<std_msgs::msg::String>(
      "/policy/action_chunk", 10,
      std::bind(&LatencyLoggerNode::chunk_cb, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
      "C++ LatencyLoggerNode listening on /policy/action_chunk...");
  }

private:
  void chunk_cb(const std_msgs::msg::String::SharedPtr msg)
  {
    const auto now_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();

    const std::string & data = msg->data;
    const auto pos = data.find("\"obs_wall\"");
    if (pos == std::string::npos) {
      return;
    }
    const auto colon = data.find(':', pos);
    if (colon == std::string::npos) {
      return;
    }

    try {
      const double obs_wall = std::stod(data.substr(colon + 1));
      const double rtt_ms = (now_s - obs_wall) * 1000.0;
      count_++;
      sum_ms_ += rtt_ms;
      const double avg_ms = sum_ms_ / static_cast<double>(count_);

      RCLCPP_INFO(this->get_logger(),
        "[chunk #%zu] rtt=%.1f ms | running_avg=%.1f ms",
        count_, rtt_ms, avg_ms);
    } catch (const std::exception & e) {
      RCLCPP_WARN(this->get_logger(), "Failed to parse obs_wall: %s", e.what());
    }
  }

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  size_t count_;
  double sum_ms_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LatencyLoggerNode>());
  rclcpp::shutdown();
  return 0;
}
