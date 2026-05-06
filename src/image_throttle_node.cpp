// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
// ********************************************************************************************************************

// Lightweight image throttle for Foxglove/debug camera streams.
//
// Subscribes to a configurable sensor_msgs::msg::Image input topic and republishes
// at most one frame per configured period to a configurable output topic. The node
// is intended for debug visualization paths where Foxglove does not need the
// full-rate camera stream.
//
// Input and output QoS reliability are configurable independently so the throttle
// can sit between BEST_EFFORT camera publishers, AI subscribers, and Foxglove
// debug image subscriptions without forcing RELIABLE image transport.

#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace
{

rclcpp::QoS make_qos(const std::string & reliability, int64_t depth, const rclcpp::Logger & logger)
{
  const auto safe_depth = std::max<int64_t>(depth, 1);
  auto qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(safe_depth)));
  qos.durability_volatile();

  if (reliability == "best_effort") {
    qos.best_effort();
  } else if (reliability == "reliable") {
    qos.reliable();
  } else {
    RCLCPP_WARN(logger, "Unsupported QoS reliability '%s'; using reliable.", reliability.c_str());
    qos.reliable();
  }

  return qos;
}

}  // namespace

class ImageThrottleNode : public rclcpp::Node
{
public:
  explicit ImageThrottleNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("image_throttle_node", options)
  {
    const auto input_topic = this->declare_parameter<std::string>("input_topic", "/image_raw");
    const auto output_topic =
      this->declare_parameter<std::string>("output_topic", "/image_raw_throttled");
    const auto fps = this->declare_parameter<double>("fps", 10.0);
    const auto qos_depth = this->declare_parameter<int64_t>("qos_depth", 1);
    const auto input_qos_reliability =
      this->declare_parameter<std::string>("input_qos_reliability", "best_effort");
    const auto output_qos_reliability =
      this->declare_parameter<std::string>("output_qos_reliability", "best_effort");

    const auto safe_fps = std::max(fps, 0.001);
    throttle_period_ = rclcpp::Duration::from_seconds(1.0 / safe_fps);

    publisher_ = this->create_publisher<sensor_msgs::msg::Image>(
      output_topic, make_qos(output_qos_reliability, qos_depth, this->get_logger()));

    subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      input_topic, make_qos(input_qos_reliability, qos_depth, this->get_logger()),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        const auto now = this->get_clock()->now();
        if (
          last_publish_time_.nanoseconds() != 0 && (now - last_publish_time_) < throttle_period_) {
          return;
        }
        last_publish_time_ = now;
        publisher_->publish(*msg);
      });

    RCLCPP_INFO(
      this->get_logger(),
      "Throttling %s to %s at %.3f fps (input QoS: %s, output QoS: %s, depth: %ld)",
      input_topic.c_str(), output_topic.c_str(), safe_fps, input_qos_reliability.c_str(),
      output_qos_reliability.c_str(), std::max<int64_t>(qos_depth, 1));
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::Time last_publish_time_;
  rclcpp::Duration throttle_period_{0, 0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImageThrottleNode>());
  rclcpp::shutdown();
  return 0;
}
