#include "ekf_residual_publisher.hpp"

namespace utils
{

void EkfResidualPublisher::enable(bool enabled, rclcpp::Node & node)
{
  if (enabled) {
    publisher_ = node.create_publisher<autoaim_msgs::msg::EkfResidualFrame>("debug/ekf_residual", 10);
  }
}

void EkfResidualPublisher::enable(bool enabled, const char * node_name)
{
  if (enabled) {
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    auto options = rclcpp::NodeOptions()
      .context(context)
      .start_parameter_services(false)
      .start_parameter_event_publisher(false);
    owned_node_ = std::make_shared<rclcpp::Node>(node_name, options);
    enable(true, *owned_node_);
  }
}

void EkfResidualPublisher::publish(const EkfResidualFrame & frame, const rclcpp::Time & stamp) const
{
  if (!publisher_ || frame.empty()) {
    return;
  }

  autoaim_msgs::msg::EkfResidualFrame msg;
  msg.header.stamp = stamp;
  msg.updates.reserve(frame.size());
  for (const auto & update : frame) {
    auto & output = msg.updates.emplace_back();
    output.source = update.source;
    output.components.reserve(update.components.size());
    for (const auto & component : update.components) {
      auto & value = output.components.emplace_back();
      value.name = component.name;
      value.unit = component.unit;
      value.value = component.value;
    }
  }
  publisher_->publish(msg);
}

void EkfResidualPublisher::publish(
  const EkfResidualFrame & frame, std::chrono::steady_clock::time_point acquired_at) const
{
  if (!publisher_ || frame.empty()) {
    return;
  }

  const auto elapsed = std::chrono::steady_clock::now() - acquired_at;
  const auto stamp = std::chrono::system_clock::now().time_since_epoch() - elapsed;
  const auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(stamp).count();
  publish(frame, rclcpp::Time(nanoseconds, RCL_SYSTEM_TIME));
}

}  // namespace utils
