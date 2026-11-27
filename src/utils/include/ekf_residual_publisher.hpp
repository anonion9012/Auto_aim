#pragma once

#include <chrono>

#include <rclcpp/rclcpp.hpp>

#include "autoaim_msgs/msg/ekf_residual_frame.hpp"
#include "ekf_residual.hpp"

namespace utils
{

class EkfResidualPublisher
{
public:
  void enable(bool enabled, rclcpp::Node & node);
  void enable(bool enabled, const char * node_name);

  explicit operator bool() const { return static_cast<bool>(publisher_); }

  void publish(const EkfResidualFrame & frame, const rclcpp::Time & stamp) const;
  void publish(
    const EkfResidualFrame & frame, std::chrono::steady_clock::time_point acquired_at) const;

private:
  rclcpp::Node::SharedPtr owned_node_;
  rclcpp::Publisher<autoaim_msgs::msg::EkfResidualFrame>::SharedPtr publisher_;
};

}  // namespace utils
