#ifndef BASE_HIT_NODE_HPP_
#define BASE_HIT_NODE_HPP_

#include <atomic>
#include <chrono>
#include <memory>
#include <string>

#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ekf_residual_publisher.hpp"
#include "app_config/app_config.hpp"
#include "detector.hpp"
#include "camera.hpp"
#include "light_aimer.hpp"
#include "light_tracker.hpp"
#include "light_model.hpp"
#include "lower_dart.hpp"
#include "dart_simulator.hpp"
#include "performance_monitor.hpp"
#include "math_tools.hpp"
#include "autoaim_msgs/msg/basehit.hpp"

namespace auto_base
{

struct BaseHitNodeOptions
{
  bool enable_visualization = true;
  bool no_downlink = false;
  std::string ros_node_name = "base_hit_node";
  std::string window_name = "base_hit_pipeline";
};

class BaseHitNode
{
public:
  explicit BaseHitNode(
    const app_config::AppConfig & app_config,
    const BaseHitNodeOptions & options = {});
  ~BaseHitNode();

  int run();
  void request_stop();

private:
  io::DartToVision get_dart_state(std::chrono::steady_clock::time_point timestamp);
  void send_dart(float yaw_error, int target_status);
  void visualize(
    const cv::Mat & img,
    const std::vector<Detector::GreenLight> & detections);

  std::unique_ptr<camera::Camera> camera_;
  std::unique_ptr<Detector> detector_;
  std::unique_ptr<LightTracker> tracker_;
  std::unique_ptr<LightAimer> aimer_;
  std::unique_ptr<io::Dart> dart_;
  std::unique_ptr<io::DartSimulator> dart_sim_;
  rclcpp::Node::SharedPtr ros_node_;
  utils::EkfResidualPublisher ekf_residual_pub_;
  rclcpp::Publisher<autoaim_msgs::msg::Basehit>::SharedPtr hit_pub_;

  utils::PerformanceMonitor perf_monitor_;

  bool enable_visualization_{true};
  std::string window_name_{"base_hit_pipeline"};
  bool no_downlink_{false};

  std::atomic<bool> quit_{false};
  std::chrono::steady_clock::time_point start_time_;
};

}  // namespace base_hit

#endif  // BASE_HIT_NODE_HPP_
