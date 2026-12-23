#ifndef CAMERA_INPUT_NODE_HPP_
#define CAMERA_INPUT_NODE_HPP_

#include <atomic>
#include <list>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "app_config/app_config.hpp"
#include "camera.hpp"
#include "detector.hpp"
#include "light_tracker.hpp"

namespace Application
{

class CameraInputNode
{
public:
  explicit CameraInputNode(const app_config::AppConfig & app_config, bool enable_visualization);
  ~CameraInputNode();

  int run();
  void request_stop();

private:
  void visualize(
    const cv::Mat & img,
    const std::vector<auto_base::Detector::GreenLight> & detections,
    const std::list<auto_base::LightTarget*> & targets);

  std::unique_ptr<camera::Camera> camera_;
  std::unique_ptr<auto_base::Detector> detector_;
  std::unique_ptr<auto_base::LightTracker> tracker_;

  bool enable_visualization_{true};
  std::string window_name_{"camera_input_pipeline"};
  std::atomic<bool> quit_{false};
};

}  // namespace Application

#endif  // CAMERA_INPUT_NODE_HPP_
