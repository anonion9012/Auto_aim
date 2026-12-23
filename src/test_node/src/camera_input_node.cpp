#include "camera_input_node.hpp"

#include <chrono>
#include <csignal>
#include <exception>
#include <filesystem>
#include <iostream>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "app_config/app_config.hpp"
#include "logger.hpp"

namespace Application
{

namespace
{
std::atomic<bool> g_stop_requested{false};
CameraInputNode * g_app_instance{nullptr};

void handle_signal(int)
{
  g_stop_requested.store(true);
  if (g_app_instance) {
    g_app_instance->request_stop();
  }
}
}  // namespace

CameraInputNode::CameraInputNode(
  const app_config::AppConfig & app_config,
  bool enable_visualization)
: enable_visualization_(enable_visualization)
{
  g_app_instance = this;

  camera_ = std::make_unique<camera::Camera>(app_config.camera);
  detector_ = std::make_unique<auto_base::Detector>(app_config.base_hit);
  tracker_ = std::make_unique<auto_base::LightTracker>(app_config.light_tracker);

  utils::logger()->info("[CameraInputNode] 初始化完成, config: {}", app_config.source_path);
}

CameraInputNode::~CameraInputNode()
{
  request_stop();
  if (g_app_instance == this) {
    g_app_instance = nullptr;
  }
}

int CameraInputNode::run()
{
  std::signal(SIGINT, handle_signal);

  if (enable_visualization_) {
    try {
      cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
      cv::resizeWindow(window_name_, 1280, 720);
    } catch (const cv::Exception & e) {
      utils::logger()->warn("[CameraInputNode] 创建窗口失败: {}", e.what());
      enable_visualization_ = false;
    }
  }

  utils::logger()->info("[CameraInputNode] 开始运行相机输入链路");

  int frame_count = 0;

  while (!quit_.load()) {
    if (g_stop_requested.load()) {
      utils::logger()->info("[CameraInputNode] 收到停止信号");
      break;
    }

    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    camera_->read(img, timestamp);

    if (quit_.load() || g_stop_requested.load() || img.empty()) {
      if (img.empty() && !quit_.load() && !g_stop_requested.load()) {
        utils::logger()->warn("[CameraInputNode] 读取到空图像");
      }
      break;
    }

    cv::Mat bgr_img;
    if (camera_->camera_type() == "mindvision") {
      cv::cvtColor(img, bgr_img, cv::COLOR_RGB2BGR);
    } else {
      bgr_img = img;
    }

    if (bgr_img.empty()) {
      utils::logger()->warn("[CameraInputNode] 读取到空图像");
      continue;
    }

    const auto detections = detector_->detect(bgr_img);
    const auto adjusted_timestamp = timestamp + std::chrono::milliseconds(35);
    const auto targets = tracker_->track(detections, adjusted_timestamp);

    frame_count++;
    if (frame_count <= 5 || frame_count % 100 == 0) {
      utils::logger()->info(
        "[CameraInputNode] 帧{}: 检测={}, 追踪={}, 状态={}",
        frame_count, detections.size(), targets.size(), tracker_->state());
    }

    if (enable_visualization_) {
      visualize(bgr_img, detections, targets);
    }
  }

  if (enable_visualization_) {
    cv::destroyWindow(window_name_);
  }

  utils::logger()->info("[CameraInputNode] 运行结束, 共处理{}帧", frame_count);
  return 0;
}

void CameraInputNode::request_stop()
{
  if (!quit_.exchange(true)) {
    if (camera_) {
      camera_->stop();
    }
  }
}

void CameraInputNode::visualize(
  const cv::Mat & img,
  const std::vector<auto_base::Detector::GreenLight> & detections,
  const std::list<auto_base::LightTarget*> & targets)
{
  try {
    cv::Mat canvas = img.clone();
    detector_->visualize(canvas, detections);

    const std::string state_text = "Tracker: " + tracker_->state();
    cv::putText(
      canvas, state_text, cv::Point(10, 65),
      cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);

    for (const auto * target : targets) {
      if (!target) {
        continue;
      }
      const Eigen::VectorXd state = target->ekf_x();
      cv::circle(
        canvas,
        cv::Point(static_cast<int>(state[0]), static_cast<int>(state[1])),
        5, cv::Scalar(0, 255, 0), -1);
    }

    cv::imshow(window_name_, canvas);

    const int key = cv::waitKey(1);
    if (key == 27 || key == 'q') {
      quit_.store(true);
    }
  } catch (const std::exception & e) {
    utils::logger()->warn("[CameraInputNode] 可视化失败: {}", e.what());
  }
}

}  // namespace Application

int main(int argc, char ** argv)
{
  std::string config_path =
    std::filesystem::current_path().string() + "/src/config/dart.yaml";
  bool enable_visualization = true;

  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "-h" || arg == "--help") {
      std::cout
        << "用法: camera_input_node [config.yaml] [--no-show]\n"
        << "  仅启动相机、检测模型与追踪器，不启动瞄准和飞镖通信。\n";
      return 0;
    }
    if (arg == "--no-show") {
      enable_visualization = false;
    } else if (!arg.empty() && arg[0] != '-') {
      config_path = arg;
    } else {
      std::cerr << "未知参数: " << arg << "\n";
      return 1;
    }
  }

  std::signal(SIGINT, Application::handle_signal);

  try {
    Application::CameraInputNode app(
      app_config::AppConfig::load(config_path), enable_visualization);
    return app.run();
  } catch (const std::exception & e) {
    utils::logger()->error("[CameraInputNode] 程序异常: {}", e.what());
    return 1;
  }
}
