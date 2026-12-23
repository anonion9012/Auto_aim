#include "base_hit_node.hpp"

#include <csignal>
#include <exception>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "app_config/app_config.hpp"
#include "logger.hpp"

namespace auto_base
{

namespace
{
std::atomic<bool> g_stop_requested{false};
BaseHitNode * g_app_instance{nullptr};

void handle_signal(int)
{
  g_stop_requested.store(true);
  if (g_app_instance) {
    g_app_instance->request_stop();
  }
}
}  // namespace

BaseHitNode::BaseHitNode(
  const app_config::AppConfig & app_config,
  const BaseHitNodeOptions & options)
: enable_visualization_(options.enable_visualization),
  window_name_(options.window_name),
  no_downlink_(options.no_downlink),
  start_time_(std::chrono::steady_clock::now())
{
  g_app_instance = this;
  ros_node_ = std::make_shared<rclcpp::Node>(options.ros_node_name);
  ekf_residual_pub_.enable(app_config.debug.ekf_residual, *ros_node_);
  hit_pub_ = ros_node_->create_publisher<autoaim_msgs::msg::Basehit>(
    "center", rclcpp::QoS(10)
  );

  camera_ = std::make_unique<camera::Camera>(app_config.camera);

  detector_ = std::make_unique<Detector>(app_config.base_hit);

  tracker_ = std::make_unique<LightTracker>(app_config.light_tracker);

  aimer_ = std::make_unique<LightAimer>(app_config.light_aimer);

  if (!no_downlink_) {
    dart_ = std::make_unique<io::Dart>(app_config.dart);
    utils::logger()->info("[BaseHitNode] 使用 V2 飞镖通信");
  } else {
    utils::logger()->info("[BaseHitNode] 无下行消息模式已启用");
    try {
      dart_ = std::make_unique<io::Dart>(app_config.dart);
      utils::logger()->info("[BaseHitNode] 无下行消息模式：串口可用，仍发送上行命令");
    } catch (const std::exception & e) {
      dart_sim_ = std::make_unique<io::DartSimulator>();
      utils::logger()->warn(
        "[BaseHitNode] 无下行消息模式：串口不可用，使用模拟状态继续运行 ({})", e.what());
    }
  }

  // 初始化性能监控
  utils::PerformanceMonitor::Config perf_config;
  perf_config.enable_logging = true;
  perf_config.print_interval_sec = 5.0;
  perf_config.logger_name = "base_hit";
  perf_monitor_.set_config(perf_config);
  perf_monitor_.register_metric("detect");
  perf_monitor_.register_metric("track");
  perf_monitor_.register_metric("aim");
  perf_monitor_.register_metric("total");
  perf_monitor_.reset_all();

  utils::logger()->info("[BaseHitNode] 初始化完成, config: {}", app_config.source_path);
}

BaseHitNode::~BaseHitNode()
{
  request_stop();
  if (g_app_instance == this) {
    g_app_instance = nullptr;
  }
}

int BaseHitNode::run()
{
  // 设置信号处理
  std::signal(SIGINT, handle_signal);

  // 创建可视化窗口
  if (enable_visualization_) {
    try {
      cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
      cv::resizeWindow(window_name_, 1280, 720);
    } catch (const cv::Exception & e) {
      utils::logger()->warn("[BaseHitNode] 创建窗口失败: {}", e.what());
      enable_visualization_ = false;
    }
  }

  utils::logger()->info("[BaseHitNode] 开始运行主循环");

  int frame_count = 0;

  while (!quit_.load()) {
    if (g_stop_requested.load()) {
      utils::logger()->info("[BaseHitNode] 收到停止信号");
      break;
    }

    auto total_timer = perf_monitor_.create_timer("total");

    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    camera_->read(img, timestamp);

    if (quit_.load() || g_stop_requested.load() || img.empty()) {
      if (img.empty() && !quit_.load() && !g_stop_requested.load()) {
        utils::logger()->warn("[BaseHitNode] 读取到空图像");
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
      utils::logger()->warn("[BaseHitNode] 读取到空图像");
      continue;
    }

    // [2] 获取下位机数据（时间戳对齐）
    io::DartToVision dart_data = get_dart_state(timestamp);

    auto process_start = std::chrono::steady_clock::now();

    std::vector<Detector::GreenLight> detections;
    {
      auto detect_timer = perf_monitor_.create_timer("detect");
      detections = detector_->detect(bgr_img);
      detect_timer.set_success(true);
    }
    std::list<LightTarget*> targets;
    {
      auto track_timer = perf_monitor_.create_timer("track");
      // 加上处理延迟（35ms），让目标估计器预测到实际处理完成的时刻
      auto adjusted_timestamp = timestamp + std::chrono::milliseconds(35);
      utils::EkfResidualFrame residuals;
      targets = tracker_->track(
        detections, adjusted_timestamp, ekf_residual_pub_ ? &residuals : nullptr);
      ekf_residual_pub_.publish(residuals, timestamp);
      track_timer.set_success(true);
    }

    auto process_end = std::chrono::steady_clock::now();
    auto process_latency = utils::delta_time(process_end, process_start);

    float yaw_error = 0.0f;
    int target_status = 0;  // 0: Lost, 1: Found

    if (!targets.empty()) {
      auto aim_timer = perf_monitor_.create_timer("aim");

      // 使用第一个目标进行瞄准
      yaw_error = static_cast<float>(aimer_->aim(targets.front(), dart_data));
      target_status = 1;  // Found

      aim_timer.set_success(true);
    }

    // [6] 发送控制命令到下位机
    send_dart(yaw_error, target_status);

    // [7] 发布ROS消息（可选）
    if (hit_pub_ && !detections.empty()) {
      auto msg = autoaim_msgs::msg::Basehit{};
      msg.center_x = static_cast<float>(detections[0].center.x);
      msg.center_y = static_cast<float>(detections[0].center.y);
      msg.yaw_error = yaw_error;

      // 如果有追踪到的目标，发布目标信息
      if (!targets.empty()) {
        auto target = targets.front();
        Eigen::VectorXd target_state = target->ekf_x();
        msg.target_center_x = static_cast<float>(target_state[0]);
        msg.target_center_y = static_cast<float>(target_state[1]);
        msg.target_v_x = static_cast<float>(target_state[4]);
        msg.target_v_y = static_cast<float>(target_state[5]);
      }

      hit_pub_->publish(msg);
    }

    frame_count++;
    if (frame_count <= 5 || frame_count % 100 == 0) {
      utils::logger()->info(
        "[BaseHitNode] 帧{}: 处理延迟={:.2f}ms, 目标={}, yaw_error={:.3f}, dart={}",
        frame_count, process_latency * 1000.0, target_status, yaw_error,
        dart_ ? (dart_->online() ? "online" : "offline") : "sim");
    }

    // [8] 可视化
    if (enable_visualization_) {
      visualize(bgr_img, detections);
    }

    total_timer.set_success(true);
  }

  // 清理
  if (enable_visualization_) {
    cv::destroyWindow(window_name_);
  }

  utils::logger()->info("[BaseHitNode] 运行结束, 共处理{}帧", frame_count);
  return 0;
}

io::DartToVision BaseHitNode::get_dart_state(std::chrono::steady_clock::time_point timestamp)
{
  if (dart_) {
    if (!no_downlink_ || dart_->online()) {
      return dart_->get_nearest_state(timestamp);
    }
    return io::DartToVision{};
  }
  if (dart_sim_) {
    return dart_sim_->get_nearest_state(timestamp);
  }
  return io::DartToVision{};
}

void BaseHitNode::send_dart(float yaw_error, int target_status)
{
  if (dart_) {
    if (target_status == 0) {
      dart_->send_aim_stop();
    } else {
      dart_->send_aim(yaw_error, 0.0f);
    }
    return;
  }
  if (dart_sim_) {
    dart_sim_->send(yaw_error, target_status);
  }
}

void BaseHitNode::request_stop()
{
  if (!quit_.exchange(true)) {
    if (camera_) {
      camera_->stop();
    }
  }
}

void BaseHitNode::visualize(
  const cv::Mat & img,
  const std::vector<Detector::GreenLight> & detections)
{
  try {
    cv::Mat canvas;
    canvas = img.clone();

    // 绘制检测结果
    detector_->visualize(canvas, detections);

    cv::imshow(window_name_, canvas);

    int key = cv::waitKey(1);
    if (key == 27 || key == 'q') {  // ESC 或 q 退出
      quit_.store(true);
    }
  } catch (const std::exception & e) {
    utils::logger()->warn("[BaseHitNode] 可视化失败: {}", e.what());
  }
}

}  // namespace auto_base
