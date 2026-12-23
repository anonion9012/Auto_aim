#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "app_config/app_config.hpp"
#include "base_hit_node.hpp"
#include "logger.hpp"

int main(int argc, char ** argv)
{
  bool ros_initialized = false;
  try {
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    std::string config_path =
      std::filesystem::current_path().string() + "/src/config/dart.yaml";
    auto_base::BaseHitNodeOptions options;
    options.ros_node_name = "dart_full_pipeline_node";
    options.window_name = "dart_full_pipeline";

    for (size_t i = 1; i < args.size(); ++i) {
      const std::string & arg = args[i];
      if (arg == "-h" || arg == "--help") {
        std::cout
          << "用法: dart_full_pipeline_node [config.yaml] [--no-downlink] [--no-show]\n"
          << "  默认使用真实串口和 V2 协议解析器运行完整飞镖链路。\n"
          << "  --no-downlink  不依赖下位机下行消息；串口不可用时使用默认飞镖状态继续运行。\n"
          << "  --no-show      不创建可视化窗口。\n";
        return 0;
      }
      if (arg == "--no-downlink") {
        options.no_downlink = true;
      } else if (arg == "--no-show") {
        options.enable_visualization = false;
      } else if (!arg.empty() && arg[0] != '-') {
        config_path = arg;
      } else {
        throw std::runtime_error("未知参数: " + arg);
      }
    }

    rclcpp::init(
      argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    ros_initialized = true;

    auto_base::BaseHitNode app(app_config::AppConfig::load(config_path), options);
    const int ret = app.run();
    rclcpp::shutdown();
    return ret;
  } catch (const std::exception & e) {
    if (ros_initialized && rclcpp::ok()) {
      rclcpp::shutdown();
    }
    utils::logger()->error("[DartFullPipeline] 程序异常: {}", e.what());
    return 1;
  }
}
