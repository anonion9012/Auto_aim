#include <filesystem>
#include <exception>
#include <string>

#include <opencv2/core/utility.hpp>
#include <rclcpp/rclcpp.hpp>

#include "app_config/app_config.hpp"
#include "base_hit_node.hpp"
#include "logger.hpp"

int main(int argc, char ** argv)
{
  const std::string keys =
    "{help h usage ? | | 输出命令行参数说明}"
    "{@config-path   | | YAML配置文件路径}";

  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  std::string config_path =
    std::filesystem::current_path().string() + "/src/config/dart.yaml";
  if (cli.has("@config-path")) {
    config_path = cli.get<std::string>("@config-path");
  }

  rclcpp::init(argc, argv);

  try {
    auto_base::BaseHitNode app(app_config::AppConfig::load(config_path));
    const int ret = app.run();
    rclcpp::shutdown();
    return ret;
  } catch (const std::exception & e) {
    utils::logger()->error("[BaseHitNode] 程序异常: {}", e.what());
    return 1;
  }
}
