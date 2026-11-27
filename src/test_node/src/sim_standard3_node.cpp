#include "sim_client.hpp"
#include "sim_debug.hpp"
#include "app_config/app_config.hpp"
#include "ekf_residual_publisher.hpp"
#include "detect_node.hpp"
#include "solver_node.hpp"
#include "tracker.hpp"
#include "planner.hpp"
#include "shooter.hpp"
#include "draw_tools.hpp"

#include <rclcpp/rclcpp.hpp>
#include <autoaim_msgs/msg/gimbal_cmd.hpp>
#include <autoaim_msgs/msg/gimbal_state.hpp>
#include <yaml-cpp/yaml.h>
#include <condition_variable>
#include <filesystem>
#include <mutex>

namespace sim_standard3 {
namespace {
volatile std::sig_atomic_t stopped = 0;
void stop_signal(int) { stopped = 1; }

// Algorithm timestamps carry simulation seconds; never subtract them from wall-clock now().
Clock::time_point simulation_stamp(double seconds)
{
  return Clock::time_point(std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(seconds)));
}

struct Settings {
  std::string channel = "default";
  double control_hz = 100, state_timeout = .2, target_timeout = .2, frame_timeout = 2;
  double duration = 0;
  bool debug = true;

  explicit Settings(const YAML::Node & root)
  {
    const auto sim = root["sim"];
    if (!sim) throw std::runtime_error("Missing sim configuration");
    channel = sim["channel"].as<std::string>(channel);
    control_hz = sim["control_hz"].as<double>(control_hz);
    state_timeout = sim["state_timeout_s"].as<double>(state_timeout);
    target_timeout = sim["target_timeout_s"].as<double>(target_timeout);
    frame_timeout = sim["frame_timeout_s"].as<double>(frame_timeout);
    duration = sim["duration_s"].as<double>(duration);
    debug = sim["debug"].as<bool>(debug);
    for (double value : {control_hz, state_timeout, target_timeout, frame_timeout})
      if (!std::isfinite(value) || value <= 0) throw std::runtime_error("Invalid sim timing setting");
    if (!std::isfinite(duration) || duration < 0 || control_hz > 240 || state_timeout > .25)
      throw std::runtime_error("control_hz must be <=240; state_timeout_s must be <=0.25");
  }
};

app_config::SolverConfig frame_calibration(const Json & metadata)
{
  app_config::SolverConfig result;
  const auto & camera = metadata.at("camera");
  const auto k = camera.at("K").get<std::vector<double>>();
  if (k.size() != 9 || k[0] <= 0 || k[4] <= 0)
    throw std::runtime_error("Invalid camera intrinsics");
  result.camera_intri.focal_length = {k[0], k[4]};
  result.camera_intri.principal_point = {k[2], k[5]};
  result.camera_intri.disto_param = camera.at("distortion").get<std::vector<double>>();
  result.coord_converter.rotation_matrix_camera_to_gimbal =
    camera.at("R_camera2gimbal").get<std::vector<double>>();
  result.coord_converter.rotation_matrix_gimbal_to_imu = {1,0,0, 0,1,0, 0,0,1};
  result.coord_converter.t_camera_to_gimbal = camera.at("t_camera2gimbal").get<std::vector<double>>();
  if (result.camera_intri.disto_param.size() != 5 ||
      result.coord_converter.rotation_matrix_camera_to_gimbal.size() != 9 ||
      result.coord_converter.t_camera_to_gimbal.size() != 3)
    throw std::runtime_error("Invalid camera calibration dimensions");
  return result;
}

struct Observation {
  SimImage frame;
  std::optional<tracker::TargetVariant> target;
  cv::Mat annotated;
};

class SimulationApp {
public:
  SimulationApp(app_config::AppConfig config, Settings settings)
  : config_(std::move(config)), settings_(std::move(settings)),
    client_(settings_.channel, settings_.state_timeout, settings_.frame_timeout),
    detector_(config_.detector), planner_(config_.planner), shooter_(config_.shooter)
  {
    ros_node_ = std::make_shared<rclcpp::Node>("sim_standard3_node", "/sim",
      rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false));
    ekf_residual_pub_.enable(config_.debug.ekf_residual, *ros_node_);
    command_pub_ = ros_node_->create_publisher<autoaim_msgs::msg::GimbalCmd>("gimbal_cmd", 10);
    state_pub_ = ros_node_->create_publisher<autoaim_msgs::msg::GimbalState>("gimbal_state", 10);
    if (settings_.debug) debug_ = std::make_unique<rm_sim::DebugClient>(settings_.channel);
  }

  ~SimulationApp() { finish(); }

  void run()
  {
    worker_ = std::thread([this] { vision_loop(); });
    const auto begin = Clock::now();
    auto next_command = begin, last_state = begin;
    Json context;
    std::string last_debug;
    unsigned frames = 0;
    while (!stopped && (settings_.duration == 0 ||
           std::chrono::duration<double>(Clock::now() - begin).count() < settings_.duration)) {
      if (client_.poll_state()) {
        last_state = Clock::now();
        publish_state();
        const auto next_context = LocalSimClient::context(client_.state());
        if (context != next_context) {
          context = next_context;
          std::lock_guard<std::mutex> lock(mutex_);
          pending_.reset();
          observation_.reset();
          last_debug.clear();
          utils::logger()->info("[SimStandard3] New context: session={}, robot={}",
            client_.state().at("session_id").get<std::string>(),
            client_.state().at("appearance").at("robot").get<std::string>());
        }
      }
      if (Clock::now() - last_state > 5s) throw std::runtime_error("Simulator state stopped");

      std::optional<Observation> observation;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!error_.empty()) throw std::runtime_error(error_);
        observation = observation_;
      }
      if (Clock::now() >= next_command) {
        command(observation, context);
        next_command = Clock::now() + std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(1 / settings_.control_hz));
      }
      if (debug_ && observation && observation->target &&
          LocalSimClient::context(observation->frame.metadata) == context &&
          observation->frame.metadata.at("request_id") != last_debug) {
        const auto x = std::visit([](const auto & target) { return target.ekf_x(); }, *observation->target);
        const auto origin = observation->frame.metadata.at("gimbal").at("origin");
        // Solver world is centred on the gimbal. Debug world is centred on the ground.
        debug_->submit_center(observation->frame.metadata,
          {x[0] + origin[0].get<double>(), x[2] + origin[1].get<double>(), x[4] + origin[2].get<double>()});
        debug_->submit_image(observation->frame.metadata, observation->annotated);
        last_debug = observation->frame.metadata.at("request_id").get<std::string>();
      }
      if (debug_ && !debug_->last_error().empty()) throw std::runtime_error(debug_->last_error());

      client_.request_frame();
      SimImage frame;
      if (client_.try_frame(frame) && !frame.metadata.at("paused").get<bool>()) {
        ++frames;
        std::lock_guard<std::mutex> lock(mutex_);
        pending_ = std::move(frame); // Only the latest unprocessed frame is retained.
        ready_.notify_one();
      }
      std::this_thread::sleep_for(2ms);
    }
    finish();
    if (!frames) throw std::runtime_error("No camera frames received; start graphical rm_aim_sim");
    utils::logger()->info("[SimStandard3] Exited after {} camera frames", frames);
  }

private:
  app_config::AppConfig config_;
  Settings settings_;
  LocalSimClient client_; // This main thread alone owns control/state/camera I/O.
  armor_auto_aim::Detector detector_;
  plan::Planner planner_;
  shooter::Shooter shooter_;
  std::unique_ptr<rm_sim::DebugClient> debug_;
  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable ready_;
  bool closing_ = false;
  std::string error_;
  std::optional<SimImage> pending_;
  std::optional<Observation> observation_;
  rclcpp::Node::SharedPtr ros_node_;
  utils::EkfResidualPublisher ekf_residual_pub_;
  rclcpp::Publisher<autoaim_msgs::msg::GimbalCmd>::SharedPtr command_pub_;
  rclcpp::Publisher<autoaim_msgs::msg::GimbalState>::SharedPtr state_pub_;

  std_msgs::msg::Header simulation_header() const
  {
    std_msgs::msg::Header header;
    header.stamp = rclcpp::Time(static_cast<int64_t>(
      std::llround(client_.state().at("sim_time").get<double>() * 1e9)), RCL_ROS_TIME);
    header.frame_id = "rm_world";
    return header;
  }

  void publish_command(const Json & command)
  {
    if (command.empty()) return;
    auto msg = autoaim_msgs::msg::GimbalCmd{};
    msg.header = simulation_header();
    msg.control = command.at("control").get<bool>();
    msg.fire_advice = command.at("fire").get<bool>();
    msg.yaw = command.at("yaw").get<float>();
    msg.pitch = command.at("pitch").get<float>();
    msg.yaw_vel = command.at("yaw_vel").get<float>();
    msg.pitch_vel = command.at("pitch_vel").get<float>();
    msg.yaw_acc = command.at("yaw_acc").get<float>();
    msg.pitch_acc = command.at("pitch_acc").get<float>();
    command_pub_->publish(msg);
  }

  void publish_state()
  {
    const auto & state = client_.state();
    const auto & g = state.at("gimbal");
    const auto & q = g.at("quaternion_wxyz");
    auto msg = autoaim_msgs::msg::GimbalState{};
    msg.header = simulation_header();
    msg.yaw = g.at("yaw").get<float>();
    msg.pitch = g.at("pitch").get<float>();
    msg.yaw_vel = g.at("yaw_vel").get<float>();
    msg.pitch_vel = g.at("pitch_vel").get<float>();
    msg.bullet_speed = state.at("weapon").at("speed").get<float>();
    msg.bullet_count = std::min<uint64_t>(state.at("stats").at("fired").get<uint64_t>(), 65535);
    msg.orientation.w = q.at(0).get<double>();
    msg.orientation.x = q.at(1).get<double>();
    msg.orientation.y = q.at(2).get<double>();
    msg.orientation.z = q.at(3).get<double>();
    state_pub_->publish(msg);
  }

  void finish()
  {
    { std::lock_guard<std::mutex> lock(mutex_);
      if (closing_) return;
      closing_ = true; pending_.reset(); }
    ready_.notify_one();
    try { publish_command(client_.send(false, 0, 0)); } catch (...) {}
    if (worker_.joinable()) worker_.join();
  }

  void command(const std::optional<Observation> & observation, const Json & context)
  {
    if (client_.state().empty()) return;
    const auto & state = client_.state();
    const auto & g = state.at("gimbal");
    io::GimbalState gs{g.at("yaw"), g.at("yaw_vel"), g.at("pitch"), g.at("pitch_vel"),
      state.at("weapon").at("speed"), 0};
    plan::Plan result;
    result.yaw = gs.yaw;
    result.pitch = gs.pitch;
    if (observation && observation->target && client_.fresh() &&
        !state.at("paused").get<bool>() && state.at("ipc").at("enabled").get<bool>() &&
        state.at("health").at("alive").get<bool>() &&
        LocalSimClient::context(observation->frame.metadata) == context &&
        std::chrono::duration<double>(Clock::now() - observation->frame.received).count() <= settings_.target_timeout) {
      const double now = state.at("sim_time");
      const double sample = observation->frame.metadata.at("sim_time");
      if (now - sample >= -.1 && now - sample <= settings_.target_timeout) {
        auto target = *observation->target;
        const double omega = std::visit([](const auto & t) { return std::abs(t.ekf_x()[7]); }, target);
        const double delay = state.at("weapon").at("delay").get<double>() +
          (omega > config_.planner.decision_speed ? config_.planner.high_speed_delay_time :
                                                   config_.planner.low_speed_delay_time);
        std::visit([&](auto & t) { t.predict(simulation_stamp(std::max(now, sample) + delay)); }, target);
        // Bypass only the optional overload's wall-clock prediction; use the unchanged MPC.
        result = planner_.plan(target, gs.bullet_speed);
        result.fire = result.fire && config_.shooter.auto_fire &&
          shooter_.checkfire(result.yaw, result.pitch, gs, target);
      }
    }
    publish_command(client_.send(result.control, result.yaw, result.pitch, result.yaw_vel, result.pitch_vel,
      result.yaw_acc, result.pitch_acc, result.fire));
  }

  void vision_loop()
  {
    try {
      Json context;
      double previous_time = -1;
      std::unique_ptr<solver::Solver> solver;
      std::unique_ptr<tracker::Tracker> tracker;
      for (;;) {
        SimImage frame;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          ready_.wait(lock, [&] { return closing_ || pending_.has_value(); });
          if (closing_) return;
          frame = std::move(*pending_);
          pending_.reset();
        }
        const auto next_context = LocalSimClient::context(frame.metadata);
        if (context != next_context) {
          context = next_context;
          previous_time = -1;
          solver = std::make_unique<solver::Solver>(frame_calibration(frame.metadata));
          tracker = std::make_unique<tracker::Tracker>(config_.tracker, *solver);
        }
        const double time = frame.metadata.at("sim_time");
        if (time <= previous_time) continue;
        previous_time = time;
        const auto q = frame.metadata.at("gimbal").at("quaternion_wxyz");
        solver->updateIMU(Eigen::Quaterniond(q[0], q[1], q[2], q[3]), time);
        // Both existing YOLO implementations accept BGR; transport already converted RGB/RGBA.
        auto armors = detector_.detect(frame.bgr);
        std::list<armor_auto_aim::Armor> armor_list(armors.begin(), armors.end());
        const auto stamp = simulation_stamp(time);
        utils::EkfResidualFrame residuals;
        auto targets = tracker->track(
          armor_list, stamp, true, ekf_residual_pub_ ? &residuals : nullptr);
        if (!residuals.empty()) {
          const auto stamp_ns = static_cast<int64_t>(std::llround(time * 1e9));
          ekf_residual_pub_.publish(residuals, rclcpp::Time(stamp_ns, RCL_ROS_TIME));
        }
        Observation observation;
        observation.frame = std::move(frame);
        if (!targets.empty()) observation.target = targets.front();
        if (settings_.debug) {
          observation.annotated = observation.frame.bgr.clone();
          for (const auto & armor : armors)
            utils::draw_quadrangle_with_corners(observation.annotated, armor.points);
          for (const auto & target : targets)
            std::visit([&](const auto & t) {
              for (const auto & xyza : t.armor_xyza_list()) {
                const auto points = solver->getYawOptimizer()->reproject_armor_out(
                  xyza.template head<3>(), xyza[3], t.armor_type, t.name);
                if (std::all_of(points.begin(), points.end(), [](const auto & p) {
                    return std::isfinite(p.x) && std::isfinite(p.y) &&
                      std::abs(p.x) < 1e6 && std::abs(p.y) < 1e6;
                  }))
                  utils::draw_quadrangle_with_corners(observation.annotated, points, utils::colors::CYAN);
              }
            }, target);
          cv::putText(observation.annotated, "Tracker: " + tracker->state(), {12, 30},
            cv::FONT_HERSHEY_SIMPLEX, .7, {0,255,0}, 2);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        observation_ = std::move(observation);
      }
    } catch (const std::exception & error) {
      std::lock_guard<std::mutex> lock(mutex_);
      error_ = error.what();
    }
  }
};
} // namespace
} // namespace sim_standard3

int main(int argc, char ** argv)
{
  using namespace sim_standard3;
  try {
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    std::string path = SIM_DEFAULT_CONFIG;
    for (size_t i = 1; i < args.size(); ++i) {
      const std::string & arg = args[i];
      if (arg == "--help") {
        std::cout << "sim_standard3_node [config.yaml] [--channel=name] [--duration=seconds] [--no-fire] [--ros-args ...]\n";
        return 0;
      }
      if (arg.compare(0, 2, "--") != 0) path = arg;
    }
    path = std::filesystem::absolute(path).string();
    auto config = app_config::AppConfig::load(path);
    Settings settings(YAML::LoadFile(path));
    for (size_t i = 1; i < args.size(); ++i) {
      const std::string & arg = args[i];
      if (arg == "--no-fire") config.shooter.auto_fire = false;
      else if (arg.compare(0, 10, "--channel=") == 0) settings.channel = arg.substr(10);
      else if (arg.compare(0, 11, "--duration=") == 0) {
        settings.duration = std::stod(arg.substr(11));
        if (!std::isfinite(settings.duration) || settings.duration < 0)
          throw std::runtime_error("Invalid duration");
      } else if (arg.compare(0, 2, "--") == 0) throw std::runtime_error("Unknown option: " + arg);
    }
    const auto directory = std::filesystem::path(path).parent_path();
    for (auto * model : {&config.detector.yolov5.yolov5_model_path,
                        &config.detector.yolo11.yolo11_model_path, &config.detector.classifier.classify_model})
      if (!model->empty() && std::filesystem::path(*model).is_relative())
        *model = (directory / *model).lexically_normal().string();
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, stop_signal);
    std::signal(SIGTERM, stop_signal);
    {
      SimulationApp app(std::move(config), std::move(settings));
      app.run();
    }
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    if (rclcpp::ok()) rclcpp::shutdown();
    std::cerr << "[SimStandard3] " << error.what() << '\n';
    return 1;
  }
}
