#include "lower_dart.hpp"

#include "logger.hpp"

namespace io
{
namespace
{
constexpr size_t SERIAL_CHUNK = 256;         // 每次读串口的最大字节数
constexpr int64_t ONLINE_TIMEOUT_MS = 1000;  // 1s 内无帧视为离线
}  // namespace

Dart::Dart(const app_config::DartConfig & config)
{
  const std::string & com_port = config.com_port;

  utils::logger()->info("[Dart] com_port                = {}", com_port);
  utils::logger()->info("[Dart] baud                    = 115200 (HARDCODED)");

  try {
    serial_.setPort(com_port);
    serial_.open();
    serial_.setBaudrate(115200);
  } catch (const std::exception & e) {
    utils::logger()->error("[Dart] Failed to open serial: {}", e.what());
    throw;
  }

  thread_ = std::thread(&Dart::read_thread, this);
  utils::logger()->info("[Dart] Dart initialized.");
}

Dart::~Dart()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  serial_.close();
}

DartMode Dart::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

DartState Dart::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Dart::str(DartMode mode) const
{
  switch (mode) {
    case DartMode::IDLE:
      return "IDLE";
    case DartMode::AUTO_AIM:
      return "AUTO_AIM";
    case DartMode::RECORD:
      return "RECORD";
    default:
      return "INVALID";
  }
}

bool Dart::online() const
{
  const auto last = std::chrono::steady_clock::time_point(
    std::chrono::steady_clock::duration(last_rx_time_.load()));
  if (last == std::chrono::steady_clock::time_point()) {
    return false;  // 从未收到过数据
  }
  return std::chrono::steady_clock::now() - last <
         std::chrono::milliseconds(ONLINE_TIMEOUT_MS);
}

dart_proto::Parser::Stats Dart::proto_stats() const
{
  std::lock_guard<std::mutex> lock(parser_mutex_);
  return parser_.stats();
}

void Dart::send_aim(float yaw, float pitch)
{
  uint8_t frame[dart_proto::MAX_FRAME_SIZE];
  const uint8_t seq = tx_seq_.fetch_add(1);
  const size_t n = dart_proto::pack_action_aim(seq, yaw, pitch, frame, sizeof(frame));
  write_frame(frame, n);
}

void Dart::send_aim_stop()
{
  uint8_t frame[dart_proto::MAX_FRAME_SIZE];
  const uint8_t seq = tx_seq_.fetch_add(1);
  const size_t n = dart_proto::pack_action(seq, dart_proto::Action::AIM_STOP, frame, sizeof(frame));
  write_frame(frame, n);
}

void Dart::send(float yaw_error, int target_status)
{
  if (target_status == 0) {
    send_aim_stop();
  } else {
    send_aim(static_cast<float>(yaw_error), 0.0f);
  }
}

void Dart::send_frame(uint8_t type, const uint8_t * payload, size_t len)
{
  uint8_t frame[dart_proto::MAX_FRAME_SIZE];
  const uint8_t seq = tx_seq_.fetch_add(1);
  const size_t n = dart_proto::pack(type, seq, payload, len, frame, sizeof(frame));
  write_frame(frame, n);
}

void Dart::write_frame(const uint8_t * frame, size_t len)
{
  if (len == 0) {
    return;
  }
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (reconnecting_ || !serial_.isOpen()) {
    return;
  }
  try {
    serial_.write(frame, len);
  } catch (const std::exception & e) {
    utils::logger()->warn("[Dart] Failed to write serial: {}", e.what());
  }
}

void Dart::read_thread()
{
  utils::logger()->info("[Dart] read_thread started.");
  int error_count = 0;  // 连续串口读异常计数

  uint8_t chunk[SERIAL_CHUNK];

  while (!quit_) {
    // 读一块数据（短读也接受，剩余数据下一轮继续）
    size_t n = 0;
    bool read_error = false;
    {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      try {
        n = serial_.read(chunk, sizeof(chunk));
      } catch (const std::exception &) {
        read_error = true;
      }
    }

    if (read_error) {
      // 串口异常（拔线等），连续出错则触发重连
      if (++error_count > 100) {
        error_count = 0;
        utils::logger()->warn("[Dart] Too many read errors, attempting to reconnect...");
        reconnect();
      } else {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      continue;
    }
    error_count = 0;

    if (n == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }

    // 逐字节喂入协议解析器（解析器内部自动滑窗搜帧头、校验 CRC16/TAIL）
    {
      std::lock_guard<std::mutex> lock(parser_mutex_);
      for (size_t i = 0; i < n; ++i) {
        if (parser_.feed(chunk[i]) == dart_proto::Parser::Result::GOT_FRAME) {
          handle_frame(parser_.take_frame());
        }
      }
    }
  }

  utils::logger()->info("[Dart] read_thread stopped.");
}

void Dart::handle_frame(dart_proto::Frame frame)
{
  // 任何一帧都算在线信号
  last_rx_time_.store(std::chrono::steady_clock::now().time_since_epoch().count());

  // 版本告警（视觉端应收下位机 V1）
  if (frame.ver != dart_proto::VER_LOWER && !ver_alarm_logged_.exchange(true)) {
    utils::logger()->warn(
      "[Dart] Protocol version mismatch! received ver=0x{:02X}, expect 0x{:02X} (lower machine V1). "
      "Check both sides use the same protocol version.",
      frame.ver, dart_proto::VER_LOWER);
  }

  // Seq 丢帧检测
  if (has_rx_seq_) {
    const uint8_t expected = static_cast<uint8_t>(last_rx_seq_ + 1);
    if (frame.seq != expected) {
      ++seq_gaps_;
      utils::logger()->debug(
        "[Dart] Seq gap detected: expected 0x{:02X}, got 0x{:02X} (gap count: {})",
        expected, frame.seq, seq_gaps_);
    }
  }
  last_rx_seq_ = frame.seq;
  has_rx_seq_ = true;

  switch (frame.type) {
    case dart_proto::HEARTBEAT_ACK: {
      dart_proto::HeartbeatAck ack;
      if (dart_proto::decode_heartbeat_ack(frame, ack)) {
        const uint32_t uptime = ack.uptime_sec;  // packed 字段先拷贝，避免未对齐引用
        utils::logger()->debug(
          "[Dart] Heartbeat ack: device_state={}, ver=0x{:02X}, uptime={}s",
          static_cast<int>(ack.device_state), ack.protocol_version, uptime);
      } else {
        utils::logger()->warn("[Dart] HEARTBEAT_ACK payload size mismatch: {}", frame.payload.size());
      }
      break;
    }

    case dart_proto::SYS_STATUS: {
      dart_proto::SysStatus s;
      if (!dart_proto::decode_sys_status(frame, s)) {
        utils::logger()->warn("[Dart] SYS_STATUS payload size mismatch: {}", frame.payload.size());
        break;
      }
      std::lock_guard<std::mutex> lock(mutex_);

      state_.number_count = s.dart_number;
      state_.mode = static_cast<uint8_t>(s.mode);
      switch (s.mode) {
        case dart_proto::Mode::IDLE:
          mode_ = DartMode::IDLE;
          break;
        case dart_proto::Mode::AUTO_AIM:
          mode_ = DartMode::AUTO_AIM;
          break;
        case dart_proto::Mode::RECORD:
          mode_ = DartMode::RECORD;
          break;
        default:
          mode_ = DartMode::IDLE;
          utils::logger()->warn("[Dart] Invalid mode from lower: {}", static_cast<int>(s.mode));
          break;
      }

      latest_view_.mode = static_cast<uint8_t>(s.mode);
      latest_view_.status = static_cast<uint8_t>(s.system_status);
      latest_view_.number = s.dart_number;
      // dune 由 0x21 维护，此处不动
      timestamp_cache_.push_back({std::chrono::steady_clock::now(), latest_view_});
      clean_old_data();
      break;
    }

    case dart_proto::LAUNCHER_STATUS: {
      dart_proto::LauncherStatusFrame l;
      if (!dart_proto::decode_launcher_status(frame, l)) {
        utils::logger()->warn("[Dart] LAUNCHER_STATUS payload size mismatch: {}", frame.payload.size());
        break;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      state_.dune_status = l.fire_locked;  // 新协议无舱门字段，暂由 fire_locked 映射
      latest_view_.dune = l.fire_locked;
      utils::logger()->debug(
        "[Dart] Launcher: status={}, stage={}, motor={}, fire_locked={}",
        static_cast<int>(l.launcher_status), static_cast<int>(l.launcher_stage),
        l.motor_status, l.fire_locked);
      break;
    }

    case dart_proto::AIM_STATUS: {
      dart_proto::AimStatusFrame a;
      if (!dart_proto::decode_aim_status(frame, a)) {
        utils::logger()->warn("[Dart] AIM_STATUS payload size mismatch: {}", frame.payload.size());
        break;
      }
      const float yaw = a.yaw_pos, yaw_vel = a.yaw_vel;      // packed 字段先拷贝
      const float pitch = a.pitch_pos, pitch_vel = a.pitch_vel;
      utils::logger()->debug(
        "[Dart] Aim: yaw={:.3f}({:.2f}rad/s) pitch={:.3f}({:.2f}rad/s) status={}",
        yaw, yaw_vel, pitch, pitch_vel, static_cast<int>(a.aim_status));
      break;
    }

    case dart_proto::CTRL_STATUS: {
      dart_proto::CtrlStatusFrame c;
      if (!dart_proto::decode_ctrl_status(frame, c)) {
        utils::logger()->warn("[Dart] CTRL_STATUS payload empty");
        break;
      }
      utils::logger()->debug("[Dart] Ctrl state: {}", static_cast<int>(c.state));
      break;
    }

    case dart_proto::ERROR_ACK: {
      dart_proto::ErrorAck e;
      if (dart_proto::decode_error_ack(frame, e)) {
        const uint16_t detail = e.detail;  // packed 字段先拷贝
        utils::logger()->warn(
          "[Dart] Lower rejected frame 0x{:02X}: {} (0x{:02X}), detail=0x{:04X}",
          e.ref_type, dart_proto::error_name(e.error_code),
          static_cast<int>(e.error_code), detail);
      } else {
        utils::logger()->warn("[Dart] ERROR_ACK payload size mismatch: {}", frame.payload.size());
      }
      break;
    }

    default:
      utils::logger()->warn("[Dart] Unhandled frame type 0x{:02X} ({}), len={}",
                            frame.type, dart_proto::type_name(frame.type), frame.payload.size());
      break;
  }
}

void Dart::reconnect()
{
  reconnecting_ = true;  // 设置重连标志
  int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    utils::logger()->warn("[Dart] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    try {
      {
        std::lock_guard<std::mutex> lock(serial_mutex_);
        serial_.close();
      }
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } catch (...) {
    }

    try {
      {
        std::lock_guard<std::mutex> lock(serial_mutex_);
        serial_.open();
      }
      utils::logger()->info("[Dart] Reconnected serial successfully.");
      has_rx_seq_ = false;  // 重连后重新对齐接收序号
      break;
    } catch (const std::exception & e) {
      utils::logger()->warn("[Dart] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
  reconnecting_ = false;  // 清除重连标志
}

DartToVision Dart::get_nearest_state(std::chrono::steady_clock::time_point t)
{
  std::lock_guard<std::mutex> lock(mutex_);

  // 如果缓存为空，返回最新数据
  if (timestamp_cache_.empty()) {
    return latest_view_;
  }

  // 在缓存中查找距离时间戳 t 最近的数据
  auto min_diff = std::chrono::steady_clock::duration::max();
  DartToVision result = latest_view_;

  for (const auto & [ts, data] : timestamp_cache_) {
    auto diff = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::abs(ts - t));
    if (diff < min_diff) {
      min_diff = diff;
      result = data;
    }
  }

  return result;
}

void Dart::clean_old_data()
{
  auto now = std::chrono::steady_clock::now();
  auto threshold = std::chrono::seconds(5);  // 5秒过期时间

  // 移除超过5秒的旧数据
  while (!timestamp_cache_.empty() &&
         (now - timestamp_cache_.front().first) > threshold) {
    timestamp_cache_.pop_front();
  }

  // 如果缓存超过最大大小，移除最旧的元素
  while (timestamp_cache_.size() > CACHE_SIZE) {
    timestamp_cache_.pop_front();
  }
}

}  // namespace io
