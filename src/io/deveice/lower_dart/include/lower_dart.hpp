#ifndef IO__LOWERDART_HPP
#define IO__LOWERDART_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include "app_config/app_config.hpp"
#include "dart_protocol.hpp"
#include "serial/serial.h"

namespace io
{

// 飞镖状态视图（由新协议 0x20/0x21 帧填充）
struct DartToVision
{
  uint8_t mode = 1;    // 0=IDLE（不瞄不录） 1=AUTO_AIM（开自瞄且录像） 2=RECORD（仅录像）
  uint8_t status = 0;  // system_status 映射（0=NORMAL 1=BUSY 2=ERROR 3=ESTOP）
  uint8_t number = 1;  // 第 number 号飞镖（已发射计数）
  uint8_t dune = 0;    // 发射口状态：新协议无舱门字段，暂由 0x21 fire_locked 映射（1=禁止发射）
};

enum class DartMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  RECORD
};

struct DartState
{
  uint8_t mode;
  uint16_t number_count;   // 累计发射的飞镖计数
  uint8_t dune_status;     // 发射口/舱门情况（fire_locked 映射）
};

class Dart
{
public:
  Dart(const app_config::DartConfig & config);

  ~Dart();

  DartMode mode() const;
  DartState state() const;
  std::string str(DartMode mode) const;

  // 发送瞄准动作与停止动作，统一使用 V2 ACTION_CTRL 帧
  void send_aim(float yaw, float pitch = 0.0f);
  void send_aim_stop();

  // 兼容旧调用：target_status=0（丢失）发瞄准停止，否则发瞄准动作（yaw_error, pitch=0）
  void send(float yaw_error, int target_status);

  // 新协议通用发送：视觉端统一使用 Ver=V2，Seq 自动递增
  void send_frame(uint8_t type, const uint8_t * payload, size_t len);

  // 通信在线检测：最近 1s 内收到过任意帧视为在线（AimCmd 兜底即心跳）
  bool online() const;

  // 协议解析统计（丢帧/CRC 错误/重同步次数等）
  dart_proto::Parser::Stats proto_stats() const;

  // 根据时间戳查询最近邻的飞镖状态
  DartToVision get_nearest_state(std::chrono::steady_clock::time_point t);

private:
  serial::Serial serial_;
  std::mutex serial_mutex_;  // 保护串口读写操作
  std::atomic<bool> reconnecting_ = false;  // 重连标志

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  // 新协议解析器与发送序号
  dart_proto::Parser parser_;
  mutable std::mutex parser_mutex_;  // 保护 parser_（读线程喂字节 vs 外部读统计）
  std::atomic<uint8_t> tx_seq_{0};   // 发送帧序号，每帧递增
  uint8_t last_rx_seq_ = 0;
  bool has_rx_seq_ = false;
  uint64_t seq_gaps_ = 0;  // 接收序号跳变计数（丢帧）

  DartMode mode_ = DartMode::IDLE;
  DartState state_{};
  DartToVision latest_view_{};  // 最新状态视图

  // 在线检测
  std::atomic<std::chrono::steady_clock::time_point::rep> last_rx_time_{0};
  std::atomic<bool> ver_alarm_logged_ = false;

  // 维护飞镖状态历史队列，用于时间戳查询
  std::deque<std::pair<std::chrono::steady_clock::time_point, DartToVision>> timestamp_cache_;
  static constexpr size_t CACHE_SIZE = 100;  // 缓存最近100条记录

  void read_thread();
  void handle_frame(dart_proto::Frame frame);
  void write_frame(const uint8_t * frame, size_t len);
  void reconnect();
  void clean_old_data();  // 清理过时数据
};

}  // namespace io

#endif  // IO__LOWERDART_HPP
