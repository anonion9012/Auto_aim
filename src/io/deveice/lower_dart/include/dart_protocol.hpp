#ifndef IO__LOWERDART__DART_PROTOCOL_HPP
#define IO__LOWERDART__DART_PROTOCOL_HPP

// ===================================================================================
// 飞镖通用通信协议 V2 实现
//
// 帧格式：
//   SOF1('D') SOF2('V') | Ver(1) | Type(1) | Seq(1) | Len(1) | Payload(N) |
//   CRC16(2) | TAIL('D')
//
// - Ver：视觉端 V2 = 0x02，下位机 V1 = 0x01，不一致产生版本告警
// - CRC16：CCITT-FALSE（多项式 0x1021，初值 0xFFFF），校验范围 Ver..Payload，
//   不含 SOF1/SOF2、CRC16 自身、TAIL；传输顺序高字节在前
// - Seq：每发一帧递增，0xFF 后回绕到 0
//
// 本文件只依赖标准库，可独立编译与单测。
// ===================================================================================

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace io
{
namespace dart_proto
{

// ============================ 帧格式常量 ============================
constexpr uint8_t SOF1 = 'D';
constexpr uint8_t SOF2 = 'V';
constexpr uint8_t TAIL = 'D';
constexpr uint8_t VER_LOWER = 0x01;   // 下位机使用 V1
constexpr uint8_t VER_VISION = 0x02;  // 视觉端使用 V2
constexpr uint8_t MAX_PAYLOAD = 255;
constexpr size_t HEADER_SIZE = 6;   // SOF1 SOF2 Ver Type Seq Len
constexpr size_t CRC_SIZE = 2;
constexpr size_t FRAME_OVERHEAD = HEADER_SIZE + CRC_SIZE + 1;  // + TAIL = 9
constexpr size_t MAX_FRAME_SIZE = FRAME_OVERHEAD + MAX_PAYLOAD;

// ============================ 帧类型 ============================
enum Type : uint8_t
{
  HEARTBEAT_REQ   = 0x01,  // 心跳请求      上 → 下
  HEARTBEAT_ACK   = 0x02,  // 心跳应答      下 → 上
  MODE_CTRL       = 0x10,  // 模式控制      上 → 下
  DEV_MODE        = 0x11,  // 开发者模式    上 → 下
  PHASE_CTRL      = 0x12,  // 阶段控制      上 → 下
  ACTION_CTRL     = 0x13,  // 动作控制      上 → 下
  SYS_STATUS      = 0x20,  // 系统状态      下 → 上
  LAUNCHER_STATUS = 0x21,  // 发射机构状态  下 → 上
  AIM_STATUS      = 0x22,  // 瞄准机构状态  下 → 上
  CTRL_STATUS     = 0x24,  // 控制状态      下 → 上
  ERROR_ACK       = 0x7F,  // 错误应答      下 → 上
};

// ============================ 枚举定义 ============================
// 注：以下枚举值与协议 PDF 中图片表格对应，PDF 表格为图片无法机读，
//     数值沿用飞书上一版本定义，请对照《新协议.pdf》核实。
enum class Mode : uint8_t
{
  IDLE     = 0,  // 不瞄不录
  AUTO_AIM = 1,  // 开自瞄且录像
  RECORD   = 2,  // 仅录像
};

enum class DevEnable : uint8_t
{
  DISABLE = 0,
  ENABLE  = 1,
};

enum class Phase : uint8_t
{
  IDLE       = 0,  // 空闲
  PREPARE    = 1,  // 赛前准备
  SELF_CHECK = 2,  // 自检
  READY      = 3,  // 待发射（仅此阶段允许 FIRE）
  FIRING     = 4,  // 发射中
  RESET      = 5,  // 复位
};

enum class Action : uint8_t
{
  FIRE     = 0,  // 发射，参数：shot_speed（float32）
  AIM      = 1,  // 瞄准，参数：yaw（float32）+ pitch（float32）
  AIM_STOP = 2,  // 瞄准停止，无参数
  ESTOP    = 3,  // 急停，无参数；最高优先级，不依赖普通任务队列
};

enum class DeviceState : uint8_t
{
  ONLINE = 0,
  BUSY   = 1,
  FAULT  = 2,
};

enum class SystemStatus : uint8_t
{
  NORMAL = 0,
  BUSY   = 1,
  ERROR  = 2,
  ESTOP  = 3,
};

enum class HeartbeatStatus : uint8_t
{
  TIMEOUT = 0,  // 心跳超时（离线）
  OK      = 1,  // 心跳正常（在线）
};

enum class LauncherStatus : uint8_t
{
  STOP   = 0,
  MANUAL = 1,
  AUTO   = 2,
  RESET  = 3,
  FULL   = 4,  // 满蓄力
};

enum class LauncherStage : uint8_t
{
  START  = 0,
  CHARGE = 1,
  LOAD   = 2,
  SAFETY = 3,
  READY  = 4,
  RESET  = 5,
};

enum class AimStatus : uint8_t
{
  STOP      = 0,
  MOVING    = 1,
  ON_TARGET = 2,  // 到位
  DEV       = 3,  // 开发者调试中
};

enum class CtrlState : uint8_t
{
  IDLE    = 0,  // 无任务
  ARMED   = 1,  // 参数已装订，等待启动
  RUNNING = 2,  // 执行中
  DONE    = 3,  // 完成
  ABORTED = 4,  // 已中止
};

enum class ErrorCode : uint8_t
{
  CRC_ERROR        = 0x01,
  HEAD_ERROR       = 0x02,
  VER_UNSUPPORTED  = 0x03,
  LEN_ERROR        = 0x04,
  ILLEGAL_CMD      = 0x05,
  STATE_FORBIDDEN  = 0x06,  // 当前状态禁止执行
  BUSY             = 0x07,
  PARAM_OUT_OF_RANGE = 0x08,
  NO_PERMISSION    = 0x09,
  INTERNAL_ERROR   = 0x0A,
};

// ============================ Payload 结构 ============================
// 全部小端序；偏移均相对 Payload 起始位置。
struct __attribute__ ((packed)) HeartbeatAck  // 0x02，8 B
{
  DeviceState device_state;      // 0
  uint8_t protocol_version;      // 1
  uint32_t uptime_sec;           // 2-5 设备上电运行时间 s
  uint8_t reserved[2];           // 6-7
};
static_assert(sizeof(HeartbeatAck) == 8);

struct __attribute__ ((packed)) ModeCtrl  // 0x10，4 B
{
  Mode mode;             // 0
  uint8_t reserved[3];   // 1-3
};
static_assert(sizeof(ModeCtrl) == 4);

struct __attribute__ ((packed)) DevMode  // 0x11，4 B
{
  DevEnable enable;      // 0
  uint8_t debug_level;   // 1  0=OFF 1=BASIC 2=DETAIL 3=ALL（enable=1 时生效）
  uint8_t reserved[2];   // 2-3
};
static_assert(sizeof(DevMode) == 4);

struct __attribute__ ((packed)) PhaseCtrl  // 0x12，4 B
{
  Phase phase;           // 0
  uint8_t reserved[3];   // 1-3
};
static_assert(sizeof(PhaseCtrl) == 4);

struct ActionCtrl  // 0x13，长度随 action 变化
{
  Action action;  // 0
  // action == FIRE：1-4   shot_speed（float32，发射机构目标速度）
  // action == AIM ：1-4   yaw（float32，水平旋转角度）5-8 pitch（float32，俯仰角度）
  // 其余动作无参数
};

struct __attribute__ ((packed)) SysStatus  // 0x20，6 B
{
  SystemStatus system_status;      // 0
  HeartbeatStatus heartbeat_status;// 1
  Mode mode;                       // 2 当前工作模式
  uint8_t dart_number;             // 3 已发射飞镖计数
  uint8_t reserved[2];             // 4-5
};
static_assert(sizeof(SysStatus) == 6);

struct __attribute__ ((packed)) LauncherStatusFrame  // 0x21，6 B
{
  LauncherStatus launcher_status;  // 0
  LauncherStage launcher_stage;    // 1
  uint8_t motor_status;            // 2 发射机构电机状态
  uint8_t fire_locked;             // 3 1=禁止发射 0=允许
  uint8_t reserved[2];             // 4-5
};
static_assert(sizeof(LauncherStatusFrame) == 6);

struct __attribute__ ((packed)) AimStatusFrame  // 0x22，20 B
{
  float yaw_pos;         // 0-3  当前 yaw 角 rad
  float yaw_vel;         // 4-7  rad/s
  float pitch_pos;       // 8-11 rad
  float pitch_vel;       // 12-15 rad/s
  AimStatus aim_status;  // 16
  uint8_t reserved[3];   // 17-19
};
static_assert(sizeof(AimStatusFrame) == 20);

struct CtrlStatusFrame  // 0x24，长度待对照 PDF 表格核实
{
  CtrlState state;  // 0  其余字节暂未解析
};

struct __attribute__ ((packed)) ErrorAck  // 0x7F，4 B
{
  uint8_t ref_type;    // 0 被拒绝的原始报文 Type
  ErrorCode error_code;// 1
  uint16_t detail;     // 2-3 附加信息
};
static_assert(sizeof(ErrorAck) == 4);

// ============================ 解析出的完整帧 ============================
struct Frame
{
  uint8_t ver = 0;
  uint8_t type = 0;
  uint8_t seq = 0;
  std::vector<uint8_t> payload;
};

// ============================ CRC16 ============================
uint16_t crc16_update(uint16_t crc, uint8_t byte);

// CRC-16/CCITT-FALSE：多项式 0x1021，初值 0xFFFF
// 测试向量：crc16_ccitt_false("123456789", 9) == 0x29B1
uint16_t crc16_ccitt_false(const uint8_t * data, size_t len);

// ============================ 小端编解码辅助 ============================
inline uint16_t get_u16_le(const uint8_t * p)
{
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t get_u32_le(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

inline float get_f32_le(const uint8_t * p)
{
  float v;
  std::memcpy(&v, p, sizeof(v));  // 目标平台为小端（与仓库其余 packed 结构体同假设）
  return v;
}

inline void put_u16_le(uint8_t * p, uint16_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

inline void put_u32_le(uint8_t * p, uint32_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

inline void put_f32_le(uint8_t * p, float v)
{
  std::memcpy(p, &v, sizeof(v));
}

// ============================ 组帧（上 → 下）============================
// 视觉端发送统一使用 Ver = VER_VISION。返回实际帧长；失败返回 0。
size_t pack(uint8_t type, uint8_t seq, const uint8_t * payload, size_t len,
            uint8_t * out, size_t out_cap);

inline size_t pack_heartbeat_req(uint8_t seq, uint8_t * out, size_t cap)
{
  return pack(HEARTBEAT_REQ, seq, nullptr, 0, out, cap);  // Payload 为空
}

size_t pack_mode_ctrl(uint8_t seq, Mode mode, uint8_t * out, size_t cap);
size_t pack_dev_mode(uint8_t seq, DevEnable enable, uint8_t debug_level,
                     uint8_t * out, size_t cap);
size_t pack_phase_ctrl(uint8_t seq, Phase phase, uint8_t * out, size_t cap);
size_t pack_action_fire(uint8_t seq, float shot_speed, uint8_t * out, size_t cap);
size_t pack_action_aim(uint8_t seq, float yaw, float pitch, uint8_t * out, size_t cap);
size_t pack_action(uint8_t seq, Action action, uint8_t * out, size_t cap);  // STOP/ESTOP 无参数

// ============================ 字节流解析器 ============================
// 逐字节喂入，自动滑窗搜帧头（SOF1/SOF2），校验 Len/CRC16/TAIL。
// CRC 或 TAIL 校验失败只丢弃一个字节重新同步，不整帧丢弃后续数据。
class Parser
{
public:
  enum class Result : uint8_t
  {
    NEED_MORE = 0,  // 继续喂字节
    GOT_FRAME = 1,  // 完整帧就绪，调用 take_frame() 取走
  };

  struct Stats
  {
    uint64_t frames_ok = 0;     // 成功解析帧数
    uint64_t crc_errors = 0;    // CRC 校验失败次数
    uint64_t tail_errors = 0;   // TAIL 校验失败次数
    uint64_t ver_mismatch = 0;  // 收到非 VER_LOWER 版本帧数（视觉端应收到 V1）
    uint64_t resync = 0;        // 丢字节重新搜帧头次数
  };

  Result feed(uint8_t byte);

  // 仅在 feed() 返回 GOT_FRAME 后调用；取出帧并清空内部状态
  Frame take_frame();

  const Stats & stats() const { return stats_; }

private:
  enum class State : uint8_t
  {
    SOF1,
    SOF2,
    HEADER,   // 收 Ver/Type/Seq/Len
    PAYLOAD,
    CRC1,
    CRC2,
    TAIL,
  };

  void resync_from(uint8_t byte);  // 校验失败：用当前字节重新开始搜帧头

  State state_ = State::SOF1;
  uint8_t header_[HEADER_SIZE] = {};
  uint8_t header_filled_ = 0;  // HEADER 状态已收字节数（0-4，对应 Ver/Type/Seq/Len）
  std::vector<uint8_t> payload_;
  uint16_t crc_running_ = 0xFFFF;  // 从 Ver 开始累计
  uint8_t crc_hi_ = 0;
  uint8_t crc_lo_ = 0;
  Frame pending_;
  bool has_frame_ = false;
  Stats stats_;
};

// ============================ Payload 解码（下 → 上）============================
// 返回 false 表示长度不匹配（按协议应回错误应答，视觉端记录日志即可）。
bool decode_heartbeat_ack(const Frame & f, HeartbeatAck & out);
bool decode_sys_status(const Frame & f, SysStatus & out);
bool decode_launcher_status(const Frame & f, LauncherStatusFrame & out);
bool decode_aim_status(const Frame & f, AimStatusFrame & out);
bool decode_ctrl_status(const Frame & f, CtrlStatusFrame & out);
bool decode_error_ack(const Frame & f, ErrorAck & out);

// 0x13 动作控制解码：按 action 区分参数
struct ActionCtrlDecoded
{
  Action action = Action::AIM_STOP;
  bool has_speed = false;
  float shot_speed = 0.0f;
  bool has_aim = false;
  float aim_yaw = 0.0f;
  float aim_pitch = 0.0f;
};
bool decode_action_ctrl(const Frame & f, ActionCtrlDecoded & out);

const char * type_name(uint8_t type);
const char * mode_name(Mode mode);
const char * error_name(ErrorCode code);

}  // namespace dart_proto
}  // namespace io

#endif  // IO__LOWERDART__DART_PROTOCOL_HPP
