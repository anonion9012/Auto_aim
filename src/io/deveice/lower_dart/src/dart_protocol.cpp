#include "dart_protocol.hpp"

namespace io
{
namespace dart_proto
{

// ============================ CRC16 ============================
uint16_t crc16_update(uint16_t crc, uint8_t byte)
{
  crc ^= static_cast<uint16_t>(byte) << 8;
  for (uint8_t i = 0; i < 8; ++i) {
    if (crc & 0x8000) {
      crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
    } else {
      crc = static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

uint16_t crc16_ccitt_false(const uint8_t * data, size_t len)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc = crc16_update(crc, data[i]);
  }
  return crc;
}

// ============================ 组帧 ============================
size_t pack(uint8_t type, uint8_t seq, const uint8_t * payload, size_t len,
            uint8_t * out, size_t out_cap)
{
  if (len > MAX_PAYLOAD || out_cap < FRAME_OVERHEAD + len) {
    return 0;
  }

  size_t i = 0;
  out[i++] = SOF1;
  out[i++] = SOF2;
  out[i++] = VER_VISION;  // 视觉端发送使用 V2
  out[i++] = type;
  out[i++] = seq;
  out[i++] = static_cast<uint8_t>(len);
  if (len > 0) {
    std::memcpy(out + i, payload, len);
    i += len;
  }

  // CRC16 校验范围：Ver 第一个字节（out[2]）到 Payload 最后一个字节
  const uint16_t crc = crc16_ccitt_false(out + 2, i - 2);
  out[i++] = static_cast<uint8_t>(crc >> 8);  // 高字节在前
  out[i++] = static_cast<uint8_t>(crc & 0xFF);
  out[i++] = TAIL;
  return i;
}

size_t pack_mode_ctrl(uint8_t seq, Mode mode, uint8_t * out, size_t cap)
{
  uint8_t p[4] = {};
  p[0] = static_cast<uint8_t>(mode);
  return pack(MODE_CTRL, seq, p, sizeof(p), out, cap);
}

size_t pack_dev_mode(uint8_t seq, DevEnable enable, uint8_t debug_level,
                     uint8_t * out, size_t cap)
{
  uint8_t p[4] = {};
  p[0] = static_cast<uint8_t>(enable);
  p[1] = debug_level;
  return pack(DEV_MODE, seq, p, sizeof(p), out, cap);
}

size_t pack_phase_ctrl(uint8_t seq, Phase phase, uint8_t * out, size_t cap)
{
  uint8_t p[4] = {};
  p[0] = static_cast<uint8_t>(phase);
  return pack(PHASE_CTRL, seq, p, sizeof(p), out, cap);
}

size_t pack_action_fire(uint8_t seq, float shot_speed, uint8_t * out, size_t cap)
{
  uint8_t p[5] = {};
  p[0] = static_cast<uint8_t>(Action::FIRE);
  put_f32_le(p + 1, shot_speed);  // 偏移 0-3（相对 param），即 Payload 1-4
  return pack(ACTION_CTRL, seq, p, sizeof(p), out, cap);
}

size_t pack_action_aim(uint8_t seq, float yaw, float pitch, uint8_t * out, size_t cap)
{
  uint8_t p[9] = {};
  p[0] = static_cast<uint8_t>(Action::AIM);
  put_f32_le(p + 1, yaw);    // Payload 1-4
  put_f32_le(p + 5, pitch);  // Payload 5-8
  return pack(ACTION_CTRL, seq, p, sizeof(p), out, cap);
}

size_t pack_action(uint8_t seq, Action action, uint8_t * out, size_t cap)
{
  uint8_t p[1] = {static_cast<uint8_t>(action)};
  return pack(ACTION_CTRL, seq, p, sizeof(p), out, cap);
}

// ============================ 字节流解析器 ============================
void Parser::resync_from(uint8_t byte)
{
  state_ = State::SOF1;
  header_filled_ = 0;
  payload_.clear();
  crc_running_ = 0xFFFF;
  feed(byte);  // 用当前字节重新开始搜帧头（滑窗，只丢弃一个字节）
}

Parser::Result Parser::feed(uint8_t byte)
{
  switch (state_) {
    case State::SOF1:
      if (byte == SOF1) {
        header_[0] = byte;
        state_ = State::SOF2;
      }
      return Result::NEED_MORE;

    case State::SOF2:
      if (byte == SOF2) {
        header_[1] = byte;
        header_filled_ = 0;
        crc_running_ = 0xFFFF;
        state_ = State::HEADER;
      } else if (byte == SOF1) {
        // 滑窗：'D' 可能是下一个帧头
        header_[0] = byte;
      } else {
        state_ = State::SOF1;
      }
      return Result::NEED_MORE;

    case State::HEADER:
      header_[2 + header_filled_] = byte;  // Ver/Type/Seq/Len
      crc_running_ = crc16_update(crc_running_, byte);  // 从 Ver 开始累计
      ++header_filled_;
      if (header_filled_ == 4) {  // 已收齐 Ver/Type/Seq/Len
        payload_.clear();
        payload_.reserve(header_[5]);
        if (header_[5] > 0) {
          state_ = State::PAYLOAD;
        } else {
          state_ = State::CRC1;
        }
      }
      return Result::NEED_MORE;

    case State::PAYLOAD:
      payload_.push_back(byte);
      crc_running_ = crc16_update(crc_running_, byte);
      if (payload_.size() >= header_[5]) {
        state_ = State::CRC1;
      }
      return Result::NEED_MORE;

    case State::CRC1:
      crc_hi_ = byte;
      state_ = State::CRC2;
      return Result::NEED_MORE;

    case State::CRC2: {
      crc_lo_ = byte;
      const uint16_t recv_crc = static_cast<uint16_t>((crc_hi_ << 8) | crc_lo_);
      if (recv_crc == crc_running_) {
        state_ = State::TAIL;
      } else {
        ++stats_.crc_errors;
        ++stats_.resync;
        resync_from(byte);
      }
      return Result::NEED_MORE;
    }

    case State::TAIL:
      if (byte == TAIL) {
        pending_.ver = header_[2];
        pending_.type = header_[3];
        pending_.seq = header_[4];
        pending_.payload = std::move(payload_);
        payload_.clear();
        has_frame_ = true;
        ++stats_.frames_ok;
        if (pending_.ver != VER_LOWER) {
          ++stats_.ver_mismatch;  // 视觉端应收下位机 V1；收到其他版本产生版本告警
        }
        state_ = State::SOF1;
        return Result::GOT_FRAME;
      }
      ++stats_.tail_errors;
      ++stats_.resync;
      resync_from(byte);
      return Result::NEED_MORE;
  }
  return Result::NEED_MORE;
}

Frame Parser::take_frame()
{
  Frame out = std::move(pending_);
  pending_ = Frame{};
  has_frame_ = false;
  return out;
}

// ============================ Payload 解码 ============================
bool decode_heartbeat_ack(const Frame & f, HeartbeatAck & out)
{
  if (f.payload.size() != sizeof(HeartbeatAck)) {
    return false;
  }
  out.device_state = static_cast<DeviceState>(f.payload[0]);
  out.protocol_version = f.payload[1];
  out.uptime_sec = get_u32_le(&f.payload[2]);
  out.reserved[0] = f.payload[6];
  out.reserved[1] = f.payload[7];
  return true;
}

bool decode_sys_status(const Frame & f, SysStatus & out)
{
  if (f.payload.size() != sizeof(SysStatus)) {
    return false;
  }
  out.system_status = static_cast<SystemStatus>(f.payload[0]);
  out.heartbeat_status = static_cast<HeartbeatStatus>(f.payload[1]);
  out.mode = static_cast<Mode>(f.payload[2]);
  out.dart_number = f.payload[3];
  out.reserved[0] = f.payload[4];
  out.reserved[1] = f.payload[5];
  return true;
}

bool decode_launcher_status(const Frame & f, LauncherStatusFrame & out)
{
  if (f.payload.size() != sizeof(LauncherStatusFrame)) {
    return false;
  }
  out.launcher_status = static_cast<LauncherStatus>(f.payload[0]);
  out.launcher_stage = static_cast<LauncherStage>(f.payload[1]);
  out.motor_status = f.payload[2];
  out.fire_locked = f.payload[3];
  out.reserved[0] = f.payload[4];
  out.reserved[1] = f.payload[5];
  return true;
}

bool decode_aim_status(const Frame & f, AimStatusFrame & out)
{
  if (f.payload.size() != sizeof(AimStatusFrame)) {
    return false;
  }
  out.yaw_pos = get_f32_le(&f.payload[0]);
  out.yaw_vel = get_f32_le(&f.payload[4]);
  out.pitch_pos = get_f32_le(&f.payload[8]);
  out.pitch_vel = get_f32_le(&f.payload[12]);
  out.aim_status = static_cast<AimStatus>(f.payload[16]);
  out.reserved[0] = f.payload[17];
  out.reserved[1] = f.payload[18];
  out.reserved[2] = f.payload[19];
  return true;
}

bool decode_ctrl_status(const Frame & f, CtrlStatusFrame & out)
{
  // 0x24 载荷表格为图片，长度未定；暂解析首个字节 state，其余保留
  if (f.payload.empty()) {
    return false;
  }
  out.state = static_cast<CtrlState>(f.payload[0]);
  return true;
}

bool decode_error_ack(const Frame & f, ErrorAck & out)
{
  if (f.payload.size() != sizeof(ErrorAck)) {
    return false;
  }
  out.ref_type = f.payload[0];
  out.error_code = static_cast<ErrorCode>(f.payload[1]);
  out.detail = get_u16_le(&f.payload[2]);
  return true;
}

bool decode_action_ctrl(const Frame & f, ActionCtrlDecoded & out)
{
  if (f.payload.empty()) {
    return false;
  }
  out = ActionCtrlDecoded{};
  out.action = static_cast<Action>(f.payload[0]);
  switch (out.action) {
    case Action::FIRE:
      if (f.payload.size() < 5) {
        return false;
      }
      out.has_speed = true;
      out.shot_speed = get_f32_le(&f.payload[1]);
      return true;
    case Action::AIM:
      if (f.payload.size() < 9) {
        return false;
      }
      out.has_aim = true;
      out.aim_yaw = get_f32_le(&f.payload[1]);
      out.aim_pitch = get_f32_le(&f.payload[5]);
      return true;
    case Action::AIM_STOP:
    case Action::ESTOP:
      return true;
    default:
      return false;  // 非法 action
  }
}

// ============================ 名称辅助 ============================
const char * type_name(uint8_t type)
{
  switch (type) {
    case HEARTBEAT_REQ: return "HEARTBEAT_REQ";
    case HEARTBEAT_ACK: return "HEARTBEAT_ACK";
    case MODE_CTRL: return "MODE_CTRL";
    case DEV_MODE: return "DEV_MODE";
    case PHASE_CTRL: return "PHASE_CTRL";
    case ACTION_CTRL: return "ACTION_CTRL";
    case SYS_STATUS: return "SYS_STATUS";
    case LAUNCHER_STATUS: return "LAUNCHER_STATUS";
    case AIM_STATUS: return "AIM_STATUS";
    case CTRL_STATUS: return "CTRL_STATUS";
    case ERROR_ACK: return "ERROR_ACK";
    default: return "UNKNOWN";
  }
}

const char * mode_name(Mode mode)
{
  switch (mode) {
    case Mode::IDLE: return "IDLE";
    case Mode::AUTO_AIM: return "AUTO_AIM";
    case Mode::RECORD: return "RECORD";
    default: return "INVALID";
  }
}

const char * error_name(ErrorCode code)
{
  switch (code) {
    case ErrorCode::CRC_ERROR: return "CRC_ERROR";
    case ErrorCode::HEAD_ERROR: return "HEAD_ERROR";
    case ErrorCode::VER_UNSUPPORTED: return "VER_UNSUPPORTED";
    case ErrorCode::LEN_ERROR: return "LEN_ERROR";
    case ErrorCode::ILLEGAL_CMD: return "ILLEGAL_CMD";
    case ErrorCode::STATE_FORBIDDEN: return "STATE_FORBIDDEN";
    case ErrorCode::BUSY: return "BUSY";
    case ErrorCode::PARAM_OUT_OF_RANGE: return "PARAM_OUT_OF_RANGE";
    case ErrorCode::NO_PERMISSION: return "NO_PERMISSION";
    case ErrorCode::INTERNAL_ERROR: return "INTERNAL_ERROR";
    default: return "UNKNOWN";
  }
}

}  // namespace dart_proto
}  // namespace io
