// 飞镖协议 V2 单测（独立编译，不依赖 ROS）
// 编译：g++ -std=c++17 -Wall -Wextra -I../include dart_protocol.cpp dart_protocol_test.cpp -o dart_protocol_test
#include <cassert>
#include <cstdio>
#include <cstring>

#include "dart_protocol.hpp"

using namespace io::dart_proto;

static int g_fail = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);              \
      ++g_fail;                                                                \
    }                                                                          \
  } while (0)

static void test_crc16()
{
  // 协议文档给定测试向量：CRC16_CCITT_FALSE("123456789") == 0x29B1
  const uint8_t test[] = "123456789";
  CHECK(crc16_ccitt_false(test, 9) == 0x29B1);
}

static void test_pack_layout()
{
  uint8_t buf[MAX_FRAME_SIZE];
  const size_t n = pack_heartbeat_req(0x01, buf, sizeof(buf));
  // SOF1 SOF2 Ver Type Seq Len CRC_hi CRC_lo TAIL = 9 字节
  CHECK(n == 9);
  CHECK(buf[0] == 'D');
  CHECK(buf[1] == 'V');
  CHECK(buf[2] == VER_VISION);  // 视觉端发 V2
  CHECK(buf[3] == HEARTBEAT_REQ);
  CHECK(buf[4] == 0x01);
  CHECK(buf[5] == 0x00);  // Len = 0
  CHECK(buf[8] == 'D');  // TAIL

  // CRC 高字节在前：与直接计算一致
  const uint16_t crc = crc16_ccitt_false(buf + 2, 4);  // Ver..Len（4 字节）
  CHECK(buf[6] == static_cast<uint8_t>(crc >> 8));
  CHECK(buf[7] == static_cast<uint8_t>(crc & 0xFF));
}

static void test_roundtrip_all_types()
{
  uint8_t buf[MAX_FRAME_SIZE];

  // 0x02 心跳应答
  {
    uint8_t p[8] = {};
    p[0] = 0;  // ONLINE
    p[1] = VER_LOWER;
    put_u32_le(p + 2, 12345);
    const size_t n = pack(HEARTBEAT_ACK, 7, p, sizeof(p), buf, sizeof(buf));
    CHECK(n == 8 + FRAME_OVERHEAD);
    Parser parser;
    for (size_t i = 0; i < n; ++i) {
      CHECK(parser.feed(buf[i]) != Parser::Result::GOT_FRAME || i == n - 1);
    }
    Frame f = parser.take_frame();
    CHECK(f.ver == VER_VISION);  // 组帧方是视觉端
    CHECK(f.type == HEARTBEAT_ACK);
    CHECK(f.seq == 7);
    HeartbeatAck ack;
    CHECK(decode_heartbeat_ack(f, ack));
    CHECK(ack.device_state == DeviceState::ONLINE);
    CHECK(ack.protocol_version == VER_LOWER);
    CHECK(ack.uptime_sec == 12345);
  }

  // 0x20 系统状态
  {
    uint8_t p[6] = {1, 1, 1, 2, 0, 0};  // BUSY, 心跳正常, AUTO_AIM, 已发射2发
    const size_t n = pack(SYS_STATUS, 3, p, sizeof(p), buf, sizeof(buf));
    Parser parser;
    for (size_t i = 0; i < n; ++i) parser.feed(buf[i]);
    Frame f = parser.take_frame();
    SysStatus s;
    CHECK(decode_sys_status(f, s));
    CHECK(s.system_status == SystemStatus::BUSY);
    CHECK(s.heartbeat_status == HeartbeatStatus::OK);
    CHECK(s.mode == Mode::AUTO_AIM);
    CHECK(s.dart_number == 2);
  }

  // 0x22 瞄准机构状态（浮点）
  {
    uint8_t p[20] = {};
    put_f32_le(p, 0.25f);
    put_f32_le(p + 4, -0.1f);
    put_f32_le(p + 8, 0.5f);
    put_f32_le(p + 12, 0.0f);
    p[16] = 2;  // ON_TARGET
    const size_t n = pack(AIM_STATUS, 9, p, sizeof(p), buf, sizeof(buf));
    Parser parser;
    for (size_t i = 0; i < n; ++i) parser.feed(buf[i]);
    Frame f = parser.take_frame();
    AimStatusFrame a;
    CHECK(decode_aim_status(f, a));
    CHECK(a.yaw_pos == 0.25f);
    CHECK(a.yaw_vel == -0.1f);
    CHECK(a.pitch_pos == 0.5f);
    CHECK(a.aim_status == AimStatus::ON_TARGET);
  }

  // 0x13 发射动作（shot_speed）
  {
    const size_t n = pack_action_fire(4, 18.5f, buf, sizeof(buf));
    CHECK(n == 5 + FRAME_OVERHEAD);
    Parser parser;
    for (size_t i = 0; i < n; ++i) parser.feed(buf[i]);
    Frame f = parser.take_frame();
    ActionCtrlDecoded a;
    CHECK(decode_action_ctrl(f, a));
    CHECK(a.action == Action::FIRE);
    CHECK(a.has_speed && a.shot_speed == 18.5f);
  }

  // 0x13 瞄准动作（yaw + pitch）
  {
    const size_t n = pack_action_aim(5, 0.03f, -0.02f, buf, sizeof(buf));
    CHECK(n == 9 + FRAME_OVERHEAD);
    Parser parser;
    for (size_t i = 0; i < n; ++i) parser.feed(buf[i]);
    Frame f = parser.take_frame();
    ActionCtrlDecoded a;
    CHECK(decode_action_ctrl(f, a));
    CHECK(a.action == Action::AIM);
    CHECK(a.has_aim && a.aim_yaw == 0.03f && a.aim_pitch == -0.02f);
  }

  // 0x7F 错误应答
  {
    uint8_t p[4] = {MODE_CTRL, 0x06, 0x34, 0x12};
    const size_t n = pack(ERROR_ACK, 6, p, sizeof(p), buf, sizeof(buf));
    Parser parser;
    for (size_t i = 0; i < n; ++i) parser.feed(buf[i]);
    Frame f = parser.take_frame();
    ErrorAck e;
    CHECK(decode_error_ack(f, e));
    CHECK(e.ref_type == MODE_CTRL);
    CHECK(e.error_code == ErrorCode::STATE_FORBIDDEN);
    CHECK(e.detail == 0x1234);
  }
}

static void test_corruption_rejected()
{
  uint8_t buf[MAX_FRAME_SIZE];
  uint8_t p[6] = {0, 1, 1, 1, 0, 0};
  const size_t n = pack(SYS_STATUS, 1, p, sizeof(p), buf, sizeof(buf));

  // 翻转 Payload 一个 bit：CRC 校验必须拒绝
  uint8_t bad[MAX_FRAME_SIZE];
  std::memcpy(bad, buf, n);
  bad[6 + 1] ^= 0x01;  // Payload 第 1 字节（偏移 6 是 payload 起点）
  Parser parser;
  for (size_t i = 0; i < n; ++i) parser.feed(bad[i]);
  CHECK(parser.stats().frames_ok == 0);
  CHECK(parser.stats().crc_errors >= 1);
}

static void test_resync()
{
  // 帧前塞 3 个垃圾字节 + 半个假帧头，解析器必须滑窗恢复并解析出帧
  uint8_t buf[MAX_FRAME_SIZE];
  uint8_t p[6] = {0, 1, 1, 1, 0, 0};
  const size_t n = pack(SYS_STATUS, 1, p, sizeof(p), buf, sizeof(buf));

  uint8_t noise[] = {'X', 'D', 'D', 0x00, 'Y'};
  Parser parser;
  for (uint8_t b : noise) parser.feed(b);
  for (size_t i = 0; i < n; ++i) parser.feed(buf[i]);
  CHECK(parser.stats().frames_ok == 1);
  Frame f = parser.take_frame();
  CHECK(f.type == SYS_STATUS);
  CHECK(f.seq == 1);

  // 帧中删掉一个字节（模拟串口丢字节），后续帧仍应能恢复
  Parser p2;
  for (size_t i = 0; i < n; ++i) {
    if (i == 4) continue;  // 丢弃一个字节
    p2.feed(buf[i]);
  }
  // 第一帧必然 CRC 失败，随后继续喂一帧完整数据应能解析
  const size_t n2 = pack(SYS_STATUS, 2, p, sizeof(p), buf, sizeof(buf));
  for (size_t i = 0; i < n2; ++i) p2.feed(buf[i]);
  CHECK(p2.stats().frames_ok == 1);
  CHECK(p2.stats().crc_errors >= 1);
}

static void test_back_to_back_frames()
{
  // 连续两帧背靠背，一字节一字节喂入必须各解析一次
  uint8_t buf[MAX_FRAME_SIZE];
  uint8_t p[6] = {0, 1, 1, 1, 0, 0};
  const size_t n1 = pack(SYS_STATUS, 1, p, sizeof(p), buf, sizeof(buf));
  uint8_t buf2[MAX_FRAME_SIZE];
  const size_t n2 = pack(SYS_STATUS, 2, p, sizeof(p), buf2, sizeof(buf2));

  Parser parser;
  int got = 0;
  for (size_t i = 0; i < n1; ++i) {
    if (parser.feed(buf[i]) == Parser::Result::GOT_FRAME) ++got;
  }
  for (size_t i = 0; i < n2; ++i) {
    if (parser.feed(buf2[i]) == Parser::Result::GOT_FRAME) ++got;
  }
  CHECK(got == 2);
  CHECK(parser.stats().frames_ok == 2);
}

int main()
{
  test_crc16();
  test_pack_layout();
  test_roundtrip_all_types();
  test_corruption_rejected();
  test_resync();
  test_back_to_back_frames();

  if (g_fail == 0) {
    std::printf("ALL TESTS PASSED\n");
    return 0;
  }
  std::printf("%d TEST(S) FAILED\n", g_fail);
  return 1;
}
