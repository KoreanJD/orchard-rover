// 코덱이 orchard_sbc.dbc (cantools) 와 같은 바이트를 만드는지, E2E 와 단위 변환이 정의와 같은지 확인한다.
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "csv.hpp"
#include "orchard_hw/codec.hpp"

using namespace orchard_hw;

namespace
{
const std::string kData = TEST_DATA_DIR;
constexpr int kId = 9, kExt = 10, kDlc = 11, kHex = 12;

CanFrame frame_from(const std::vector<std::string> & r)
{
  CanFrame f;
  f.id = static_cast<uint32_t>(std::stoul(r[kId], nullptr, 16));
  f.extended = r[kExt] == "1";
  f.dlc = static_cast<uint8_t>(std::stoi(r[kDlc]));
  auto b = from_hex(r[kHex]);
  std::copy(b.begin(), b.end(), f.data.begin());
  return f;
}

void expect_same(const CanFrame & got, const std::vector<std::string> & r)
{
  const CanFrame want = frame_from(r);
  EXPECT_EQ(got.id, want.id) << r[0];
  EXPECT_EQ(got.extended, want.extended) << r[0];
  ASSERT_EQ(got.dlc, want.dlc) << r[0];
  EXPECT_EQ(to_hex(got.data.data(), got.dlc), r[kHex]) << r[0] << " " << r[1] << " " << r[2];
}

int16_t c(double deg) {return static_cast<int16_t>(std::lround(deg * 100.0));}
int16_t m(double v) {return static_cast<int16_t>(std::lround(v * 1000.0));}
}  // namespace

TEST(Codec, GoldenFramesMatchSbcDbc)
{
  const auto rows = read_csv(kData + "/golden_frames.csv");
  ASSERT_GT(rows.size(), 30u);
  int checked = 0;
  for (const auto & r : rows) {
    const std::string & k = r[0];
    double v[9];
    for (int i = 1; i <= 8; ++i) {
      v[i] = std::stod(r[i]);
    }
    auto u8 = [&](int i) {return static_cast<uint8_t>(v[i]);};
    if (k == "sbc_hb") {
      expect_same(encode_sbc_heartbeat(u8(1), u8(2), u8(3)), r);
    } else if (k == "op_drive") {
      OpDrive op;
      op.request = u8(2);
      op.deadman = v[3] != 0;
      op.tool_hold = v[4] != 0;
      op.v = v[5];
      op.w = v[6];
      op.op_age_ms = u8(7);
      expect_same(encode_op_drive(u8(1), op), r);
      auto d = decode_op_drive(frame_from(r));
      ASSERT_TRUE(d.has_value());
      EXPECT_EQ(d->request, op.request);
      EXPECT_NEAR(d->v, op.v, 5e-4);
      EXPECT_NEAR(d->w, op.w, 5e-4);
    } else if (k == "op_arm") {
      const std::array<int16_t, 3> t = {c(v[3]), c(v[4]), c(v[5])};
      expect_same(encode_op_arm(u8(1), u8(2), t), r);
      auto d = decode_op_arm(frame_from(r), u8(1));
      ASSERT_TRUE(d.has_value());
      EXPECT_EQ(*d, t);
    } else if (k == "op_weed") {
      OpWeed w;
      w.slide_target_mm = static_cast<uint16_t>(v[2]);
      w.head_rpm = static_cast<uint16_t>(v[3]);
      expect_same(encode_op_weed(u8(1), w), r);
      auto d = decode_op_weed(frame_from(r));
      ASSERT_TRUE(d.has_value());
      EXPECT_EQ(d->slide_target_mm, w.slide_target_mm);
      EXPECT_EQ(d->head_rpm, w.head_rpm);
    } else if (k == "mcu_weeder") {
      auto d = decode_mcu_weeder(frame_from(r));
      ASSERT_TRUE(d.has_value());
      EXPECT_EQ(d->counter, u8(1));
      EXPECT_EQ(d->mode, u8(2));
      EXPECT_EQ(d->slide_state, u8(3));
      EXPECT_EQ(d->flags, u8(4));
      EXPECT_EQ(d->slide_pos_mm, static_cast<int16_t>(v[5]));
      EXPECT_EQ(d->head_rpm, static_cast<int16_t>(v[6]));
      expect_same(encode_mcu_weeder(*d), r);
    } else if (k == "log_req") {
      expect_same(encode_log_req(u8(1), static_cast<uint16_t>(v[2]), u8(3)), r);
    } else if (k == "mcu_status") {
      auto d = decode_mcu_status(frame_from(r));
      ASSERT_TRUE(d.has_value());
      EXPECT_EQ(d->counter, u8(1));
      EXPECT_EQ(d->state, u8(2));
      EXPECT_EQ(d->cause, u8(3));
      EXPECT_EQ(d->cause_detail, u8(4));
      EXPECT_EQ(d->flags, u8(5));
      EXPECT_EQ(d->lamp, u8(6));
      EXPECT_NEAR(d->tilt_deg, v[7], 0.051);
      EXPECT_EQ(d->flags2, u8(8));
      expect_same(encode_mcu_status(*d), r);
    } else if (k == "mcu_snapshot") {
      auto d = decode_mcu_snapshot(frame_from(r));
      ASSERT_TRUE(d.has_value());
      EXPECT_NEAR(d->v_bus, v[1], 0.006);
      EXPECT_NEAR(d->i_bus, v[2], 0.051);
      EXPECT_EQ(d->temp_max, static_cast<int8_t>(v[3]));
      EXPECT_NEAR(d->v_after_k1, v[4], 0.006);
      expect_same(encode_mcu_snapshot(*d), r);
    } else if (k == "mcu_joint") {
      auto d = decode_mcu_joint(frame_from(r), u8(1));
      ASSERT_TRUE(d.has_value());
      const std::array<int16_t, 3> want = {c(v[3]), c(v[4]), c(v[5])};
      EXPECT_EQ(*d, want);
      expect_same(encode_mcu_joint(u8(1), u8(2), *d), r);
    } else if (k == "mcu_wheel") {
      auto d = decode_mcu_wheel(frame_from(r), u8(1));
      ASSERT_TRUE(d.has_value());
      const std::array<int16_t, 3> want = {m(v[3]), m(v[4]), m(v[5])};
      EXPECT_EQ(*d, want);
      expect_same(encode_mcu_wheel(u8(1), u8(2), *d), r);
    } else if (k == "mcu_driver") {
      auto d = decode_mcu_driver(frame_from(r));
      ASSERT_TRUE(d.has_value());
      EXPECT_EQ(d->counter, u8(1));
      EXPECT_EQ(d->joint_stale, u8(2));
      EXPECT_EQ(d->wheel_stale, u8(3));
      EXPECT_EQ(d->hot_wheel, u8(4));
      EXPECT_EQ(d->joint_fault, u8(5));
      EXPECT_EQ(d->wheel_fault, u8(6));
      EXPECT_EQ(d->temp_fet_max, static_cast<int8_t>(v[7]));
      EXPECT_EQ(d->arm_rejects, u8(8));
      expect_same(encode_mcu_driver(*d), r);
    } else if (k == "mcu_log_a") {
      McuLogEntry e;
      ASSERT_TRUE(decode_mcu_log_a(frame_from(r), e));
      EXPECT_EQ(e.seq, static_cast<uint16_t>(v[1]));
      EXPECT_EQ(e.t_ms, static_cast<uint32_t>(v[2]));
      EXPECT_EQ(e.state, u8(3));
      EXPECT_EQ(e.cause, u8(4));
      CanFrame a, b;
      encode_mcu_log(e, a, b);
      expect_same(a, r);
    } else if (k == "mcu_log_b") {
      McuLogEntry e;
      ASSERT_TRUE(decode_mcu_log_b(frame_from(r), e));
      EXPECT_EQ(e.seq, static_cast<uint16_t>(v[1]));
      EXPECT_EQ(e.kind, u8(2));
      EXPECT_EQ(e.boot, u8(3));
      EXPECT_EQ(e.detail, u8(4));
      EXPECT_EQ(e.temp, static_cast<int8_t>(v[5]));
      EXPECT_NEAR(e.v_bus, v[6], 0.1);
      EXPECT_NEAR(e.i_bus, v[7], 0.051);
      CanFrame a, b;
      encode_mcu_log(e, a, b);
      expect_same(b, r);
    } else if (k == "twist") {
      const Twist t = wheels_to_twist(v[1], v[2], v[3], v[4]);
      EXPECT_NEAR(t.v, v[5], 1e-12);
      EXPECT_NEAR(t.w, v[6], 1e-12);
      double l = 0, rr = 0;
      twist_to_wheels(t, v[3], v[4], l, rr);
      EXPECT_NEAR(l, v[1], 1e-9);
      EXPECT_NEAR(rr, v[2], 1e-9);
    } else if (k == "cdeg") {
      EXPECT_EQ(rad_to_cdeg(v[1]), static_cast<int16_t>(v[2])) << v[1];
    } else {
      ADD_FAILURE() << "알 수 없는 종류 " << k;
      continue;
    }
    ++checked;
  }
  EXPECT_EQ(checked, static_cast<int>(rows.size()));
}

TEST(Codec, E2eRejectsCorruptionAndWrongId)
{
  // CRC-8/SAE-J1850 확인값: '123456789' → 0x4B (ID 없이). ID 바이트 대신 앞 두 글자를 ID 로 넣어 확인
  CanFrame t;
  t.id = '1' | ('2' << 8);
  t.dlc = 8;
  const char * rest = "3456789";
  for (int i = 0; i < 7; ++i) {
    t.data[i] = static_cast<uint8_t>(rest[i]);
  }
  EXPECT_EQ(e2e_crc(t.id, t.data.data(), 8), 0x4B);
  CanFrame f = encode_mcu_joint(0, 7, {100, -200, 300});
  EXPECT_TRUE(decode_mcu_joint(f, 0).has_value());
  EXPECT_FALSE(decode_mcu_joint(f, 1).has_value());       // 다른 ID
  f.data[3] ^= 1;
  EXPECT_FALSE(e2e_crc_ok(f));
  EXPECT_FALSE(decode_mcu_joint(f, 0).has_value());
  CanFrame g = encode_mcu_joint(0, 7, {100, -200, 300});
  g.id = kIdMcuWheelA;                                       // 같은 바이트, 다른 ID: CRC 에 ID 가 들어감
  EXPECT_FALSE(decode_mcu_wheel(g, 0).has_value());
}

TEST(Codec, SignConventionIsRosOnTheLink)
{
  // 링크의 각도·속도는 ROS 규약 그대로. 모터 부호 (관절 sign, 오른쪽 휠 거울) 는 MCU 가 붙인다.
  EXPECT_EQ(rad_to_cdeg(10.0 * M_PI / 180.0), 1000);
  EXPECT_EQ(rad_to_cdeg(-10.0 * M_PI / 180.0), -1000);
  EXPECT_NEAR(cdeg_to_rad(rad_to_cdeg(0.5)), 0.5, 0.005 * M_PI / 180.0);
  // 전진: 좌우 휠 모두 + → v > 0, w = 0. 왼쪽으로 돎: 오른쪽이 빠름 → w > 0
  EXPECT_GT(wheels_to_twist(8.0, 8.0, 0.125, 1.058).v, 0.0);
  EXPECT_DOUBLE_EQ(wheels_to_twist(8.0, 8.0, 0.125, 1.058).w, 0.0);
  EXPECT_GT(wheels_to_twist(-1.0, 1.0, 0.125, 1.058).w, 0.0);
}

TEST(Codec, RangeClamp)
{
  EXPECT_EQ(rad_to_cdeg(1e6), 32767);
  EXPECT_EQ(rad_to_cdeg(-1e6), -32768);
  // 관절 가동 범위 ±180° 는 int16 0.01° (±327.67°) 안
  EXPECT_EQ(rad_to_cdeg(M_PI), 18000);
  EXPECT_EQ(rad_s_to_mrad_s(100.0), 32767);
  OpDrive op;
  op.v = 50.0;   // 범위 밖 → 잘림
  auto d = decode_op_drive(encode_op_drive(0, op));
  ASSERT_TRUE(d.has_value());
  EXPECT_NEAR(d->v, 32.767, 1e-9);
}
