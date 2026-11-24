#include "orchard_hw/codec.hpp"

#include <algorithm>
#include <cmath>

namespace orchard_hw
{
namespace
{
constexpr double kPi = 3.141592653589793;

void put_le16(uint8_t * p, uint16_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>(v >> 8);
}

void put_le32(uint8_t * p, uint32_t v)
{
  put_le16(p, static_cast<uint16_t>(v & 0xFFFF));
  put_le16(p + 2, static_cast<uint16_t>(v >> 16));
}

uint16_t le16(const uint8_t * p) {return static_cast<uint16_t>(p[0] | (p[1] << 8));}

uint32_t le32(const uint8_t * p) {return le16(p) | (static_cast<uint32_t>(le16(p + 2)) << 16);}

int16_t clamp16(double v)
{
  return static_cast<int16_t>(std::llround(std::clamp(v, -32768.0, 32767.0)));
}

CanFrame frame(uint32_t id, uint8_t dlc)
{
  CanFrame f;
  f.id = id;
  f.extended = false;
  f.dlc = dlc;
  return f;
}

bool is(const CanFrame & f, uint32_t id, uint8_t dlc) {return !f.extended && f.id == id && f.dlc == dlc;}

CanFrame three(uint32_t id, uint8_t counter, const std::array<int16_t, 3> & v)
{
  CanFrame f = frame(id, 8);
  f.data[0] = counter;
  for (int i = 0; i < 3; ++i) {
    put_le16(&f.data[1 + 2 * i], static_cast<uint16_t>(v[i]));
  }
  e2e_seal(f);
  return f;
}

std::optional<std::array<int16_t, 3>> three_dec(const CanFrame & f, uint32_t id)
{
  if (!is(f, id, 8) || !e2e_crc_ok(f)) {
    return std::nullopt;
  }
  std::array<int16_t, 3> v{};
  for (int i = 0; i < 3; ++i) {
    v[i] = static_cast<int16_t>(le16(&f.data[1 + 2 * i]));
  }
  return v;
}
}  // namespace

// ---- E2E ----
uint8_t e2e_crc(uint32_t id, const uint8_t * data, uint8_t dlc)
{
  uint8_t crc = 0xFF;
  auto feed = [&crc](uint8_t b) {
      crc ^= b;
      for (int k = 0; k < 8; ++k) {
        crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x1D) : static_cast<uint8_t>(crc << 1);
      }
    };
  feed(static_cast<uint8_t>(id & 0xFF));
  feed(static_cast<uint8_t>((id >> 8) & 0xFF));
  for (int i = 0; i + 1 < dlc; ++i) {
    feed(data[i]);
  }
  return static_cast<uint8_t>(crc ^ 0xFF);
}

void e2e_seal(CanFrame & f) {f.data[f.dlc - 1] = e2e_crc(f.id, f.data.data(), f.dlc);}

bool e2e_crc_ok(const CanFrame & f)
{
  return f.dlc >= 2 && f.data[f.dlc - 1] == e2e_crc(f.id, f.data.data(), f.dlc);
}

// ---- SBC → MCU ----
CanFrame encode_sbc_heartbeat(uint8_t counter, uint8_t sbc_state, uint8_t sbc_flags)
{
  CanFrame f = frame(kIdSbcHeartbeat, 4);
  f.data[0] = counter;
  f.data[1] = sbc_state;
  f.data[2] = sbc_flags;
  e2e_seal(f);
  return f;
}

CanFrame encode_op_drive(uint8_t counter, const OpDrive & op)
{
  CanFrame f = frame(kIdOpDrive, 8);
  f.data[0] = counter;
  f.data[1] = static_cast<uint8_t>((op.request & 0x0F) | (op.deadman ? 0x10 : 0) | (op.tool_hold ? 0x20 : 0));
  put_le16(&f.data[2], static_cast<uint16_t>(clamp16(op.v * 1000.0)));
  put_le16(&f.data[4], static_cast<uint16_t>(clamp16(op.w * 1000.0)));
  f.data[6] = op.op_age_ms;
  e2e_seal(f);
  return f;
}

CanFrame encode_op_arm(uint8_t half, uint8_t counter, const std::array<int16_t, 3> & target_cdeg)
{
  return three(half ? kIdOpArmB : kIdOpArmA, counter, target_cdeg);
}

CanFrame encode_log_req(uint8_t ring, uint16_t from_seq, uint8_t count)
{
  CanFrame f = frame(kIdLogReq, 4);
  f.data[0] = ring;
  put_le16(&f.data[1], from_seq);
  f.data[3] = count;
  return f;
}

std::optional<OpDrive> decode_op_drive(const CanFrame & f)
{
  if (!is(f, kIdOpDrive, 8) || !e2e_crc_ok(f)) {
    return std::nullopt;
  }
  OpDrive op;
  op.request = f.data[1] & 0x0F;
  op.deadman = f.data[1] & 0x10;
  op.tool_hold = f.data[1] & 0x20;
  op.v = static_cast<int16_t>(le16(&f.data[2])) * 0.001;
  op.w = static_cast<int16_t>(le16(&f.data[4])) * 0.001;
  op.op_age_ms = f.data[6];
  return op;
}

std::optional<std::array<int16_t, 3>> decode_op_arm(const CanFrame & f, uint8_t half)
{
  return three_dec(f, half ? kIdOpArmB : kIdOpArmA);
}

CanFrame encode_op_weed(uint8_t counter, const OpWeed & w)
{
  CanFrame f = frame(kIdOpWeed, 8);
  f.data[0] = counter;
  put_le16(&f.data[1], w.slide_target_mm);
  put_le16(&f.data[3], w.head_rpm);
  e2e_seal(f);
  return f;
}

std::optional<OpWeed> decode_op_weed(const CanFrame & f)
{
  if (!is(f, kIdOpWeed, 8) || !e2e_crc_ok(f)) {
    return std::nullopt;
  }
  OpWeed w;
  w.slide_target_mm = le16(&f.data[1]);
  w.head_rpm = le16(&f.data[3]);
  return w;
}

std::optional<McuWeeder> decode_mcu_weeder(const CanFrame & f)
{
  if (!is(f, kIdMcuWeeder, 8) || !e2e_crc_ok(f)) {
    return std::nullopt;
  }
  McuWeeder w;
  w.counter = f.data[0];
  w.mode = f.data[1] & 0x03;
  w.slide_state = (f.data[1] >> 2) & 0x07;
  w.flags = f.data[2];
  w.slide_pos_mm = static_cast<int16_t>(le16(&f.data[3]));
  w.head_rpm = static_cast<int16_t>(le16(&f.data[5]));
  return w;
}

CanFrame encode_mcu_weeder(const McuWeeder & w)
{
  CanFrame f = frame(kIdMcuWeeder, 8);
  f.data[0] = w.counter;
  f.data[1] = static_cast<uint8_t>((w.mode & 0x03) | ((w.slide_state & 0x07) << 2));
  f.data[2] = w.flags;
  put_le16(&f.data[3], static_cast<uint16_t>(w.slide_pos_mm));
  put_le16(&f.data[5], static_cast<uint16_t>(w.head_rpm));
  e2e_seal(f);
  return f;
}

// ---- MCU → SBC ----
std::optional<McuStatus> decode_mcu_status(const CanFrame & f)
{
  if (!is(f, kIdMcuStatus, 8) || !e2e_crc_ok(f)) {
    return std::nullopt;
  }
  McuStatus s;
  s.counter = f.data[0];
  s.state = f.data[1];
  s.cause = f.data[2];
  s.cause_detail = f.data[3];
  s.flags = f.data[4];
  s.lamp = f.data[5] & 0x0F;
  s.flags2 = static_cast<uint8_t>(f.data[5] >> 4);
  s.tilt_deg = f.data[6] * 0.1;
  return s;
}

CanFrame encode_mcu_status(const McuStatus & s)
{
  CanFrame f = frame(kIdMcuStatus, 8);
  f.data[0] = s.counter;
  f.data[1] = s.state;
  f.data[2] = s.cause;
  f.data[3] = s.cause_detail;
  f.data[4] = s.flags;
  f.data[5] = static_cast<uint8_t>((s.lamp & 0x0F) | ((s.flags2 & 0x0F) << 4));
  f.data[6] = static_cast<uint8_t>(std::llround(std::clamp(s.tilt_deg * 10.0, 0.0, 255.0)));
  e2e_seal(f);
  return f;
}

std::optional<McuSnapshot> decode_mcu_snapshot(const CanFrame & f)
{
  if (!is(f, kIdMcuSnapshot, 8) || !e2e_crc_ok(f)) {
    return std::nullopt;
  }
  McuSnapshot s;
  s.v_bus = le16(&f.data[0]) * 0.01;
  s.i_bus = static_cast<int16_t>(le16(&f.data[2])) * 0.1;
  s.temp_max = static_cast<int8_t>(f.data[4]);
  s.v_after_k1 = le16(&f.data[5]) * 0.01;
  return s;
}

CanFrame encode_mcu_snapshot(const McuSnapshot & s)
{
  CanFrame f = frame(kIdMcuSnapshot, 8);
  put_le16(&f.data[0], static_cast<uint16_t>(std::llround(std::clamp(s.v_bus * 100.0, 0.0, 65535.0))));
  put_le16(&f.data[2], static_cast<uint16_t>(clamp16(s.i_bus * 10.0)));
  f.data[4] = static_cast<uint8_t>(s.temp_max);
  put_le16(&f.data[5], static_cast<uint16_t>(std::llround(std::clamp(s.v_after_k1 * 100.0, 0.0, 65535.0))));
  e2e_seal(f);
  return f;
}

std::optional<std::array<int16_t, 3>> decode_mcu_joint(const CanFrame & f, uint8_t half)
{
  return three_dec(f, half ? kIdMcuJointB : kIdMcuJointA);
}

std::optional<std::array<int16_t, 3>> decode_mcu_wheel(const CanFrame & f, uint8_t half)
{
  return three_dec(f, half ? kIdMcuWheelB : kIdMcuWheelA);
}

CanFrame encode_mcu_joint(uint8_t half, uint8_t counter, const std::array<int16_t, 3> & pos_cdeg)
{
  return three(half ? kIdMcuJointB : kIdMcuJointA, counter, pos_cdeg);
}

CanFrame encode_mcu_wheel(uint8_t half, uint8_t counter, const std::array<int16_t, 3> & vel_mradps)
{
  return three(half ? kIdMcuWheelB : kIdMcuWheelA, counter, vel_mradps);
}

std::optional<McuDriver> decode_mcu_driver(const CanFrame & f)
{
  if (!is(f, kIdMcuDriver, 8) || !e2e_crc_ok(f)) {
    return std::nullopt;
  }
  const uint32_t bits = le32(&f.data[1]);
  McuDriver d;
  d.counter = f.data[0];
  d.joint_stale = bits & 0x3F;
  d.wheel_stale = (bits >> 6) & 0x3F;
  d.hot_wheel = (bits >> 12) & 0x0F;
  d.joint_fault = (bits >> 16) & 0x3F;
  d.wheel_fault = (bits >> 22) & 0x3F;
  d.temp_fet_max = static_cast<int8_t>(f.data[5]);
  d.arm_rejects = f.data[6];
  return d;
}

CanFrame encode_mcu_driver(const McuDriver & d)
{
  CanFrame f = frame(kIdMcuDriver, 8);
  f.data[0] = d.counter;
  const uint32_t bits = (d.joint_stale & 0x3Fu) | ((d.wheel_stale & 0x3Fu) << 6) | ((d.hot_wheel & 0x0Fu) << 12) |
    ((d.joint_fault & 0x3Fu) << 16) | ((d.wheel_fault & 0x3Fu) << 22);
  put_le32(&f.data[1], bits);
  f.data[5] = static_cast<uint8_t>(d.temp_fet_max);
  f.data[6] = d.arm_rejects;
  e2e_seal(f);
  return f;
}

bool decode_mcu_log_a(const CanFrame & f, McuLogEntry & e)
{
  if (!is(f, kIdMcuLogA, 8)) {
    return false;
  }
  e.seq = le16(&f.data[0]);
  e.t_ms = le32(&f.data[2]);
  e.state = f.data[6];
  e.cause = f.data[7];
  return true;
}

bool decode_mcu_log_b(const CanFrame & f, McuLogEntry & e)
{
  if (!is(f, kIdMcuLogB, 8)) {
    return false;
  }
  e.seq = le16(&f.data[0]);
  e.kind = f.data[2] & 0x0F;
  e.boot = f.data[2] >> 4;
  e.detail = f.data[3];
  e.temp = static_cast<int8_t>(f.data[4]);
  e.v_bus = f.data[5] * 0.2;
  e.i_bus = static_cast<int16_t>(le16(&f.data[6])) * 0.1;
  return true;
}

void encode_mcu_log(const McuLogEntry & e, CanFrame & a, CanFrame & b)
{
  a = frame(kIdMcuLogA, 8);
  put_le16(&a.data[0], e.seq);
  put_le32(&a.data[2], e.t_ms);
  a.data[6] = e.state;
  a.data[7] = e.cause;
  b = frame(kIdMcuLogB, 8);
  put_le16(&b.data[0], e.seq);
  b.data[2] = static_cast<uint8_t>((e.kind & 0x0F) | ((e.boot & 0x0F) << 4));
  b.data[3] = e.detail;
  b.data[4] = static_cast<uint8_t>(e.temp);
  b.data[5] = static_cast<uint8_t>(std::llround(std::clamp(e.v_bus / 0.2, 0.0, 255.0)));
  put_le16(&b.data[6], static_cast<uint16_t>(clamp16(e.i_bus * 10.0)));
}

// ---- 단위 ----
int16_t rad_to_cdeg(double rad) {return clamp16(rad * 18000.0 / kPi);}

double cdeg_to_rad(int32_t cdeg) {return cdeg * kPi / 18000.0;}

int16_t rad_s_to_mrad_s(double rad_s) {return clamp16(rad_s * 1000.0);}

double mrad_s_to_rad_s(int32_t v) {return v * 0.001;}

Twist wheels_to_twist(double left_rad_s, double right_rad_s, double radius_m, double track_m)
{
  const double vl = left_rad_s * radius_m, vr = right_rad_s * radius_m;
  return Twist{(vl + vr) / 2.0, (vr - vl) / track_m};
}

void twist_to_wheels(const Twist & t, double radius_m, double track_m, double & left_rad_s, double & right_rad_s)
{
  left_rad_s = (t.v - t.w * track_m / 2.0) / radius_m;
  right_rad_s = (t.v + t.w * track_m / 2.0) / radius_m;
}

}  // namespace orchard_hw
