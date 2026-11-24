#include "orchard_hw/can_bus.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace orchard_hw
{

// ---------------------------------------------------------------------------
// SocketCAN
// ---------------------------------------------------------------------------
SocketCanBus::SocketCanBus(const std::string & ifname)
{
  fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ < 0) {
    return;
  }
  ifreq ifr{};
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
  sockaddr_can addr{};
  if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
    ::close(fd_);
    fd_ = -1;
    return;
  }
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    ::close(fd_);
    fd_ = -1;
    return;
  }
  ::fcntl(fd_, F_SETFL, O_NONBLOCK);
}

SocketCanBus::~SocketCanBus()
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

bool SocketCanBus::write(const CanFrame & f)
{
  if (fd_ < 0) {
    return false;
  }
  can_frame cf{};
  cf.can_id = f.extended ? ((f.id & CAN_EFF_MASK) | CAN_EFF_FLAG) : (f.id & CAN_SFF_MASK);
  cf.can_dlc = f.dlc;
  std::memcpy(cf.data, f.data.data(), f.dlc);
  return ::write(fd_, &cf, sizeof(cf)) == static_cast<ssize_t>(sizeof(cf));
}

bool SocketCanBus::read(CanFrame & f)
{
  if (fd_ < 0) {
    return false;
  }
  can_frame cf{};
  const ssize_t n = ::read(fd_, &cf, sizeof(cf));
  if (n != static_cast<ssize_t>(sizeof(cf)) || (cf.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG))) {
    return false;
  }
  f.extended = cf.can_id & CAN_EFF_FLAG;
  f.id = f.extended ? (cf.can_id & CAN_EFF_MASK) : (cf.can_id & CAN_SFF_MASK);
  f.dlc = std::min<uint8_t>(cf.can_dlc, 8);
  std::memcpy(f.data.data(), cf.data, f.dlc);
  return true;
}

// ---------------------------------------------------------------------------
// 모의 MCU 게이트웨이
// ---------------------------------------------------------------------------
void MockMcu::add_joint(uint8_t index, double initial_rad, double max_vel_rad_s)
{
  Joint & j = joints_[index];
  j.pos_cdeg = std::round(initial_rad * 18000.0 / M_PI);
  j.target_cdeg = static_cast<int16_t>(j.pos_cdeg);
  j.max_cdeg_s = max_vel_rad_s * 18000.0 / M_PI;
}

void MockMcu::push(CanFrame f)
{
  if (bad_crc_) {
    f.data[f.dlc - 1] ^= 0x5A;
  }
  rx_.push_back(f);
}

void MockMcu::log_event(uint8_t kind, uint8_t cause, uint8_t detail)
{
  McuLogEntry e;
  e.seq = log_seq_++;
  e.t_ms = static_cast<uint32_t>(std::llround(cycle_ * dt_ * 1000.0));
  e.state = static_cast<uint8_t>(state_);
  e.cause = cause;
  e.kind = kind;
  e.detail = detail;
  e.temp = 30;
  e.v_bus = 37.0;
  CanFrame a, b;
  encode_mcu_log(e, a, b);
  rx_.push_back(a);
  rx_.push_back(b);
}

bool MockMcu::write(const CanFrame & f)
{
  if (write_fail_) {
    return false;
  }
  ++written_;
  tx_cycle_.push_back(f);
  if (f.extended) {
    return true;
  }
  const bool e2e = f.id != kIdLogReq;
  if (e2e && !e2e_crc_ok(f)) {
    ++sbc_crc_errors_;   // 펌웨어 orc_e2e_accept 와 같이 버린다
    return true;
  }
  if (f.id == kIdSbcHeartbeat) {
    ++heartbeats_;
  } else if (f.id == kIdOpDrive) {
    if (auto op = decode_op_drive(f)) {
      op_ = *op;
      op_cycle_ = cycle_;
      op_seen_ = true;
    }
  } else if (f.id == kIdOpWeed) {
    if (auto w = decode_op_weed(f)) {
      // 펌웨어와 같이 범위 밖이면 지령 전체를 버린다 (ORC_SLIDE_MIN_MM..MAX_MM, ORC_HEAD_RPM_MAX)
      if (w->slide_target_mm < 450 || w->slide_target_mm > 950 || w->head_rpm > 5000) {
        ++weed_rejects_;
      } else {
        slide_target_mm_ = w->slide_target_mm;
        head_cmd_rpm_ = w->head_rpm == 0 ? 4000 : w->head_rpm;
        weed_cycle_ = cycle_;
        weed_seen_ = true;
        ++weed_cmds_;
      }
    }
  } else if (auto a = decode_op_arm(f, 0)) {
    std::copy(a->begin(), a->end(), arm_a_.begin());
    arm_half_a_ = true;
  } else if (auto b = decode_op_arm(f, 1)) {
    if (arm_half_a_) {
      std::copy(b->begin(), b->end(), arm_a_.begin() + 3);
      for (auto & [i, j] : joints_) {
        j.target_cdeg = arm_a_[i];
      }
      ++arm_cmds_;
      arm_half_a_ = false;
    }
  }
  return true;
}

void MockMcu::begin_cycle()
{
  ++cycle_;
  tx_cycle_.clear();
  if (cycle_ == 1) {
    log_event(0, 1, 0);   // BOOT, POWER_ON
  }
  // 관절: MCU F5 지령은 사양 속도로 목표까지
  std::array<int16_t, 6> pos{};
  McuDriver drv;
  for (auto & [i, j] : joints_) {
    const double step = j.max_cdeg_s * dt_;
    j.pos_cdeg += std::clamp(j.target_cdeg - j.pos_cdeg, -step, step);
    j.silent_cycles = j.silent ? j.silent_cycles + 1 : 0;
    if (j.silent_cycles >= 5) {        // ORC_TO_MKS_MS 50 ms (MKS 31H, J2 는 CANopen TPDO1)
      drv.joint_stale |= 1u << i;
      if (!j.logged) {
        log_event(2, 9, i);            // FAULT, MKS_TIMEOUT, 관절 번호
        j.logged = true;
      }
    }
    if (j.fault) {
      drv.joint_fault |= 1u << i;
    }
    pos[i] = static_cast<int16_t>(std::llround(j.pos_cdeg));
  }
  // 휠: 데드맨 + 신선한 조작 데이터일 때만 v, w
  const double age_ms = op_.op_age_ms + (cycle_ - op_cycle_) * dt_ * 1000.0;
  Twist t;
  if (op_seen_ && op_.deadman && age_ms < 60.0) {
    t = Twist{op_.v, op_.w};
  }
  double wl = 0, wr = 0;
  twist_to_wheels(t, r_, track_, wl, wr);
  std::array<int16_t, 6> vel{};
  double hot = -1e9;
  for (auto & [i, w] : wheels_) {
    const double target = i < 3 ? wl : wr;
    w.vel += (target - w.vel) * std::min(1.0, dt_ / 0.05);
    w.silent_cycles = w.silent ? w.silent_cycles + 1 : 0;
    if (w.silent_cycles >= 5) {        // ORC_TO_VESC_MS 50 ms
      drv.wheel_stale |= 1u << i;
    }
    if (w.temp_fet > hot) {
      hot = w.temp_fet;
      drv.hot_wheel = static_cast<uint8_t>(i + 1);
    }
    vel[i] = rad_s_to_mrad_s(w.vel);
  }
  // 예초 장치: 신선한 조작 데이터 + 신선한 예초 지령일 때만 슬라이드·헤드가 움직인다
  const bool op_live = op_seen_ && op_.deadman && age_ms < 60.0;
  const bool weed_live = op_live && weed_seen_ && (cycle_ - weed_cycle_) * dt_ * 1000.0 < 60.0;
  double slide_target = weed_live ? slide_target_mm_ : slide_mm_;
  const double slide_step = 800.0 * dt_;   // ORC_SLIDE_SPEED_MMPS
  slide_mm_ += std::clamp(slide_target - slide_mm_, -slide_step, slide_step);
  drv.temp_fet_max = static_cast<int8_t>(std::clamp(std::lround(hot > -1e8 ? hot : 0.0), -128L, 127L));
  if (frozen_) {
    return;
  }
  if (!joints_.empty()) {
    push(encode_mcu_joint(0, cnt_[0]++, {pos[0], pos[1], pos[2]}));
    push(encode_mcu_joint(1, cnt_[1]++, {pos[3], pos[4], pos[5]}));
  }
  if (!wheels_.empty()) {
    push(encode_mcu_wheel(0, cnt_[2]++, {vel[0], vel[1], vel[2]}));
    push(encode_mcu_wheel(1, cnt_[3]++, {vel[3], vel[4], vel[5]}));
  }
  drv.counter = cnt_[4]++;
  push(encode_mcu_driver(drv));
  if (cycle_ % 2 == 0) {
    McuStatus st;
    st.counter = cnt_[5]++;
    st.state = static_cast<uint8_t>(state_);
    st.cause = cause_;
    st.flags = 0x27;   // op_link_ok, comm_ok, estop_chain_ok, main_power_on
    push(encode_mcu_status(st));
  }
  if (weeder_on_ && cycle_ % 2 == 0) {
    McuWeeder w;
    w.counter = cnt_[6]++;
    w.mode = weed_live ? 2 : 1;                                   // WEED / PATROL
    const bool parked = std::abs(slide_mm_ - stow_mm_) < 5.0 && !weed_live;
    w.slide_state = parked ? 2 : 3;                               // PARK / TRACK
    w.head_rpm = static_cast<int16_t>(weed_live ? head_cmd_rpm_ : 0);
    w.flags = 0x01;                                               // homed
    if (parked) {
      w.flags |= 0x02;                                            // home_sw
    }
    if (weed_live) {
      w.flags |= 0x10 | 0x20;                                     // head_run, head_turning
    }
    w.slide_pos_mm = static_cast<int16_t>(std::lround(slide_mm_));
    push(encode_mcu_weeder(w));
  }
  if (cycle_ % 10 == 0) {
    McuSnapshot sn;
    sn.v_bus = 37.0;
    sn.i_bus = 12.0;
    sn.temp_max = 35;
    sn.v_after_k1 = 36.9;
    push(encode_mcu_snapshot(sn));
  }
}

bool MockMcu::read(CanFrame & f)
{
  if (rx_.empty()) {
    return false;
  }
  f = rx_.front();
  rx_.pop_front();
  return true;
}

}  // namespace orchard_hw
