#include "orchard_hw/link.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "orchard_hw/keep_out.hpp"

namespace orchard_hw
{

std::string fault_bits_text(uint32_t bits)
{
  if (bits == 0) {
    return "OK";
  }
  std::string s;
  const std::pair<uint32_t, const char *> names[] = {
    {kFaultTimeout, "TIMEOUT"}, {kFaultChecksum, "CHECKSUM"}, {kFaultDriver, "DRIVER"},
    {kFaultOverTemp, "OVER_TEMP"}, {kFaultBusWrite, "BUS_WRITE"}, {kFaultMcu, "MCU_FAULT"}};
  for (const auto & [b, n] : names) {
    if (bits & b) {
      s += s.empty() ? n : std::string("|") + n;
    }
  }
  return s;
}

OrchardLink::OrchardLink(LinkConfig cfg, std::shared_ptr<CanBus> sbc_bus)
: cfg_(std::move(cfg)), bus_(std::move(sbc_bus)), joints_(cfg_.joints.size()), wheels_(cfg_.wheels.size())
{
  last_counter_.fill(-1);
}

bool OrchardLink::write(const CanFrame & f)
{
  if (!bus_ || !bus_->write(f)) {
    link_fault_ |= kFaultBusWrite;
    return false;
  }
  return true;
}

bool OrchardLink::fresh(const CanFrame & f)
{
  const std::size_t k = f.id & 0x0F;
  if (!e2e_crc_ok(f)) {
    if (++crc_run_[k] >= cfg_.crc_error_limit) {
      link_fault_ |= kFaultChecksum;
    }
    return false;
  }
  crc_run_[k] = 0;
  if (f.id == kIdMcuSnapshot) {
    return true;   // CRC 만 (카운터 없음)
  }
  if (last_counter_[k] == f.data[0]) {
    return false;  // 멈춘 송신기: 신선하지 않음
  }
  last_counter_[k] = f.data[0];
  return true;
}

void OrchardLink::receive()
{
  ++cycle_;
  if (bus_) {
    bus_->begin_cycle();
  }
  for (auto & j : joints_) {
    j.updated = false;
  }
  for (auto & w : wheels_) {
    w.updated = false;
  }
  bool status_rx = false;
  CanFrame f;
  while (bus_ && bus_->read(f)) {
    if (f.extended || f.id < kIdMcuStatus || f.id > kIdLogReq) {
      continue;
    }
    if (f.id == kIdMcuLogA || f.id == kIdMcuLogB) {
      McuLogEntry e = log_partial_;
      if (f.id == kIdMcuLogA && decode_mcu_log_a(f, e)) {
        log_partial_ = e;
        log_have_a_ = true;
      } else if (f.id == kIdMcuLogB && log_have_a_ && decode_mcu_log_b(f, e) && e.seq == log_partial_.seq) {
        log_.push_back(e);
        ++log_total_;
        while (log_.size() > 64) {
          log_.pop_front();
        }
        log_have_a_ = false;
      }
      continue;
    }
    if (!fresh(f)) {
      continue;
    }
    if (f.id == kIdMcuJointA || f.id == kIdMcuJointB) {
      const uint8_t half = f.id == kIdMcuJointB;
      auto p = decode_mcu_joint(f, half);
      for (int k = 0; k < 3; ++k) {
        mcu_joint_cdeg_[3 * half + k] = (*p)[k];
        mcu_joint_seen_[3 * half + k] = true;
      }
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        const int idx = cfg_.joints[i].node - 1;
        if (idx / 3 != half) {
          continue;
        }
        JointState & s = joints_[i];
        s.pos = cdeg_to_rad(mcu_joint_cdeg_[idx]);
        s.hist.push_back(s.pos);
        while (static_cast<int>(s.hist.size()) > cfg_.vel_window_cycles + 1) {
          s.hist.pop_front();
        }
        s.vel = s.hist.size() > 1 ? (s.hist.back() - s.hist.front()) / ((s.hist.size() - 1) * cfg_.cycle_s) : 0.0;
        s.have = s.updated = true;
        s.missed = 0;
      }
    } else if (f.id == kIdMcuWheelA || f.id == kIdMcuWheelB) {
      const uint8_t half = f.id == kIdMcuWheelB;
      auto v = decode_mcu_wheel(f, half);
      for (std::size_t i = 0; i < wheels_.size(); ++i) {
        const int idx = cfg_.wheels[i].unit - 11;
        if (idx / 3 != half) {
          continue;
        }
        WheelState & s = wheels_[i];
        s.vel = mrad_s_to_rad_s((*v)[idx % 3]);
        s.have = s.updated = true;
        s.missed = 0;
      }
    } else if (f.id == kIdMcuDriver) {
      driver_ = *decode_mcu_driver(f);
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        const uint32_t bit = 1u << (cfg_.joints[i].node - 1);
        joints_[i].fault |= (driver_.joint_stale & bit ? static_cast<uint32_t>(kFaultTimeout) : 0u) | (driver_.joint_fault & bit ? static_cast<uint32_t>(kFaultDriver) : 0u);
      }
      for (std::size_t i = 0; i < wheels_.size(); ++i) {
        const int idx = cfg_.wheels[i].unit - 11;
        const uint32_t bit = 1u << idx;
        wheels_[i].fault |= (driver_.wheel_stale & bit ? static_cast<uint32_t>(kFaultTimeout) : 0u) | (driver_.wheel_fault & bit ? static_cast<uint32_t>(kFaultDriver) : 0u);
        if (driver_.hot_wheel == idx + 1 && driver_.temp_fet_max > cfg_.max_fet_temp_c) {
          wheels_[i].fault |= kFaultOverTemp;
        }
      }
    } else if (f.id == kIdMcuStatus) {
      status_ = *decode_mcu_status(f);
      have_status_ = status_rx = true;
      if (status_.state == static_cast<uint8_t>(McuState::Fault)) {
        link_fault_ |= kFaultMcu;
      }
    } else if (f.id == kIdMcuSnapshot) {
      snapshot_ = *decode_mcu_snapshot(f);
    } else if (f.id == kIdMcuWeeder) {
      weeder_ = *decode_mcu_weeder(f);
      have_weeder_ = true;
    }
  }
  status_missed_ = status_rx ? 0 : status_missed_ + 1;
  if (have_status_ && status_missed_ > cfg_.status_timeout_cycles) {
    link_fault_ |= kFaultTimeout;
  }
  for (auto & j : joints_) {
    if (!j.updated) {
      j.vel = 0.0;
      j.hist.clear();
      if (++j.missed > cfg_.timeout_cycles) {
        j.fault |= kFaultTimeout;
      }
    }
  }
  for (auto & w : wheels_) {
    if (!w.updated && ++w.missed > cfg_.timeout_cycles) {
      w.fault |= kFaultTimeout;
    }
    w.pos += w.vel * cfg_.cycle_s;
  }
}

bool OrchardLink::send(const std::vector<double> & joint_cmd_rad, const std::vector<double> & wheel_cmd_rad_s,
                       const OperatorInput & op)
{
  bool ok = true;
  // ---- 팔: 금지 구역 지령은 내보내지 않고 마지막 허용 지령을 유지 ----
  std::vector<double> cmd(joints_.size());
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const double c = i < joint_cmd_rad.size() ? joint_cmd_rad[i] : NAN;
    cmd[i] = std::isfinite(c) ? c : (joints_[i].have_cmd ? joints_[i].last_cmd : joints_[i].pos);
  }
  // 동기 속도 제한: MCU 는 F5 를 관절별 사양 속도로 보내므로 큰 지령 변화 (거부 뒤 재개 등) 를 그대로 넘기면
  // 관절마다 도착 시각이 달라 실제 경로가 직선에서 벗어난다 (금지 구역을 가로지를 수 있음). 그래서 한 주기 변화를
  // 가장 느린 관절의 max_vel × 주기에 맞춰 모든 관절을 같은 비율로 줄인다. JTC 의 정상 궤적은 이 안이다.
  double scale = 1.0;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const double d = std::abs(cmd[i] - joints_[i].last_cmd);
    if (joints_[i].have_cmd && d > 1e-12) {
      scale = std::min(scale, cfg_.joints[i].max_vel_rad_s * cfg_.cycle_s / d);
    }
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    if (joints_[i].have_cmd) {
      cmd[i] = joints_[i].last_cmd + (cmd[i] - joints_[i].last_cmd) * scale;
    }
    // 링크 분해능 (0.01°) 으로 자른다: 금지 구역 판정은 MCU 로 실제 나가는 값으로 한다
    cmd[i] = cdeg_to_rad(rad_to_cdeg(cmd[i]));
  }
  keep_out_mask_ = 0;
  if (cfg_.keep_out_guard && joints_.size() == 6) {
    std::array<double, 6> q_deg{};
    for (std::size_t i = 0; i < 6; ++i) {
      q_deg[cfg_.joints[i].node - 1] = cmd[i] * 180.0 / M_PI;
    }
    keep_out_mask_ = keep_out(q_deg);
    if (keep_out_mask_ != 0) {
      ++keep_out_rejections_;
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        cmd[i] = joints_[i].have_cmd ? joints_[i].last_cmd : joints_[i].pos;
      }
    }
  }
  // 6 관절 위치를 모두 알기 전에는 팔 지령을 보내지 않는다 (모르는 관절에 0° 를 지령하지 않도록)
  const bool all_seen = std::all_of(mcu_joint_seen_.begin(), mcu_joint_seen_.end(), [](bool b) {return b;});
  if (!joints_.empty() && all_seen) {
    std::array<int16_t, 6> t = mcu_joint_cdeg_;   // 설정에 없는 관절은 MCU 가 보고한 위치를 유지
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      t[cfg_.joints[i].node - 1] = rad_to_cdeg(cmd[i]);
      joints_[i].last_cmd = cmd[i];
      joints_[i].have_cmd = true;
    }
    ok &= write(encode_op_arm(0, cnt_a_++, {t[0], t[1], t[2]}));
    ok &= write(encode_op_arm(1, cnt_b_++, {t[3], t[4], t[5]}));
  }
  // ---- 주행·조작자·하트비트 50 Hz ----
  if (cycle_ % 2 == 0) {
    double sum[2] = {0, 0};
    int n[2] = {0, 0};
    for (std::size_t i = 0; i < wheels_.size(); ++i) {
      const double w = i < wheel_cmd_rad_s.size() && std::isfinite(wheel_cmd_rad_s[i]) ? wheel_cmd_rad_s[i] : 0.0;
      const int side = cfg_.wheels[i].unit >= 14;
      sum[side] += w;
      ++n[side];
    }
    const Twist tw = wheels_to_twist(n[0] ? sum[0] / n[0] : 0.0, n[1] ? sum[1] / n[1] : 0.0, cfg_.wheel_radius_m,
                                     cfg_.track_m);
    // 조작 패킷 나이 = teleop_bridge 가 쓴 나이 + op_seq 가 바뀐 뒤 지난 시간. 모르면 255 (MCU 가 무시)
    if (std::isfinite(op.op_seq) && op.op_seq != op_seq_) {
      op_seq_ = op.op_seq;
      op_seq_cycle_ = cycle_;
      op_age_at_seq_ = std::isfinite(op.op_age_ms) ? op.op_age_ms : 0.0;
      video_at_seq_ = op.video_age_ms;
    }
    double age = 255.0;
    if (std::isfinite(op_seq_)) {
      age = op_age_at_seq_ + (cycle_ - op_seq_cycle_) * cfg_.cycle_s * 1000.0;
    }
    // ---- SF-17 영상 신선도 ----
    const bool deadman_in = std::isfinite(op.deadman) && op.deadman > 0.5;
    if (cfg_.video_guard) {
      video_age_ = std::isfinite(op_seq_) && std::isfinite(video_at_seq_) ?
        video_at_seq_ + (cycle_ - op_seq_cycle_) * cfg_.cycle_s * 1000.0 : INFINITY;
      if (video_age_ > cfg_.video_stop_ms && !video_latched_) {
        video_latched_ = true;
        video_seen_release_ = false;
        ++video_stops_;
      }
      if (video_latched_) {
        if (!deadman_in) {video_seen_release_ = true;}
        if (video_seen_release_ && video_age_ <= cfg_.video_warn_ms && deadman_in) {
          video_latched_ = false;   // 영상 회복 + 데드맨 다시 누름
        }
      }
      video_state_ = video_latched_ ? kVideoStop : (video_age_ > cfg_.video_warn_ms ? kVideoWarn : kVideoOk);
    } else {
      video_age_ = NAN;
      video_state_ = kVideoOk;
      video_latched_ = false;
    }
    const bool video_stop = video_state_ == kVideoStop;
    OpDrive d;
    d.request = std::isfinite(op.request) ? static_cast<uint8_t>(std::clamp(op.request, 0.0, 15.0)) : 0;
    d.deadman = deadman_in && !video_stop;
    d.tool_hold = std::isfinite(op.tool_hold) && op.tool_hold > 0.5 && !video_stop;
    d.v = video_stop ? 0.0 : tw.v;
    d.w = video_stop ? 0.0 : tw.w;
    d.op_age_ms = static_cast<uint8_t>(std::clamp(std::round(age), 0.0, 255.0));
    last_op_age_ = d.op_age_ms;
    ok &= write(encode_op_drive(cnt_op_++, d));
    const uint8_t sbc_state = std::isfinite(op.sbc_state) ? static_cast<uint8_t>(std::clamp(op.sbc_state, 0.0, 255.0)) : 0;
    ok &= write(encode_sbc_heartbeat(cnt_hb_++, sbc_state, 0));
    if (std::isfinite(op.weed_slide_mm)) {
      OpWeed wd;
      wd.slide_target_mm = static_cast<uint16_t>(std::clamp(std::round(op.weed_slide_mm), 0.0, 65535.0));
      wd.head_rpm = std::isfinite(op.weed_head_rpm) ?
        static_cast<uint16_t>(std::clamp(std::round(op.weed_head_rpm), 0.0, 65535.0)) : 0;
      if (video_stop) {wd.head_rpm = 0;}
      ok &= write(encode_op_weed(cnt_weed_++, wd));
    }
  }
  return ok;
}

bool OrchardLink::request_log(uint8_t ring, uint16_t from_seq, uint8_t count)
{
  return write(encode_log_req(ring, from_seq, count));
}

std::vector<McuLogEntry> OrchardLink::take_log()
{
  std::vector<McuLogEntry> out(log_.begin(), log_.end());
  log_.clear();
  return out;
}

void OrchardLink::clear_faults()
{
  link_fault_ = 0;
  crc_run_.fill(0);
  status_missed_ = 0;
  for (auto & j : joints_) {
    j.fault = 0;
    j.missed = 0;
  }
  for (auto & w : wheels_) {
    w.fault = 0;
    w.missed = 0;
  }
}

uint32_t OrchardLink::fault_bits() const
{
  uint32_t b = link_fault_;
  for (const auto & j : joints_) {
    b |= j.fault;
  }
  for (const auto & w : wheels_) {
    b |= w.fault;
  }
  return b;
}

std::string OrchardLink::fault_text() const
{
  std::string s;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    if (joints_[i].fault) {
      s += cfg_.joints[i].name + ":" + fault_bits_text(joints_[i].fault) + " ";
    }
  }
  for (std::size_t i = 0; i < wheels_.size(); ++i) {
    if (wheels_[i].fault) {
      s += cfg_.wheels[i].name + ":" + fault_bits_text(wheels_[i].fault) + " ";
    }
  }
  if (link_fault_) {
    s += "mcu_link:" + fault_bits_text(link_fault_);
  }
  return s.empty() ? "OK" : s;
}

bool OrchardLink::all_feedback() const
{
  return have_status_ &&
         std::all_of(joints_.begin(), joints_.end(), [](const JointState & j) {return j.have;}) &&
         std::all_of(wheels_.begin(), wheels_.end(), [](const WheelState & w) {return w.have;});
}

}  // namespace orchard_hw
