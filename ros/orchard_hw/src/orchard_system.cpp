#include "orchard_hw/orchard_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

#include "pluginlib/class_list_macros.hpp"

namespace orchard_hw
{
namespace
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

std::string param(const std::unordered_map<std::string, std::string> & m, const std::string & k,
                  const std::string & def)
{
  auto it = m.find(k);
  return it == m.end() ? def : it->second;
}

double dparam(const std::unordered_map<std::string, std::string> & m, const std::string & k, double def)
{
  auto it = m.find(k);
  return it == m.end() ? def : std::stod(it->second);
}

bool bparam(const std::unordered_map<std::string, std::string> & m, const std::string & k, bool def)
{
  auto it = m.find(k);
  if (it == m.end()) {
    return def;
  }
  return it->second == "true" || it->second == "1" || it->second == "True";
}

constexpr double kDeg = M_PI / 180.0;
}  // namespace

CallbackReturn OrchardSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & hw = info_.hardware_parameters;
  sbc_bus_name_ = param(hw, "sbc_bus", "mock");
  cfg_.cycle_s = dparam(hw, "cycle_s", 0.01);
  cfg_.timeout_cycles = static_cast<int>(dparam(hw, "timeout_cycles", 5));
  cfg_.status_timeout_cycles = static_cast<int>(dparam(hw, "status_timeout_cycles", 6));
  cfg_.max_fet_temp_c = dparam(hw, "max_fet_temp_c", 80.0);
  cfg_.keep_out_guard = bparam(hw, "keep_out_guard", true);
  cfg_.video_guard = bparam(hw, "video_guard", false);
  cfg_.video_warn_ms = dparam(hw, "video_warn_ms", 300.0);
  cfg_.video_stop_ms = dparam(hw, "video_stop_ms", 500.0);
  cfg_.vel_window_cycles = static_cast<int>(dparam(hw, "vel_window_cycles", 5));
  cfg_.wheel_radius_m = dparam(hw, "wheel_radius_mm", 125.0) / 1000.0;
  cfg_.track_m = dparam(hw, "track_mm", 1058.0) / 1000.0;
  // 데드맨을 소프트웨어가 대신 누르는 것이므로 모의 MCU 에서만 허용한다
  mock_operator_ = bparam(hw, "mock_operator", false);
  if (mock_operator_ && sbc_bus_name_ != "mock") {
    RCLCPP_ERROR(get_logger(), "mock_operator 는 sbc_bus=mock 에서만 쓸 수 있음: 무시");
    mock_operator_ = false;
  }
  // 모의 고장 주입 (시연·통합 시험용): "J4:15.0" = 활성화 15 s 뒤 J4 드라이버 침묵 (모의 MCU 가 50 ms 뒤 stale 보고)
  const std::string inject = param(hw, "mock_fault", "");
  if (auto colon = inject.find(':'); colon != std::string::npos) {
    mock_fault_joint_ = inject.substr(0, colon);
    mock_fault_after_cycles_ = static_cast<long>(std::stod(inject.substr(colon + 1)) / cfg_.cycle_s);
  }

  for (const auto & j : info_.joints) {
    const auto & p = j.parameters;
    const std::string role = param(p, "role", "");
    if (role == "arm") {
      JointConfig c;
      c.name = j.name;
      c.node = static_cast<uint8_t>(dparam(p, "node", 0));
      c.max_vel_rad_s = dparam(p, "max_vel_deg_s", 30.0) * kDeg;
      if (c.node < 1 || c.node > 6) {
        RCLCPP_ERROR(get_logger(), "관절 %s: node 는 1..6", j.name.c_str());
        return CallbackReturn::ERROR;
      }
      cfg_.joints.push_back(c);
      joint_names_.push_back(j.name);
      mock_initial_rad_.push_back(dparam(p, "mock_initial_deg", 0.0) * kDeg);
    } else if (role == "wheel") {
      WheelConfig c;
      c.name = j.name;
      c.unit = static_cast<uint8_t>(dparam(p, "unit", 0));
      if (c.unit < 11 || c.unit > 16) {
        RCLCPP_ERROR(get_logger(), "휠 %s: unit 은 11..16", j.name.c_str());
        return CallbackReturn::ERROR;
      }
      cfg_.wheels.push_back(c);
      wheel_names_.push_back(j.name);
    } else if (role == "weeder_slide") {
      if (!slide_name_.empty()) {
        RCLCPP_ERROR(get_logger(), "weeder_slide 관절은 하나만: %s", j.name.c_str());
        return CallbackReturn::ERROR;
      }
      slide_name_ = j.name;
      slide_stow_m_ = slide_prev_m_ = dparam(p, "stow_mm", 450.0) / 1000.0;
    } else {
      RCLCPP_ERROR(get_logger(), "관절 %s: role 매개변수는 arm, wheel 또는 weeder_slide", j.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  if (!cfg_.joints.empty() && cfg_.joints.size() != 6) {
    cfg_.keep_out_guard = false;   // 금지 구역 판정은 J1..J6 6 개가 있을 때만
  }
  for (const auto & g : info_.gpios) {
    has_gpio_ |= g.name == "orchard_link";
    has_weeder_gpio_ |= g.name == "orchard_weeder";
  }
  joint_cmd_.assign(cfg_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  wheel_cmd_.assign(cfg_.wheels.size(), 0.0);
  return CallbackReturn::SUCCESS;
}

CallbackReturn OrchardSystem::on_configure(const rclcpp_lifecycle::State &)
{
  std::shared_ptr<CanBus> bus;
  if (sbc_bus_name_ == "mock") {
    mock_ = std::make_shared<MockMcu>(cfg_.cycle_s, cfg_.wheel_radius_m, cfg_.track_m);
    for (int i = 0; i < 6; ++i) {   // 설정에 없는 관절도 MCU 는 위치를 보고한다
      auto it = std::find_if(cfg_.joints.begin(), cfg_.joints.end(),
                             [i](const JointConfig & c) {return c.node == i + 1;});
      if (it == cfg_.joints.end()) {
        mock_->add_joint(static_cast<uint8_t>(i), 0.0, 0.5);
      } else {
        const auto k = static_cast<std::size_t>(it - cfg_.joints.begin());
        mock_->add_joint(static_cast<uint8_t>(i), mock_initial_rad_[k], it->max_vel_rad_s);
      }
    }
    for (const auto & w : cfg_.wheels) {
      mock_->add_wheel(static_cast<uint8_t>(w.unit - 11));
    }
    if (has_weeder_gpio_ || !slide_name_.empty()) {
      mock_->add_weeder(slide_stow_m_ * 1000.0);
    }
    bus = mock_;
  } else {
    auto sc = std::make_shared<SocketCanBus>(sbc_bus_name_);
    if (!sc->ok()) {
      RCLCPP_ERROR(get_logger(), "SocketCAN %s 를 열 수 없음", sbc_bus_name_.c_str());
      return CallbackReturn::ERROR;
    }
    bus = sc;
  }
  link_ = std::make_unique<OrchardLink>(cfg_, bus);
  // 첫 피드백 대기 (최대 50 주기): MCU_STATUS, 관절 위치, 휠 속도
  for (int i = 0; i < 50 && !link_->all_feedback(); ++i) {
    link_->receive();
    if (!mock_) {
      std::this_thread::sleep_for(std::chrono::duration<double>(cfg_.cycle_s));
    }
  }
  if (!link_->all_feedback()) {
    RCLCPP_ERROR(get_logger(), "MCU 피드백 없음 (MCU_STATUS %s): %s", link_->have_status() ? "있음" : "없음",
                 link_->fault_text().c_str());
    return CallbackReturn::ERROR;
  }
  link_->request_log(0, 0, 32);   // 최근 MCU 사건 기록 (G12)
  link_->clear_faults();
  publish_states();
  RCLCPP_INFO(get_logger(), "구성 완료: 관절 %zu, 휠 %zu, SBC-MCU 버스 %s, 주기 %.0f Hz, MCU 상태 %u",
              cfg_.joints.size(), cfg_.wheels.size(), sbc_bus_name_.c_str(), 1.0 / cfg_.cycle_s,
              static_cast<unsigned>(link_->mcu_status().state));
  return CallbackReturn::SUCCESS;
}

CallbackReturn OrchardSystem::on_activate(const rclcpp_lifecycle::State &)
{
  link_->clear_faults();
  reported_error_ = false;
  active_cycles_ = 0;
  for (std::size_t i = 0; i < cfg_.joints.size(); ++i) {
    joint_cmd_[i] = link_->joints()[i].pos;
    set_command(joint_names_[i] + "/position", joint_cmd_[i]);
  }
  for (std::size_t i = 0; i < cfg_.wheels.size(); ++i) {
    wheel_cmd_[i] = 0.0;
    set_command(wheel_names_[i] + "/velocity", 0.0);
  }
  // 드라이버 활성화는 MCU 가 조작자 요청 (ENABLE → ARM/DRIVE) 으로 한다. 여기서는 지령 송신만 시작한다.
  return CallbackReturn::SUCCESS;
}

CallbackReturn OrchardSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (link_) {
    // 마지막 지령: 팔은 제자리, 휠 0, 데드맨 놓음. 이후 SBC_HEARTBEAT 가 끊겨 MCU 가 60 ms 뒤 정지한다 (G3)
    OperatorInput none;
    none.op_seq = 0.0;
    none.op_age_ms = 255.0;
    for (int k = 0; k < 2; ++k) {
      link_->receive();
      link_->send(std::vector<double>(cfg_.joints.size(), std::numeric_limits<double>::quiet_NaN()),
                  std::vector<double>(cfg_.wheels.size(), 0.0), none);
    }
  }
  return CallbackReturn::SUCCESS;
}

void OrchardSystem::publish_states()
{
  for (std::size_t i = 0; i < cfg_.joints.size(); ++i) {
    const auto & s = link_->joints()[i];
    set_state(joint_names_[i] + "/position", s.pos);
    set_state(joint_names_[i] + "/velocity", s.vel);
    set_state(joint_names_[i] + "/fault", static_cast<double>(s.fault));
  }
  for (std::size_t i = 0; i < cfg_.wheels.size(); ++i) {
    const auto & s = link_->wheels()[i];
    set_state(wheel_names_[i] + "/position", s.pos);
    set_state(wheel_names_[i] + "/velocity", s.vel);
    set_state(wheel_names_[i] + "/fault", static_cast<double>(s.fault));
  }
  if (has_gpio_) {
    const auto & st = link_->mcu_status();
    set_state("orchard_link/ok", link_->ok() ? 1.0 : 0.0);
    set_state("orchard_link/fault_bits", static_cast<double>(link_->fault_bits()));
    set_state("orchard_link/keep_out", static_cast<double>(link_->keep_out_mask()));
    set_state("orchard_link/keep_out_count", static_cast<double>(link_->keep_out_rejections()));
    set_state("orchard_link/mcu_state", static_cast<double>(st.state));
    set_state("orchard_link/mcu_cause", static_cast<double>(st.cause));
    set_state("orchard_link/mcu_cause_detail", static_cast<double>(st.cause_detail));
    set_state("orchard_link/mcu_flags", static_cast<double>(st.flags));
    set_state("orchard_link/mcu_arm_rejects", static_cast<double>(link_->mcu_driver().arm_rejects));
    set_state("orchard_link/mcu_log_count", static_cast<double>(link_->log_count()));
    set_state("orchard_link/v_bus", link_->mcu_snapshot().v_bus);
    set_state("orchard_link/video_state", static_cast<double>(link_->video_state()));
  }
  if (!slide_name_.empty()) {
    const double pos = link_->have_weeder() ? link_->mcu_weeder().slide_pos_mm / 1000.0 : slide_stow_m_;
    set_state(slide_name_ + "/position", pos);
    set_state(slide_name_ + "/velocity", (pos - slide_prev_m_) / cfg_.cycle_s);
    slide_prev_m_ = pos;
  }
  if (has_weeder_gpio_) {
    const auto & w = link_->mcu_weeder();
    set_state("orchard_weeder/mode", static_cast<double>(w.mode));
    set_state("orchard_weeder/slide_state", static_cast<double>(w.slide_state));
    set_state("orchard_weeder/flags", static_cast<double>(w.flags));
    set_state("orchard_weeder/slide_pos_mm", static_cast<double>(w.slide_pos_mm));
    set_state("orchard_weeder/head_rpm", static_cast<double>(w.head_rpm));
  }
}

return_type OrchardSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (mock_ && mock_fault_after_cycles_ >= 0 && ++active_cycles_ == mock_fault_after_cycles_) {
    for (const auto & j : cfg_.joints) {
      if (j.name == mock_fault_joint_) {
        RCLCPP_WARN(get_logger(), "모의 고장 주입: %s 드라이버 침묵", j.name.c_str());
        mock_->set_joint_silent(static_cast<uint8_t>(j.node - 1), true);
      }
    }
  }
  link_->receive();
  publish_states();
  for (const auto & e : link_->take_log()) {   // MCU 사건 기록 (G12): 고장·거부·워치독은 경고
    const bool bad = e.kind == 2 || e.kind == 3 || e.kind == 4;
    if (bad) {
      RCLCPP_WARN(get_logger(), "MCU 기록 #%u t=%u ms 종류 %u 상태 %u 원인 %u 세부 %u", e.seq, e.t_ms, e.kind,
                  e.state, e.cause, e.detail);
    } else {
      RCLCPP_INFO(get_logger(), "MCU 기록 #%u t=%u ms 종류 %u 상태 %u 원인 %u", e.seq, e.t_ms, e.kind, e.state,
                  e.cause);
    }
  }
  if (!link_->ok()) {
    if (!reported_error_) {
      RCLCPP_ERROR(get_logger(), "MCU 링크·드라이버 고장: %s", link_->fault_text().c_str());
      reported_error_ = true;
    }
    return return_type::ERROR;
  }
  return return_type::OK;
}

return_type OrchardSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  for (std::size_t i = 0; i < cfg_.joints.size(); ++i) {
    joint_cmd_[i] = get_command<double>(joint_names_[i] + "/position");
  }
  for (std::size_t i = 0; i < cfg_.wheels.size(); ++i) {
    wheel_cmd_[i] = get_command<double>(wheel_names_[i] + "/velocity");
  }
  OperatorInput op;
  if (has_gpio_) {
    op.request = get_command<double>("orchard_link/request");
    op.deadman = get_command<double>("orchard_link/deadman");
    op.tool_hold = get_command<double>("orchard_link/tool_hold");
    op.op_seq = get_command<double>("orchard_link/op_seq");
    op.op_age_ms = get_command<double>("orchard_link/op_age_ms");
    op.sbc_state = get_command<double>("orchard_link/sbc_state");
    op.video_age_ms = get_command<double>("orchard_link/video_age_ms");
  }
  if (has_weeder_gpio_) {
    op.weed_slide_mm = get_command<double>("orchard_weeder/slide_target_mm");
    op.weed_head_rpm = get_command<double>("orchard_weeder/head_rpm");
  }
  if (mock_operator_ && !std::isfinite(op.op_seq) && !std::isfinite(op.deadman)) {
    op.deadman = 1.0;                           // 모의 MCU 전용: 조작자가 데드맨을 누르고 있다고 친다
    op.op_seq = static_cast<double>(++op_cycle_);
    op.op_age_ms = 0.0;
    op.video_age_ms = 0.0;                      // 모의: 영상도 새것
  }
  const uint8_t video_before = link_->video_state();
  const uint32_t before = link_->keep_out_mask();
  if (!link_->send(joint_cmd_, wheel_cmd_, op)) {
    RCLCPP_ERROR(get_logger(), "CAN 전송 실패: %s", link_->fault_text().c_str());
    return return_type::ERROR;
  }
  if (link_->video_state() != video_before) {
    if (link_->video_state() == kVideoStop) {
      RCLCPP_ERROR(get_logger(), "SF-17 영상 %.0f ms: 주행·헤드 정지 (영상 회복 뒤 데드맨 다시 눌러야 풀림)",
                   link_->video_age_ms());
    } else if (link_->video_state() == kVideoWarn) {
      RCLCPP_WARN(get_logger(), "SF-17 영상 지연 %.0f ms", link_->video_age_ms());
    }
  }
  if (link_->keep_out_mask() != 0 && before == 0) {
    RCLCPP_WARN(get_logger(), "금지 구역 지령 거부 (mask %u): 마지막 허용 지령 유지", link_->keep_out_mask());
  }
  return return_type::OK;
}

}  // namespace orchard_hw

PLUGINLIB_EXPORT_CLASS(orchard_hw::OrchardSystem, hardware_interface::SystemInterface)
