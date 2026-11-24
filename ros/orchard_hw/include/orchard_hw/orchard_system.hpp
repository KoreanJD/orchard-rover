// ros2_control 하드웨어 인터페이스 (WBS G4): 팔 6 관절 (위치 지령) + 휠 6 개 (속도 지령).
// SBC 는 MCU 게이트웨이하고만 CAN 으로 통신한다 (hardware/can/orchard_sbc.dbc, MCU FDCAN3). 드라이버 프레임은 MCU 가 만든다.
//
// URDF <ros2_control> 의 hardware 매개변수:
//   sbc_bus                "mock" (모의 MCU, 하드웨어 없음) 또는 SocketCAN 이름 (can0)
//   cycle_s                0.01 (controller_manager update_rate 100 Hz 와 맞춤)
//   timeout_cycles, status_timeout_cycles, max_fet_temp_c, keep_out_guard, vel_window_cycles,
//   wheel_radius_mm, track_mm (휠 지령 → SBC_OP_DRIVE v, w), mock_operator, mock_fault
// 관절 매개변수: role=arm, node (관절 번호 1..6), max_vel_deg_s (모의 MCU 속도), mock_initial_deg.
//               ratio, sign, offset_deg 는 MCU (orc_config.h) 참고값이라 여기서는 읽지 않는다.
// 휠 매개변수:   role=wheel, unit (11..16 = FL ML RL FR MR RR)
// 예초 슬라이드 (1차, 선택): role=weeder_slide, stow_mm (홈 = 운반 자리 450). 상태만 (position m, velocity m/s):
//               MCU_WEEDER.slide_pos_mm 을 joint_states 로 내보내 URDF 프리즘 관절 weeder_slide 의 TF 를 만든다.
//               지령은 GPIO orchard_weeder/slide_target_mm 로 한다. MCU_WEEDER 가 아직 없으면 stow_mm.
// 상태 인터페이스: position, velocity, fault (FaultBits).
// GPIO orchard_link 상태: ok, fault_bits, keep_out, keep_out_count, mcu_state, mcu_cause, mcu_cause_detail, mcu_flags,
//                         mcu_arm_rejects, mcu_log_count, v_bus
// GPIO orchard_link 명령 (teleop_bridge): request, deadman, tool_hold, op_seq, op_age_ms, sbc_state
// GPIO orchard_weeder (1차, 선택): 명령 slide_target_mm, head_rpm. 상태 mode, slide_state, flags, slide_pos_mm, head_rpm
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "orchard_hw/link.hpp"
#include "rclcpp/rclcpp.hpp"

namespace orchard_hw
{

class OrchardSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(OrchardSystem)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  const OrchardLink * link() const {return link_.get();}
  MockMcu * mock_mcu() const {return mock_.get();}

private:
  void publish_states();
  LinkConfig cfg_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> wheel_names_;
  std::string slide_name_;          // 비어 있으면 슬라이드 상태 관절 없음
  double slide_stow_m_{0.45};
  double slide_prev_m_{0.45};
  std::vector<double> mock_initial_rad_;
  std::string sbc_bus_name_{"mock"};
  bool mock_operator_{false};
  long op_cycle_{0};
  std::shared_ptr<MockMcu> mock_;
  std::unique_ptr<OrchardLink> link_;
  std::vector<double> joint_cmd_;
  std::vector<double> wheel_cmd_;
  bool has_gpio_{false};
  bool has_weeder_gpio_{false};
  bool reported_error_{false};
  std::string mock_fault_joint_;
  long mock_fault_after_cycles_{-1};
  long active_cycles_{0};
};

}  // namespace orchard_hw
