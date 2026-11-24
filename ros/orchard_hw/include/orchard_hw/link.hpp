// SBC ↔ MCU 링크의 100 Hz 주기 교환 (ROS 의존 없음). ros2_control 플러그인 OrchardSystem 이 감싼다.
//
// SBC 는 관절·휠 드라이버와 직접 통신하지 않는다. MCU (STM32G474) 가 FDCAN3 으로 SBC 지령을 받아 안전 감독
// (정지 범주 C, 워치독, 관절 한계 SF-07) 을 거친 뒤 팔 버스 (FDCAN2) 와 차체 버스 (FDCAN1) 로 넘긴다.
// 프레임: hardware/can/orchard_sbc.dbc.
//   송신 매 주기 (100 Hz): SBC_OP_ARM_A, SBC_OP_ARM_B (관절 목표 0.01°)
//   송신 2 주기마다 (50 Hz): SBC_OP_DRIVE (조작자 요청·데드맨·op_age + 휠 지령에서 만든 v, w), SBC_HEARTBEAT
//   수신: MCU_JOINT_A/B, MCU_WHEEL_A/B, MCU_DRIVER (100 Hz), MCU_STATUS (50 Hz), MCU_SNAPSHOT, MCU_LOG_A/B
//   1차 (예초 장치, 2026-11-19): 송신 SBC_OP_WEED (50 Hz, 예초 지령이 있을 때), 수신 MCU_WEEDER (50 Hz).
//   1차에는 팔이 없다: 관절 설정이 비면 SBC_OP_ARM 을 보내지 않는다.
//
// 오류 전달 (G4 "드라이버 오류를 상위로 전달"): 아래 고장은 관절·휠별 또는 링크 fault 비트로 남고 (래치),
// 하나라도 있으면 ok() 가 false → OrchardSystem::read() 가 ERROR 를 돌려 controller_manager 가
// 하드웨어를 비활성화한다. 고장 비트는 state interface "<관절>/fault" 로 /dynamic_joint_states 에 나간다.
//   TIMEOUT      MCU_JOINT·MCU_WHEEL 이 timeout_cycles 주기 넘게 없음, 또는 MCU_DRIVER *_stale 비트 (MCU 가
//                드라이버 피드백 50 ms 없음을 판정), 또는 MCU_STATUS 가 status_timeout_cycles 넘게 없음 (링크)
//   CHECKSUM     같은 ID 의 MCU 프레임 E2E CRC 오류가 crc_error_limit 번 연속 (링크)
//   DRIVER       MCU_DRIVER joint_fault / wheel_fault 비트
//   OVER_TEMP    MCU_DRIVER temp_fet_max > max_fet_temp_c (hot_wheel 휠)
//   BUS_WRITE    전송 실패 (버스 오프, 송신 버퍼 가득) (링크)
//   MCU_FAULT    MCU 상태 FAULT (래치 고장, K1 열림) (링크)
// MCU 의 SAFE_STOP (복구 가능) 은 고장이 아니라 상태다. GPIO orchard_link/mcu_state 로 알린다.
//
// SF-17 영상 신선도 (2026-11-24, video_guard): 조작기가 화면에 띄운 가장 새 프레임의 나이 (SBC 송출 시각 기준,
// video_age_ms) 를 조작 패킷과 함께 보낸다. SBC 는 그 값에 op_seq 가 바뀐 뒤 지난 시간을 더해 쓴다 (조작 패킷이
// 끊기면 나이가 계속 늘어난다). video_warn_ms 초과 = 경고 (video_state 1), video_stop_ms 초과 = 정지 (2, 래치):
// SBC_OP_DRIVE 데드맨 놓음·v w 0·tool_hold 0, SBC_OP_WEED 헤드 0 → MCU 가 주행 정지·브레이크·헤드 제동 (SF-15 (a)).
// 풀림: 영상이 경고 기준 안으로 돌아오고 조작자가 데드맨을 한 번 놓아야 한다 (저절로 다시 움직이지 않음).
// video_age_ms 가 NaN (영상 감시 안 씀) 인데 video_guard 가 켜져 있으면 정지로 친다 (안전 쪽).
// 금지 구역 지령 (KF·KR) 은 고장이 아니라 지령 거부다: 마지막 허용 지령을 유지하고 keep_out_mask() 로 알린다.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "orchard_hw/can_bus.hpp"
#include "orchard_hw/codec.hpp"

namespace orchard_hw
{

enum FaultBits : uint32_t
{
  kFaultNone = 0,
  kFaultTimeout = 1,
  kFaultChecksum = 2,
  kFaultDriver = 4,
  kFaultOverTemp = 8,
  kFaultBusWrite = 16,
  kFaultMcu = 32,
};

std::string fault_bits_text(uint32_t bits);

struct JointConfig
{
  std::string name;
  uint8_t node{1};                // 관절 번호 1..6 (SBC_OP_ARM, MCU_JOINT 순서)
  double max_vel_rad_s{1.0};      // 모의 MCU 만 씀 (실제 속도 상한은 MCU ORC_JOINT_SPEED_RPM)
};

struct WheelConfig
{
  std::string name;
  uint8_t unit{11};               // VESC ID 11..16 = FL ML RL FR MR RR (MCU_WHEEL 순서). 11..13 왼쪽
};

struct LinkConfig
{
  std::vector<JointConfig> joints;   // 순서 J1..J6 (금지 구역 판정이 이 순서를 쓴다)
  std::vector<WheelConfig> wheels;
  double cycle_s{0.01};
  int timeout_cycles{5};             // 50 ms (MCU 의 드라이버 판정과 같은 값)
  int status_timeout_cycles{6};      // MCU_STATUS 50 Hz, 60 ms
  int crc_error_limit{3};
  double max_fet_temp_c{80.0};       // 잠정 (F5 미선정)
  bool keep_out_guard{true};
  int vel_window_cycles{5};          // 관절 속도 = 위치 차분 / 5 주기 (0.01° 분해능 → 0.2 °/s)
  double wheel_radius_m{0.125};
  double track_m{1.058};
  bool video_guard{false};           // SF-17 (hardware.toml 1차 true)
  double video_warn_ms{300.0};
  double video_stop_ms{500.0};
};

enum VideoState : uint8_t
{
  kVideoOk = 0,
  kVideoWarn = 1,
  kVideoStop = 2,
};

// 조작자 입력 (teleop_bridge → GPIO orchard_link 명령). 값이 NaN 이면 아직 아무도 쓰지 않은 것.
struct OperatorInput
{
  double request{NAN};
  double deadman{NAN};
  double tool_hold{NAN};
  double op_seq{NAN};       // 조작 패킷마다 바뀌는 번호
  double op_age_ms{NAN};    // op_seq 패킷이 SBC 에 도착한 뒤 지난 시간 (teleop_bridge 가 쓸 때)
  double sbc_state{NAN};
  double video_age_ms{NAN}; // SF-17: 조작기 화면 프레임 나이 (op_seq 패킷 기준)
  // 1차 예초 장치 (GPIO orchard_weeder 명령). NaN 이면 SBC_OP_WEED 를 보내지 않는다 (2차 구성)
  double weed_slide_mm{NAN};
  double weed_head_rpm{NAN};
};

struct JointState
{
  double pos{0.0};
  double vel{0.0};
  bool have{false};
  bool updated{false};
  int missed{0};
  uint32_t fault{0};
  double last_cmd{0.0};
  bool have_cmd{false};
  std::deque<double> hist;
};

struct WheelState
{
  double pos{0.0};
  double vel{0.0};
  bool have{false};
  bool updated{false};
  int missed{0};
  uint32_t fault{0};
};

class OrchardLink
{
public:
  OrchardLink(LinkConfig cfg, std::shared_ptr<CanBus> sbc_bus);

  void receive();
  // 지령 송신. op.* 가 NaN 이면 데드맨 놓음, op_age 255 (MCU 는 움직이지 않는다)
  bool send(const std::vector<double> & joint_cmd_rad, const std::vector<double> & wheel_cmd_rad_s,
            const OperatorInput & op = OperatorInput{});
  bool request_log(uint8_t ring, uint16_t from_seq, uint8_t count);
  void clear_faults();

  bool ok() const {return fault_bits() == 0;}
  uint32_t fault_bits() const;
  std::string fault_text() const;
  bool all_feedback() const;
  bool have_status() const {return have_status_;}
  uint32_t keep_out_mask() const {return keep_out_mask_;}
  uint64_t keep_out_rejections() const {return keep_out_rejections_;}
  const McuStatus & mcu_status() const {return status_;}
  const McuSnapshot & mcu_snapshot() const {return snapshot_;}
  const McuDriver & mcu_driver() const {return driver_;}
  const McuWeeder & mcu_weeder() const {return weeder_;}
  bool have_weeder() const {return have_weeder_;}
  uint8_t last_op_age_ms() const {return last_op_age_;}
  uint8_t video_state() const {return video_state_;}
  double video_age_ms() const {return video_age_;}
  uint64_t video_stops() const {return video_stops_;}
  // MCU 기록: 새 항목을 꺼낸다 (A+B 가 모두 온 것만)
  std::vector<McuLogEntry> take_log();
  uint64_t log_count() const {return log_total_;}

  const LinkConfig & config() const {return cfg_;}
  const std::vector<JointState> & joints() const {return joints_;}
  const std::vector<WheelState> & wheels() const {return wheels_;}

private:
  bool write(const CanFrame & f);
  bool fresh(const CanFrame & f);   // E2E: CRC + 카운터 변화
  LinkConfig cfg_;
  std::shared_ptr<CanBus> bus_;
  std::vector<JointState> joints_;
  std::vector<WheelState> wheels_;
  std::array<int16_t, 6> mcu_joint_cdeg_{};
  std::array<bool, 6> mcu_joint_seen_{};
  uint64_t cycle_{0};
  uint32_t link_fault_{0};
  uint32_t keep_out_mask_{0};
  uint64_t keep_out_rejections_{0};
  // E2E 상태, ID 0x030..0x03F
  std::array<int, 16> crc_run_{};
  std::array<int, 16> last_counter_{};
  McuStatus status_;
  McuSnapshot snapshot_;
  McuDriver driver_;
  McuWeeder weeder_;
  bool have_weeder_{false};
  bool have_status_{false};
  int status_missed_{0};
  McuLogEntry log_partial_;
  bool log_have_a_{false};
  std::deque<McuLogEntry> log_;
  uint64_t log_total_{0};
  // 송신 카운터, 조작자 패킷 나이
  uint8_t cnt_hb_{0}, cnt_op_{0}, cnt_a_{0}, cnt_b_{0}, cnt_weed_{0};
  double op_seq_{NAN};
  uint64_t op_seq_cycle_{0};
  double op_age_at_seq_{0.0};
  uint8_t last_op_age_{255};
  // SF-17
  double video_at_seq_{NAN};
  double video_age_{NAN};
  uint8_t video_state_{kVideoOk};
  bool video_latched_{false};
  bool video_seen_release_{false};
  uint64_t video_stops_{0};
};

}  // namespace orchard_hw
