// SBC ↔ MCU 링크 프레임 인코딩·디코딩과 단위 변환 (WBS G4). ROS 의존 없음.
//
// SBC 는 MCU 하고만 통신한다. 프레임 정의의 원본은 hardware/can/orchard_sbc.dbc (MCU FDCAN3, 1 Mbit/s) 이고,
// 관절·휠 드라이버 프레임 (MKS, VESC) 은 MCU 게이트웨이 firmware/core/src/orc_gateway.c 가 만든다.
// test/data/golden_frames.csv 를 Python(cantools + DBC)이 만들고, test_codec.cpp 와 tests/test_ros_golden.py 가
// 양쪽에서 같은 바이트인지 확인한다.
//
// E2E: 0번 바이트 롤링 카운터, 마지막 바이트 CRC-8/SAE-J1850 (다항식 0x1D, 초깃값 0xFF, 출력 XOR 0xFF),
// CRC 는 [ID 하위, ID 상위, data 0..dlc-2] 위. MCU_SNAPSHOT 은 CRC 만, MCU_LOG_*·SBC_LOG_REQ 는 보호 없음.
//
// 부호 규약 (docs/software-architecture.md 6절):
//   관절: 링크의 각도 = ROS 관절각 (+ = URDF 축 둘레 오른손 회전, J2·J3·J5 + = 들어 올림), 0.01°.
//         모터 부호·감속비·영점은 MCU (orc_config.h) 에만 있다.
//   휠:   링크의 휠 속도 = ROS 휠 속도 (+ = 차체 전진, 좌우 같음), 0.001 rad/s. 오른쪽 모터 거울 부호는 MCU 가 붙인다.
//         지령은 SBC_OP_DRIVE 의 v (m/s), w (rad/s): 왼쪽·오른쪽 휠 평균 속도에서 만든다 (스키드 조향).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace orchard_hw
{

struct CanFrame
{
  uint32_t id{0};
  bool extended{false};
  uint8_t dlc{0};
  std::array<uint8_t, 8> data{};
};

// ---- ID (orchard_sbc.dbc) ----
constexpr uint32_t kIdSbcHeartbeat = 0x020;
constexpr uint32_t kIdOpDrive = 0x021;
constexpr uint32_t kIdOpArmA = 0x022;
constexpr uint32_t kIdOpArmB = 0x023;
constexpr uint32_t kIdOpWeed = 0x024;      // 1차 예초 장치 지령 (2026-11-19)
constexpr uint32_t kIdMcuStatus = 0x030;
constexpr uint32_t kIdMcuSnapshot = 0x031;
constexpr uint32_t kIdMcuJointA = 0x032;
constexpr uint32_t kIdMcuJointB = 0x033;
constexpr uint32_t kIdMcuWheelA = 0x034;
constexpr uint32_t kIdMcuWheelB = 0x035;
constexpr uint32_t kIdMcuDriver = 0x036;
constexpr uint32_t kIdMcuWeeder = 0x037;   // 1차 예초 장치 상태
constexpr uint32_t kIdMcuLogA = 0x038;
constexpr uint32_t kIdMcuLogB = 0x039;
constexpr uint32_t kIdLogReq = 0x03F;

// MCU 상태 (firmware/core/include/orc_safety.h orc_state_t)
enum class McuState : uint8_t
{
  Inoperable = 0, Ready = 1, Drive = 2, Arm = 3, Tool = 4, SafeStopCat0 = 5, SafeStopCat1 = 6, Fault = 7,
  Weed = 8   // 1차 빌드만 (주행 0.25 m/s 이하 + 측면 예초 장치)
};
// 조작자 요청 (SBC_OP_DRIVE.request, 0 → n 변화에만 반응)
enum class Request : uint8_t
{
  None = 0, Enable = 1, Disable = 2, Drive = 3, Arm = 4, Tool = 5, Idle = 6, Resume = 7, Reset = 8, Stop = 9,
  Weed = 10  // 1차 빌드만. 1차 MCU 는 Arm·Tool 을, 2차 MCU 는 Weed 를 거부한다
};

uint8_t e2e_crc(uint32_t id, const uint8_t * data, uint8_t dlc);   // data[0..dlc-2] 위
void e2e_seal(CanFrame & f);
bool e2e_crc_ok(const CanFrame & f);

// ---- SBC → MCU ----
struct OpDrive
{
  uint8_t request{0};
  bool deadman{false};
  bool tool_hold{false};
  double v{0.0};          // m/s
  double w{0.0};          // rad/s
  uint8_t op_age_ms{255};  // 조작 패킷이 SBC 에 도착한 뒤 지난 시간 (MCU: ≥ 60 ms 면 무시)
};
CanFrame encode_sbc_heartbeat(uint8_t counter, uint8_t sbc_state, uint8_t sbc_flags);
CanFrame encode_op_drive(uint8_t counter, const OpDrive & op);
// half 0 = J1..J3 (SBC_OP_ARM_A), 1 = J4..J6 (SBC_OP_ARM_B). 각도 0.01°
CanFrame encode_op_arm(uint8_t half, uint8_t counter, const std::array<int16_t, 3> & target_cdeg);
CanFrame encode_log_req(uint8_t ring, uint16_t from_seq, uint8_t count);
std::optional<OpDrive> decode_op_drive(const CanFrame & f);                          // 모의 MCU 용
std::optional<std::array<int16_t, 3>> decode_op_arm(const CanFrame & f, uint8_t half);  // 모의 MCU 용

// 1차 예초 장치 지령 (SBC_OP_WEED, 50 Hz). 슬라이드 목표 = 차체 옆면에서 헤드 중심 450..950 mm
// (열 선 900, 바깥 띠 550), 헤드 rpm 0 = MCU 기본값 4000, 최대 5000. 범위 밖이면 MCU 가 지령 전체를 거부한다.
struct OpWeed
{
  uint16_t slide_target_mm{450};
  uint16_t head_rpm{0};
};
CanFrame encode_op_weed(uint8_t counter, const OpWeed & w);
std::optional<OpWeed> decode_op_weed(const CanFrame & f);   // 모의 MCU 용

// ---- MCU → SBC ----
struct McuStatus
{
  uint8_t counter{0};
  uint8_t state{0};
  uint8_t cause{0};
  uint8_t cause_detail{0};
  uint8_t flags{0};        // bit0 op_link_ok, 1 comm_ok, 2 estop_chain_ok, 3 tilt_warn, 4 deploy_forbidden,
                           // 5 main_power_on, 6 stop_complete, 7 log_overflow
  uint8_t lamp{0};
  uint8_t flags2{0};       // bit0 arm_rail_ok (24V_A 감지), 1 arm_dcdc_en (MCU 쪽 팔 DC-DC 켬). 바이트 5 위 4비트
  double tilt_deg{0.0};
};
struct McuSnapshot
{
  double v_bus{0.0};
  double i_bus{0.0};
  int8_t temp_max{0};
  double v_after_k1{0.0};
};
struct McuDriver
{
  uint8_t counter{0};
  uint8_t joint_stale{0};
  uint8_t wheel_stale{0};
  uint8_t hot_wheel{0};    // 1 + 가장 뜨거운 VESC 번호, 0 = 없음
  uint8_t joint_fault{0};
  uint8_t wheel_fault{0};
  int8_t temp_fet_max{0};  // °C
  uint8_t arm_rejects{0};  // MCU 가 거부한 팔 지령 누적 (SF-07, 8 bit 순환)
};
struct McuLogEntry
{
  uint16_t seq{0};
  uint32_t t_ms{0};
  uint8_t state{0};
  uint8_t cause{0};
  uint8_t kind{0};         // 0 BOOT 1 TRANSITION 2 FAULT 3 REJECT 4 WATCHDOG 5 SNAPSHOT
  uint8_t boot{0};
  uint8_t detail{0};
  int8_t temp{0};
  double v_bus{0.0};
  double i_bus{0.0};
};

std::optional<McuStatus> decode_mcu_status(const CanFrame & f);                          // E2E CRC 확인 포함
std::optional<McuSnapshot> decode_mcu_snapshot(const CanFrame & f);
std::optional<std::array<int16_t, 3>> decode_mcu_joint(const CanFrame & f, uint8_t half);  // 0.01°
std::optional<std::array<int16_t, 3>> decode_mcu_wheel(const CanFrame & f, uint8_t half);  // 0.001 rad/s
std::optional<McuDriver> decode_mcu_driver(const CanFrame & f);
// 1차 예초 장치 상태 (MCU_WEEDER, 50 Hz)
struct McuWeeder
{
  uint8_t counter{0};
  uint8_t mode{0};          // 0 OFF 1 PATROL 2 WEED
  uint8_t slide_state{0};   // 0 OFF 1 HOMING 2 PARK 3 TRACK 4 DODGE
  uint8_t flags{0};         // bit0 homed 1 home_sw 2 feeler 3 swing 4 head_run 5 head_turning 6 slide_stale 7 head_stale
  int16_t slide_pos_mm{0};
  int16_t head_rpm{0};
};
std::optional<McuWeeder> decode_mcu_weeder(const CanFrame & f);
CanFrame encode_mcu_weeder(const McuWeeder & w);
bool decode_mcu_log_a(const CanFrame & f, McuLogEntry & e);   // seq, t_ms, state, cause
bool decode_mcu_log_b(const CanFrame & f, McuLogEntry & e);   // seq, kind, boot, detail, temp, v_bus, i_bus

// 모의 MCU·시험용 인코더 (펌웨어 orc_codec.c 와 같은 배치)
CanFrame encode_mcu_status(const McuStatus & s);
CanFrame encode_mcu_snapshot(const McuSnapshot & s);
CanFrame encode_mcu_joint(uint8_t half, uint8_t counter, const std::array<int16_t, 3> & pos_cdeg);
CanFrame encode_mcu_wheel(uint8_t half, uint8_t counter, const std::array<int16_t, 3> & vel_mradps);
CanFrame encode_mcu_driver(const McuDriver & d);
void encode_mcu_log(const McuLogEntry & e, CanFrame & a, CanFrame & b);

// ---- 단위 ----
int16_t rad_to_cdeg(double rad);         // 반올림, int16 범위로 자름
double cdeg_to_rad(int32_t cdeg);
int16_t rad_s_to_mrad_s(double rad_s);
double mrad_s_to_rad_s(int32_t v);

// 스키드 조향: 왼쪽·오른쪽 휠 속도 (rad/s, + 전진) → 차체 v (m/s), w (rad/s, + 왼쪽으로 돎)
struct Twist
{
  double v{0.0};
  double w{0.0};
};
Twist wheels_to_twist(double left_rad_s, double right_rad_s, double radius_m, double track_m);
// MCU 와 같은 역변환 (모의 MCU): 왼쪽 = (v − w·track/2)/r, 오른쪽 = (v + w·track/2)/r
void twist_to_wheels(const Twist & t, double radius_m, double track_m, double & left_rad_s, double & right_rad_s);

}  // namespace orchard_hw
