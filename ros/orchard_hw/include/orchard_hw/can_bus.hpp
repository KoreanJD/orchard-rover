// CAN 버스 추상화: 실제 SocketCAN (MCU FDCAN3 에 붙은 SBC 쪽 인터페이스) 과 하드웨어 없는 모의 MCU 게이트웨이.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "orchard_hw/codec.hpp"

namespace orchard_hw
{

class CanBus
{
public:
  virtual ~CanBus() = default;
  virtual bool write(const CanFrame & f) = 0;   // false = 전송 실패 (버스 오프, 버퍼 가득)
  virtual bool read(CanFrame & f) = 0;          // 비차단. 받은 프레임이 없으면 false
  virtual void begin_cycle() {}                 // 주기 시작 (모의 MCU 가 응답을 만든다)
};

// Linux SocketCAN (can0, vcan0 …). 비차단 소켓.
class SocketCanBus : public CanBus
{
public:
  explicit SocketCanBus(const std::string & ifname);
  ~SocketCanBus() override;
  bool ok() const {return fd_ >= 0;}
  bool write(const CanFrame & f) override;
  bool read(CanFrame & f) override;

private:
  int fd_{-1};
};

// 모의 MCU 게이트웨이: orchard_sbc.dbc 의 MCU 쪽을 흉내 낸다. 안전 코어 (상태 머신, 정지 범주) 는 흉내 내지 않는다
// — 그것은 firmware/tests 호스트 시험이 맡는다. 흉내 내는 것:
//   SBC_OP_ARM_A+B (E2E 확인, A 다음 B 가 한 지령) → 관절이 관절 최고 속도로 목표까지 (MCU F5 = 사양 속도)
//   SBC_OP_DRIVE  → 데드맨과 op_age < 60 ms 일 때만 v, w 를 따라감 (1 차 지연 50 ms), 아니면 0 으로
//   MCU_JOINT_A/B, MCU_WHEEL_A/B, MCU_DRIVER 매 주기 (100 Hz), MCU_STATUS 2 주기마다, MCU_SNAPSHOT 10 주기마다,
//   시작 시 BOOT 기록, 관절 침묵 판정 때 FAULT 기록 (MCU_LOG_A/B)
//   1차 예초 장치 (add_weeder 했을 때만): SBC_OP_WEED → 데드맨과 op_age < 60 ms 일 때 슬라이드가 800 mm/s 로 목표까지,
//   헤드 rpm 은 지령 (0 = 4000) 을 그대로 보고. 범위 밖 (슬라이드 450..950, rpm > 5000) 지령은 통째로 버린다.
//   MCU_WEEDER 2 주기마다 (50 Hz). 촉수 비킴·홈 잡기·헤드 정지 시간은 흉내 내지 않는다 (firmware/tests 몫)
//   드라이버 침묵은 펌웨어와 같이 50 ms (5 주기) 뒤 MCU_DRIVER.joint_stale 로 알림 (ORC_TO_MKS_MS. J2 는 MKS 31H 가
//   아니라 CANopen TPDO1 이지만 같은 50 ms 판정, 같은 원인 코드 9)
// 고장 주입: 관절·휠 드라이버 침묵, 드라이버 고장 비트, FET 온도, MCU 상태, CRC 오류, MCU 멈춤, 전송 실패.
class MockMcu : public CanBus
{
public:
  MockMcu(double cycle_s = 0.01, double wheel_radius_m = 0.125, double track_m = 1.058)
  : dt_(cycle_s), r_(wheel_radius_m), track_(track_m) {}
  void add_joint(uint8_t index, double initial_rad, double max_vel_rad_s);
  void add_wheel(uint8_t index) {wheels_[index];}
  void add_weeder(double stow_mm = 450.0) {weeder_on_ = true; slide_mm_ = slide_target_mm_ = stow_mm; stow_mm_ = stow_mm;}
  bool write(const CanFrame & f) override;
  bool read(CanFrame & f) override;
  void begin_cycle() override;

  // 고장 주입 (시험·시연용)
  void set_joint_silent(uint8_t index, bool silent) {joints_[index].silent = silent;}
  void set_joint_fault(uint8_t index, bool fault) {joints_[index].fault = fault;}
  void set_wheel_silent(uint8_t index, bool silent) {wheels_[index].silent = silent;}
  void set_wheel_temp(uint8_t index, double temp_c) {wheels_[index].temp_fet = temp_c;}
  void set_state(McuState s, uint8_t cause = 0) {state_ = s; cause_ = cause;}
  void set_bad_crc(bool bad) {bad_crc_ = bad;}
  void set_frozen(bool frozen) {frozen_ = frozen;}       // MCU 송신 전부 멈춤
  void set_write_fail(bool fail) {write_fail_ = fail;}

  // 관찰 (시험용)
  int16_t joint_target_cdeg(uint8_t index) const {return joints_.at(index).target_cdeg;}
  double joint_pos_cdeg(uint8_t index) const {return joints_.at(index).pos_cdeg;}
  double wheel_vel(uint8_t index) const {return wheels_.at(index).vel;}
  const OpDrive & last_op() const {return op_;}
  uint64_t arm_commands() const {return arm_cmds_;}
  uint64_t sbc_crc_errors() const {return sbc_crc_errors_;}
  uint64_t heartbeats() const {return heartbeats_;}
  std::size_t frames_written() const {return written_;}
  const std::vector<CanFrame> & last_cycle_tx() const {return tx_cycle_;}
  double slide_pos_mm() const {return slide_mm_;}
  uint64_t weed_commands() const {return weed_cmds_;}
  uint64_t weed_rejects() const {return weed_rejects_;}

private:
  struct Joint
  {
    double pos_cdeg{0.0};
    int16_t target_cdeg{0};
    double max_cdeg_s{4500.0};
    bool silent{false};
    bool fault{false};
    int silent_cycles{0};
    bool logged{false};
  };
  struct Wheel
  {
    double vel{0.0};
    double temp_fet{30.0};
    bool silent{false};
    int silent_cycles{0};
  };
  void push(CanFrame f);
  void log_event(uint8_t kind, uint8_t cause, uint8_t detail);
  double dt_, r_, track_;
  uint64_t cycle_{0};
  bool write_fail_{false}, bad_crc_{false}, frozen_{false};
  std::size_t written_{0};
  std::map<uint8_t, Joint> joints_;
  std::map<uint8_t, Wheel> wheels_;
  std::array<int16_t, 6> arm_a_{};
  bool arm_half_a_{false};
  uint64_t arm_cmds_{0}, sbc_crc_errors_{0}, heartbeats_{0};
  OpDrive op_;
  uint64_t op_cycle_{0};
  bool op_seen_{false};
  bool weeder_on_{false};
  double stow_mm_{450.0}, slide_mm_{450.0}, slide_target_mm_{450.0};
  uint16_t head_cmd_rpm_{0};
  uint64_t weed_cycle_{0}, weed_cmds_{0}, weed_rejects_{0};
  bool weed_seen_{false};
  McuState state_{McuState::Ready};
  uint8_t cause_{0};
  uint8_t cnt_[8]{};
  uint16_t log_seq_{0};
  std::deque<CanFrame> rx_;
  std::vector<CanFrame> tx_cycle_;
};

}  // namespace orchard_hw
