// OrchardLink + 모의 MCU 게이트웨이: 부호 일치, 지령 추종, 오류 전달, 금지 구역 거부, E2E, 기록, 주기 계산 시간.
// 모터 부호·감속비 (관절 + → 모터 −, 오른쪽 휠 거울) 는 MCU 쪽이라 firmware/tests test_gateway_* 가 확인한다.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "orchard_hw/keep_out.hpp"
#include "orchard_hw/link.hpp"

using namespace orchard_hw;

namespace
{
constexpr double kDeg = M_PI / 180.0;
const double kT3[6] = {180, 60, -120, 0, 60, 0};   // 운반 자세 (deg)

OperatorInput pressed(int k)
{
  OperatorInput op;
  op.deadman = 1.0;
  op.op_seq = k / 2;     // 50 Hz 조작 패킷
  op.op_age_ms = 5.0;
  op.request = 0.0;
  return op;
}

struct Rig
{
  std::shared_ptr<MockMcu> mcu = std::make_shared<MockMcu>(0.01, 0.125, 1.058);
  std::unique_ptr<OrchardLink> link;
  int k{0};

  explicit Rig(bool guard = true, bool video = false)
  {
    LinkConfig cfg;
    cfg.keep_out_guard = guard;
    cfg.video_guard = video;
    for (int i = 0; i < 6; ++i) {
      JointConfig c;
      c.name = "J" + std::to_string(i + 1);
      c.node = static_cast<uint8_t>(i + 1);
      c.max_vel_rad_s = 45 * kDeg;
      cfg.joints.push_back(c);
      mcu->add_joint(static_cast<uint8_t>(i), kT3[i] * kDeg, c.max_vel_rad_s);
    }
    const char * names[6] = {"FL", "ML", "RL", "FR", "MR", "RR"};
    for (int i = 0; i < 6; ++i) {
      WheelConfig w;
      w.name = std::string("wheel_") + names[i];
      w.unit = static_cast<uint8_t>(11 + i);
      cfg.wheels.push_back(w);
      mcu->add_wheel(static_cast<uint8_t>(i));
    }
    link = std::make_unique<OrchardLink>(cfg, mcu);
    for (int i = 0; i < 3; ++i) {
      link->receive();
    }
  }

  void cycle(const std::vector<double> & q, const std::vector<double> & w, int n = 1, bool deadman = true)
  {
    for (int i = 0; i < n; ++i, ++k) {
      link->receive();
      link->send(q, w, deadman ? pressed(k) : OperatorInput{});
    }
  }

  std::vector<double> pos() const
  {
    std::vector<double> p;
    for (const auto & j : link->joints()) {
      p.push_back(j.pos);
    }
    return p;
  }
};
}  // namespace

TEST(Link, InitialFeedbackFromMcu)
{
  Rig r;
  ASSERT_TRUE(r.link->all_feedback());
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(r.link->joints()[i].pos, kT3[i] * kDeg, 0.005 * kDeg) << i;   // 0.01° 분해능
  }
  EXPECT_EQ(r.link->mcu_status().state, static_cast<uint8_t>(McuState::Ready));
  EXPECT_TRUE(r.link->ok());
}

TEST(Link, JointTargetsGoToMcuInRosSign)
{
  Rig r;
  auto q = r.pos();
  q[2] += 10 * kDeg;   // J3 +10° (들어 올림)
  q[1] -= 5 * kDeg;
  r.cycle(q, std::vector<double>(6, 0.0), 1);   // 첫 지령은 그대로 (활성화 직후)
  r.cycle(q, std::vector<double>(6, 0.0), 1);
  // SBC_OP_ARM_A+B: 링크의 각도 = ROS 각도 (0.01°). 모터 부호는 MCU 몫
  EXPECT_EQ(r.mcu->joint_target_cdeg(2), static_cast<int16_t>(std::lround((kT3[2] + 10) * 100)));
  EXPECT_EQ(r.mcu->joint_target_cdeg(1), static_cast<int16_t>(std::lround((kT3[1] - 5) * 100)));
  EXPECT_EQ(r.mcu->arm_commands(), 2u);
  r.cycle(q, std::vector<double>(6, 0.0), 200);
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(r.link->joints()[i].pos, q[i], 2e-4) << i;   // 되읽은 관절각 = 지령 (부호 일치)
  }
  EXPECT_TRUE(r.link->ok());
}

TEST(Link, JointVelocityFromPositionWindow)
{
  Rig r;
  auto q = r.pos();
  q[0] -= 30 * kDeg;
  r.cycle(q, std::vector<double>(6, 0.0), 30);                // 45 °/s 로 움직이는 중
  EXPECT_NEAR(r.link->joints()[0].vel, -45 * kDeg, 0.5 * kDeg);
  r.cycle(q, std::vector<double>(6, 0.0), 100);
  EXPECT_NEAR(r.link->joints()[0].vel, 0.0, 1e-9);
}

TEST(Link, WheelCommandAsTwistAndFeedbackSign)
{
  Rig r;
  r.cycle(r.pos(), std::vector<double>(6, 5.0), 100);   // 전진 5 rad/s
  EXPECT_NEAR(r.mcu->last_op().v, 0.625, 1e-9);        // 5 × 0.125
  EXPECT_NEAR(r.mcu->last_op().w, 0.0, 1e-9);
  EXPECT_TRUE(r.mcu->last_op().deadman);
  EXPECT_LE(r.mcu->last_op().op_age_ms, 15);
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(r.link->wheels()[i].vel, 5.0, 0.01) << i;   // ROS 쪽은 좌우 모두 + (전진)
    EXPECT_GT(r.link->wheels()[i].pos, 0.0);
  }
  // 제자리 회전: 왼쪽 −, 오른쪽 + → w > 0
  r.cycle(r.pos(), {-1.27, -1.27, -1.27, 1.27, 1.27, 1.27}, 100);
  EXPECT_NEAR(r.mcu->last_op().w, 2 * 1.27 * 0.125 / 1.058, 0.001);
  EXPECT_LT(r.link->wheels()[1].vel, -1.2);
  EXPECT_GT(r.link->wheels()[4].vel, 1.2);
}

TEST(Link, NoOperatorMeansNoDriving)
{
  Rig r;
  r.cycle(r.pos(), std::vector<double>(6, 5.0), 100, false);   // 조작자 GPIO 를 아무도 안 씀
  EXPECT_FALSE(r.mcu->last_op().deadman);
  EXPECT_EQ(r.mcu->last_op().op_age_ms, 255);                   // MCU 는 오래된 패킷으로 보고 무시
  EXPECT_NEAR(r.link->wheels()[0].vel, 0.0, 1e-3);
  // 조작 패킷이 멈추면 나이가 커져 60 ms 넘으면 MCU 가 무시한다
  OperatorInput op = pressed(0);
  for (int i = 0; i < 10; ++i) {
    r.link->receive();
    r.link->send(r.pos(), std::vector<double>(6, 5.0), op);
  }
  EXPECT_GE(r.link->last_op_age_ms(), 85);
}

TEST(Link, VideoFreshnessWarnsStopsAndNeedsDeadmanRepress)
{
  Rig r(true, true);   // SF-17
  const std::vector<double> fwd(6, 5.0);
  auto drive = [&](double video_ms, int n, bool deadman = true, bool new_packets = true) {
      for (int i = 0; i < n; ++i, ++r.k) {
        r.link->receive();
        OperatorInput op = pressed(new_packets ? r.k : 0);
        op.deadman = deadman ? 1.0 : 0.0;
        op.video_age_ms = video_ms;
        r.link->send(r.pos(), fwd, op);
      }
    };
  drive(40.0, 20);
  EXPECT_EQ(r.link->video_state(), kVideoOk);
  EXPECT_TRUE(r.mcu->last_op().deadman);
  EXPECT_NEAR(r.mcu->last_op().v, 0.625, 1e-9);
  drive(350.0, 10);                                   // 0.3 s 넘음: 경고만, 계속 주행
  EXPECT_EQ(r.link->video_state(), kVideoWarn);
  EXPECT_TRUE(r.mcu->last_op().deadman);
  drive(520.0, 4);                                    // 0.5 s 넘음: 정지 지령
  EXPECT_EQ(r.link->video_state(), kVideoStop);
  EXPECT_FALSE(r.mcu->last_op().deadman);
  EXPECT_NEAR(r.mcu->last_op().v, 0.0, 1e-12);
  EXPECT_EQ(r.link->video_stops(), 1u);
  drive(40.0, 10);                                    // 영상 회복, 데드맨 계속 누름: 풀리지 않음
  EXPECT_EQ(r.link->video_state(), kVideoStop);
  EXPECT_FALSE(r.mcu->last_op().deadman);
  drive(40.0, 4, false);                              // 데드맨 놓음
  EXPECT_EQ(r.link->video_state(), kVideoStop);
  drive(40.0, 4);                                     // 다시 누름: 풀림
  EXPECT_EQ(r.link->video_state(), kVideoOk);
  EXPECT_TRUE(r.mcu->last_op().deadman);
  // 조작 패킷이 멈추면 (op_seq 그대로) 영상 나이도 늘어 0.5 s 뒤 정지
  drive(40.0, 2);
  const int k0 = r.k;
  for (int i = 0; i < 60; ++i) {
    r.link->receive();
    OperatorInput op = pressed(k0);
    op.video_age_ms = 40.0;
    r.link->send(r.pos(), fwd, op);
    if (r.link->video_state() == kVideoStop) {
      EXPECT_GE(i, 44);
      EXPECT_LE(i, 48);
      break;
    }
  }
  EXPECT_EQ(r.link->video_state(), kVideoStop);
  EXPECT_EQ(r.link->video_stops(), 2u);
}

TEST(Link, VideoGuardWithoutVideoAgeStops)
{
  Rig r(true, true);
  r.cycle(r.pos(), std::vector<double>(6, 5.0), 10);  // 조작기가 video_age_ms 를 안 보냄 → 안전 쪽 정지
  EXPECT_EQ(r.link->video_state(), kVideoStop);
  EXPECT_FALSE(r.mcu->last_op().deadman);
  Rig off;                                            // video_guard 꺼짐 (기본): 영향 없음
  off.cycle(off.pos(), std::vector<double>(6, 5.0), 10);
  EXPECT_EQ(off.link->video_state(), kVideoOk);
  EXPECT_TRUE(off.mcu->last_op().deadman);
}

TEST(Link, StaleDriverReportedByMcuPropagatesAsTimeout)
{
  Rig r;
  const auto q = r.pos();
  r.cycle(q, std::vector<double>(6, 0.0), 5);
  r.mcu->set_joint_silent(3, true);
  r.cycle(q, std::vector<double>(6, 0.0), 4);
  EXPECT_TRUE(r.link->ok()) << "MCU 판정 50 ms 전에는 정상";
  r.cycle(q, std::vector<double>(6, 0.0), 2);
  EXPECT_FALSE(r.link->ok());
  EXPECT_EQ(r.link->joints()[3].fault, kFaultTimeout);
  EXPECT_NE(r.link->fault_text().find("J4:TIMEOUT"), std::string::npos);
  auto log = r.link->take_log();
  ASSERT_FALSE(log.empty());
  EXPECT_EQ(log.back().kind, 2);     // FAULT
  EXPECT_EQ(log.back().cause, 9);    // MKS_TIMEOUT
  EXPECT_EQ(log.back().detail, 3);
  r.mcu->set_joint_silent(3, false);
  r.cycle(q, std::vector<double>(6, 0.0), 3);
  EXPECT_FALSE(r.link->ok()) << "고장은 래치된다";
  r.link->clear_faults();
  r.cycle(q, std::vector<double>(6, 0.0), 1);
  EXPECT_TRUE(r.link->ok());
}

TEST(Link, StaleJ2CanopenDriverSameAsMks)
{
  // J2 (DMA882-CAN) 는 MCU 쪽에서 CANopen TPDO1 로 감시하지만 SBC 가 보는 판정은 다른 관절과 같다: 50 ms, 원인 9
  Rig r;
  const auto q = r.pos();
  r.cycle(q, std::vector<double>(6, 0.0), 5);
  r.mcu->set_joint_silent(1, true);
  r.cycle(q, std::vector<double>(6, 0.0), 6);
  EXPECT_FALSE(r.link->ok());
  EXPECT_EQ(r.link->joints()[1].fault, kFaultTimeout);
  EXPECT_NE(r.link->fault_text().find("J2:TIMEOUT"), std::string::npos);
  auto log = r.link->take_log();
  ASSERT_FALSE(log.empty());
  EXPECT_EQ(log.back().cause, 9);
  EXPECT_EQ(log.back().detail, 1);
}

TEST(Link, WheelStaleDriverFaultAndOverTemp)
{
  Rig r;
  const auto q = r.pos();
  r.mcu->set_wheel_temp(3, 95.0);
  r.cycle(q, std::vector<double>(6, 0.0), 2);
  EXPECT_EQ(r.link->wheels()[3].fault, kFaultOverTemp);
  r.link->clear_faults();
  r.mcu->set_wheel_temp(3, 40.0);
  r.mcu->set_wheel_silent(1, true);
  r.cycle(q, std::vector<double>(6, 0.0), 6);
  EXPECT_EQ(r.link->wheels()[1].fault, kFaultTimeout);
  r.link->clear_faults();
  r.mcu->set_wheel_silent(1, false);
  r.mcu->set_joint_fault(1, true);
  r.cycle(q, std::vector<double>(6, 0.0), 1);
  EXPECT_EQ(r.link->joints()[1].fault, kFaultDriver);
}

TEST(Link, McuFaultStateAndLinkTimeout)
{
  Rig r;
  const auto q = r.pos();
  r.mcu->set_state(McuState::SafeStopCat1, 4);
  r.cycle(q, std::vector<double>(6, 0.0), 3);
  EXPECT_TRUE(r.link->ok()) << "SAFE_STOP 은 상태지 고장이 아니다";
  EXPECT_EQ(r.link->mcu_status().cause, 4);
  r.mcu->set_state(McuState::Fault, 14);
  r.cycle(q, std::vector<double>(6, 0.0), 3);
  EXPECT_EQ(r.link->fault_bits(), static_cast<uint32_t>(kFaultMcu));
  r.mcu->set_state(McuState::Ready);
  r.link->clear_faults();
  r.mcu->set_frozen(true);   // MCU 송신이 모두 멈춤
  r.cycle(q, std::vector<double>(6, 0.0), 6);
  EXPECT_TRUE(r.link->fault_bits() & kFaultTimeout);
  EXPECT_NE(r.link->fault_text().find("J1:TIMEOUT"), std::string::npos);
}

TEST(Link, E2eCrcErrorsAndBusWrite)
{
  Rig r;
  const auto q = r.pos();
  r.mcu->set_bad_crc(true);
  r.cycle(q, std::vector<double>(6, 0.0), 2);
  EXPECT_TRUE(r.link->ok());
  r.cycle(q, std::vector<double>(6, 0.0), 1);
  EXPECT_TRUE(r.link->fault_bits() & kFaultChecksum);
  r.mcu->set_bad_crc(false);
  r.link->clear_faults();
  r.mcu->set_write_fail(true);
  r.link->receive();
  EXPECT_FALSE(r.link->send(r.pos(), std::vector<double>(6, 0.0)));
  EXPECT_EQ(r.link->fault_bits() & kFaultBusWrite, kFaultBusWrite);
  EXPECT_EQ(r.mcu->sbc_crc_errors(), 0u) << "SBC 가 보낸 프레임은 모두 E2E 통과";
}

TEST(Link, FrameRatesMatchDbc)
{
  Rig r;
  const std::size_t before = r.mcu->frames_written();
  const uint64_t hb = r.mcu->heartbeats();
  r.cycle(r.pos(), std::vector<double>(6, 0.0), 100);
  // 1 s: SBC_OP_ARM_A/B 100 Hz ×2 + SBC_OP_DRIVE 50 Hz + SBC_HEARTBEAT 50 Hz = 300 프레임
  EXPECT_EQ(r.mcu->frames_written() - before, 300u);
  EXPECT_EQ(r.mcu->heartbeats() - hb, 50u);
  EXPECT_TRUE(r.link->request_log(0, 0, 8));
}

TEST(Link, LargeCommandStepIsRateLimitedInSync)
{
  Rig r;
  auto q = r.pos();
  r.cycle(q, std::vector<double>(6, 0.0), 1);
  auto far = q;
  far[0] -= 90 * kDeg;   // J1 큰 변화
  far[1] -= 9 * kDeg;    // J2 는 같은 시간에 1/10 만
  r.cycle(far, std::vector<double>(6, 0.0), 1);
  // 한 주기 변화 = max_vel (45 °/s) × 10 ms = 0.45°, J2 는 같은 비율 0.045° (반올림 0.04~0.05°)
  EXPECT_EQ(r.mcu->joint_target_cdeg(0), static_cast<int16_t>(std::lround(kT3[0] * 100)) - 45);
  EXPECT_NEAR(r.mcu->joint_target_cdeg(1), kT3[1] * 100 - 4.5, 0.51);
  r.cycle(far, std::vector<double>(6, 0.0), 300);
  EXPECT_NEAR(r.link->joints()[0].pos, far[0], 1e-4);
  EXPECT_NEAR(r.link->joints()[1].pos, far[1], 1e-4);
}

TEST(Link, KeepOutCommandRejectedAndHeld)
{
  Rig r;
  std::vector<double> q = {0, 0, -60 * kDeg, 0, 0, 0};
  r.cycle(q, std::vector<double>(6, 0.0), 500);
  EXPECT_EQ(r.link->keep_out_mask(), 0u);
  EXPECT_EQ(r.mcu->joint_target_cdeg(2), -6000);
  // 전완 앙각 −100° (KF) 지령: 속도 제한으로 다가가다 경계 (J2+J3 = −90°) 앞에서 거부·유지
  std::vector<double> bad = {0, 0, -100 * kDeg, 0, 0, 0};
  r.cycle(bad, std::vector<double>(6, 0.0), 200);
  EXPECT_EQ(r.link->keep_out_mask(), static_cast<uint32_t>(kKeepOutKF));
  EXPECT_GT(r.link->keep_out_rejections(), 50u);
  EXPECT_GT(r.link->joints()[2].last_cmd, -90 * kDeg) << "마지막 허용 지령 유지";
  EXPECT_GT(r.mcu->joint_target_cdeg(2), -9000) << "MCU 에는 거부된 지령이 가지 않는다";
  EXPECT_GT(r.link->joints()[2].pos, -90 * kDeg);
  EXPECT_TRUE(r.link->ok()) << "지령 거부는 드라이버 고장이 아니다";
  Rig off(false);
  off.cycle(q, std::vector<double>(6, 0.0), 500);
  off.cycle(bad, std::vector<double>(6, 0.0), 200);
  EXPECT_EQ(off.link->keep_out_mask(), 0u);
  EXPECT_EQ(off.mcu->joint_target_cdeg(2), -10000);
}

TEST(Link, CycleComputeTimeFitsIn100Hz)
{
  Rig r;
  auto q = r.pos();
  const int n = 20000;
  const auto t0 = std::chrono::steady_clock::now();
  for (int k = 0; k < n; ++k) {
    q[0] = (kT3[0] - 0.001 * (k % 1000)) * kDeg;
    r.link->receive();
    r.link->send(q, std::vector<double>(6, 1.0), pressed(k));
  }
  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / n;
  RecordProperty("cycle_us", std::to_string(us));
  std::printf("[ cycle ] receive+send (MCU link, mock MCU) %.2f us / 10000 us budget\n", us);
  EXPECT_LT(us, 1000.0);
}

// 1차 예초 장치: SBC_OP_WEED → 모의 MCU 슬라이드 추종 → MCU_WEEDER.slide_pos_mm (OrchardSystem 이 weeder_slide 관절 상태로)
TEST(Link, WeederSlideFollowsCommandAndReports)
{
  Rig r;
  r.mcu->add_weeder(450.0);
  const std::vector<double> hold(6, NAN), stop(6, 0.0);
  r.cycle(hold, stop, 4);
  ASSERT_TRUE(r.link->have_weeder());
  EXPECT_EQ(r.link->mcu_weeder().slide_pos_mm, 450);
  EXPECT_EQ(r.link->mcu_weeder().slide_state, 2);           // PARK
  EXPECT_EQ(r.link->mcu_weeder().head_rpm, 0);

  auto weed = [&](double mm, double rpm, int n, bool deadman = true) {
      for (int i = 0; i < n; ++i, ++r.k) {
        r.link->receive();
        OperatorInput op = deadman ? pressed(r.k) : OperatorInput{};
        op.weed_slide_mm = mm;
        op.weed_head_rpm = rpm;
        r.link->send(hold, stop, op);
      }
    };
  weed(900.0, 0.0, 70);                                     // 450 mm / 800 mm/s = 0.56 s
  r.link->receive();
  EXPECT_NEAR(r.link->mcu_weeder().slide_pos_mm, 900, 1);
  EXPECT_EQ(r.link->mcu_weeder().mode, 2);                  // WEED
  EXPECT_EQ(r.link->mcu_weeder().head_rpm, 4000);           // 0 = MCU 기본값
  EXPECT_EQ(r.mcu->weed_rejects(), 0u);

  weed(1000.0, 0.0, 10);                                    // 범위 밖: 지령 전체 거부, 자리 유지
  EXPECT_GT(r.mcu->weed_rejects(), 0u);
  EXPECT_NEAR(r.mcu->slide_pos_mm(), 900.0, 1.0);

  weed(450.0, 0.0, 20, false);                              // 데드맨 놓음: 슬라이드 멈춤, 헤드 0
  r.link->receive();
  EXPECT_NEAR(r.link->mcu_weeder().slide_pos_mm, 900, 1);
  EXPECT_EQ(r.link->mcu_weeder().head_rpm, 0);
}
