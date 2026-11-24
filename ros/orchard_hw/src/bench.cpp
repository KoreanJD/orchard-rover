// orchard_hw_bench: controller_manager 없이 OrchardSystem 을 hardware_interface 수명 주기 그대로 돌리는 100 Hz 시험.
//
//   ros2 run orchard_hw orchard_hw_bench <robot_description.urdf> [초]
//
// ros2_control_node 가 하는 일 (URDF 파싱 → initialize → 인터페이스 내보내기 → configure → activate →
// 주기마다 read/write) 을 그대로 하고, 벽시계 100 Hz 로 돌며 주기·계산 시간을 잰다.
// 시나리오: 팔 T3 → T5 (6 s), T5 → 금지 구역 KF 지령 (6 s, 거부돼야 함), 휠 전진·회전, 모의 고장 (URDF mock_fault).
// 버스는 SBC ↔ MCU 링크 (orchard_sbc.dbc) 이고 상대는 모의 MCU 게이트웨이 (MockMcu) 다.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_component.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "orchard_hw/keep_out.hpp"
#include "orchard_hw/orchard_system.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
constexpr double kDeg = M_PI / 180.0;
const std::array<double, 6> kT3 = {180, 60, -120, 0, 60, 0};
const std::array<double, 6> kT5 = {90, 80, -120, 0, 40, 0};
const std::array<double, 6> kKF = {0, 0, -100, 0, 0, 0};
const char * kArm[6] = {"J1", "J2", "J3", "J4", "J5", "J6"};
const char * kWheels[6] = {"wheel_FL", "wheel_ML", "wheel_RL", "wheel_FR", "wheel_MR", "wheel_RR"};

std::array<double, 6> lerp(const std::array<double, 6> & a, const std::array<double, 6> & b, double u)
{
  std::array<double, 6> q{};
  u = std::clamp(u, 0.0, 1.0);
  for (int i = 0; i < 6; ++i) {
    q[i] = a[i] + (b[i] - a[i]) * u;
  }
  return q;
}

struct Check
{
  std::string name;
  bool ok;
  std::string detail;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  if (argc < 2) {
    std::fprintf(stderr, "사용: orchard_hw_bench <robot_description.urdf> [초]\n");
    return 2;
  }
  const double duration = argc > 2 ? std::stod(argv[2]) : 30.0;
  std::ifstream in(argv[1]);
  std::stringstream ss;
  ss << in.rdbuf();
  const auto infos = hardware_interface::parse_control_resources_from_urdf(ss.str());
  if (infos.empty()) {
    std::fprintf(stderr, "ros2_control 정의 없음\n");
    return 2;
  }
  hardware_interface::HardwareComponentParams params;
  params.hardware_info = infos.front();
  params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  params.logger = rclcpp::get_logger("orchard_hw_bench");
  hardware_interface::HardwareComponent comp(std::make_unique<orchard_hw::OrchardSystem>());
  std::vector<Check> checks;
  auto check = [&](const std::string & n, bool ok, const std::string & d) {checks.push_back({n, ok, d});};

  check("initialize (URDF 파싱, 플러그인 on_init)",
    comp.initialize(params).id() == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "");
  std::map<std::string, hardware_interface::StateInterface::ConstSharedPtr> st;
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> cmd;
  for (auto & s : comp.export_state_interfaces()) {
    st[s->get_name()] = s;
  }
  for (auto & c : comp.export_command_interfaces()) {
    cmd[c->get_name()] = c;
  }
  check("인터페이스 내보내기", st.size() == 6 * 3 + 6 * 3 + 11 && cmd.size() == 12 + 6,
    "state " + std::to_string(st.size()) + ", command " + std::to_string(cmd.size()));
  check("configure", comp.configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "");
  check("activate", comp.activate().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "");

  auto sget = [&](const std::string & n) {return st.at(n)->get_optional<double>().value_or(NAN);};
  auto cset = [&](const std::string & n, double v) {(void)cmd.at(n)->set_value(v);};
  std::array<double, 6> q0{};
  for (int i = 0; i < 6; ++i) {
    q0[i] = sget(std::string(kArm[i]) + "/position") / kDeg;
  }
  double err0 = 0;
  for (int i = 0; i < 6; ++i) {
    err0 = std::max(err0, std::abs(q0[i] - kT3[i]));
  }
  check("시작 자세 = T3", err0 < 0.01, "최대 오차 " + std::to_string(err0) + "°");

  const double dt = 0.01;
  auto t_next = std::chrono::steady_clock::now();
  const auto t_start = t_next;
  std::vector<double> periods, compute;
  auto t_prev = t_start;
  int ko_samples = 0, overruns = 0;
  double err_t5 = NAN, wheel_fwd_min = 1e9, wheel_fwd_max = -1e9, wl_turn = NAN, wr_turn = NAN, j2j3_end = NAN;
  double ko_count = 0;
  int error_cycle = -1;
  const int n_cycles = static_cast<int>(duration / dt);
  for (int k = 0; k < n_cycles; ++k) {
    t_next += std::chrono::microseconds(10000);
    std::this_thread::sleep_until(t_next);
    const auto now = std::chrono::steady_clock::now();
    periods.push_back(std::chrono::duration<double>(now - t_prev).count());
    t_prev = now;
    const double t = k * dt;
    const rclcpp::Time stamp(static_cast<int64_t>(t * 1e9), RCL_STEADY_TIME);
    const auto c0 = std::chrono::steady_clock::now();
    const auto rr = comp.read(stamp, rclcpp::Duration::from_seconds(dt));
    if (rr != hardware_interface::return_type::OK && error_cycle < 0) {
      error_cycle = k;
      comp.error();   // controller_manager 와 같은 처리: 오류 상태로
      break;
    }
    std::array<double, 6> q{};
    for (int i = 0; i < 6; ++i) {
      q[i] = sget(std::string(kArm[i]) + "/position") / kDeg;
    }
    ko_samples += orchard_hw::keep_out(q) != 0;
    // ---- 지령 시나리오 ----
    std::array<double, 6> qc{};
    double v = 0, w = 0;
    if (t < 6.0) {
      qc = lerp(kT3, kT5, t / 6.0);
    } else if (t < 7.0) {
      qc = kT5;
      if (std::isnan(err_t5) && t > 6.9) {
        err_t5 = 0;
        for (int i = 0; i < 6; ++i) {
          err_t5 = std::max(err_t5, std::abs(q[i] - kT5[i]));
        }
      }
    } else if (t < 13.0) {
      qc = lerp(kT5, kKF, (t - 7.0) / 6.0);
      ko_count = sget("orchard_link/keep_out_count");
      j2j3_end = q[1] + q[2];
    } else {
      qc = {std::nan(""), std::nan(""), std::nan(""), std::nan(""), std::nan(""), std::nan("")};
      if (t < 16.0) {
        v = 4.0;
      } else if (t < 19.0) {
        w = 1.27;
      }
    }
    if (t > 15.5 && t < 16.0) {
      for (int i = 0; i < 6; ++i) {
        const double wv = sget(std::string(kWheels[i]) + "/velocity");
        wheel_fwd_min = std::min(wheel_fwd_min, wv);
        wheel_fwd_max = std::max(wheel_fwd_max, wv);
      }
    }
    if (t > 18.9 && t < 19.0) {
      wl_turn = sget("wheel_ML/velocity");
      wr_turn = sget("wheel_MR/velocity");
    }
    // 조작자 입력 (teleop_bridge 역할): 50 Hz 패킷, SBC 도착 후 5 ms 에 씀, 데드맨 누름
    cset("orchard_link/deadman", 1.0);
    cset("orchard_link/op_seq", static_cast<double>(k / 2));
    cset("orchard_link/op_age_ms", 5.0);
    cset("orchard_link/request", 0.0);
    for (int i = 0; i < 6; ++i) {
      if (!std::isnan(qc[i])) {
        cset(std::string(kArm[i]) + "/position", qc[i] * kDeg);
      }
      const bool left = i < 3;
      cset(std::string(kWheels[i]) + "/velocity", v + (left ? -w : w));
    }
    comp.write(stamp, rclcpp::Duration::from_seconds(dt));
    const double c = std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count();
    compute.push_back(c);
    overruns += periods.back() > 0.015;
  }
  // ---- 통계 ----
  std::vector<double> p(periods.begin() + 1, periods.end());
  std::sort(p.begin(), p.end());
  const double mean = std::accumulate(p.begin(), p.end(), 0.0) / std::max<std::size_t>(1, p.size());
  const double p99 = p.empty() ? NAN : p[static_cast<std::size_t>(0.99 * (p.size() - 1))];
  const double pmax = p.empty() ? NAN : p.back();
  std::sort(compute.begin(), compute.end());
  const double cmax = compute.empty() ? NAN : compute.back();
  const double c99 = compute.empty() ? NAN : compute[static_cast<std::size_t>(0.99 * (compute.size() - 1))];
  char buf[256];
  std::snprintf(buf, sizeof(buf), "평균 %.3f ms (%.2f Hz), p99 %.3f ms, 최대 %.3f ms, 15 ms 초과 %d / %zu 주기",
    mean * 1e3, 1.0 / mean, p99 * 1e3, pmax * 1e3, overruns, p.size());
  check("100 Hz 주기 유지 (벽시계)", std::abs(1.0 / mean - 100.0) < 1.0, buf);
  std::snprintf(buf, sizeof(buf), "read+write p99 %.1f us, 최대 %.1f us (경고 로그를 찍은 주기)", c99 * 1e6, cmax * 1e6);
  check("주기당 계산 시간 p99 < 1 ms, 최대 < 10 ms", c99 < 1e-3 && cmax < 1e-2, buf);
  std::snprintf(buf, sizeof(buf), "%.3f°", err_t5);
  check("팔 T3 → T5 추종 (끝 오차 < 0.5°)", err_t5 < 0.5, buf);
  std::snprintf(buf, sizeof(buf), "거부 %.0f 주기, 멈춘 자세 J2+J3 %.1f°, 구역 안 표본 %d", ko_count, j2j3_end, ko_samples);
  check("KF 지령 거부, 실제 자세 구역 밖", ko_count > 0 && ko_samples == 0, buf);
  std::snprintf(buf, sizeof(buf), "6 휠 %.2f ~ %.2f rad/s", wheel_fwd_min, wheel_fwd_max);
  check("휠 전진 지령 +4 rad/s → 6 휠 모두 +4 (부호)", std::abs(wheel_fwd_min - 4.0) < 0.1 && std::abs(wheel_fwd_max - 4.0) < 0.1, buf);
  std::snprintf(buf, sizeof(buf), "왼쪽 %.2f, 오른쪽 %.2f", wl_turn, wr_turn);
  check("회전 지령 → 왼쪽 −, 오른쪽 +", wl_turn < -1.2 && wr_turn > 1.2, buf);
  std::snprintf(buf, sizeof(buf), "mcu_state %.0f, mcu_log_count %.0f, v_bus %.2f V",
    sget("orchard_link/mcu_state"), sget("orchard_link/mcu_log_count"), sget("orchard_link/v_bus"));
  check("MCU 상태·기록·스냅숏 수신 (MCU_STATUS, MCU_LOG, MCU_SNAPSHOT)",
    sget("orchard_link/mcu_log_count") >= 1 && sget("orchard_link/v_bus") > 30.0, buf);
  const std::string fault = params.hardware_info.hardware_parameters.count("mock_fault") ?
    params.hardware_info.hardware_parameters.at("mock_fault") : "";
  if (!fault.empty()) {
    const double inject = std::stod(fault.substr(fault.find(':') + 1));
    const double t_err = error_cycle >= 0 ? error_cycle * dt : NAN;
    std::snprintf(buf, sizeof(buf), "주입 %.2f s → read() ERROR %.2f s (%.0f ms), 상태 %s, J4 fault %.0f",
      inject, t_err, (t_err - inject) * 1e3, comp.get_lifecycle_state().label().c_str(), sget("J4/fault"));
    check("드라이버 침묵 → read() ERROR (오류 전달)", error_cycle >= 0 && (t_err - inject) <= 0.1 + 1e-9, buf);
  }
  bool all = true;
  std::printf("\n=== orchard_hw_bench (%s) ===\n", argv[1]);
  for (const auto & c : checks) {
    std::printf("%s  %s %s\n", c.ok ? "OK" : "NG", c.name.c_str(), c.detail.c_str());
    all &= c.ok;
  }
  std::printf("%s\n", all ? "전체 통과" : "실패 있음");
  rclcpp::shutdown();
  return all ? 0 : 1;
}
