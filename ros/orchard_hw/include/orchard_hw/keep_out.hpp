// 팔 금지 구역 KF·KR (orchard_rover/motion_check.py KEEP_OUT 를 옮김). 관절각 deg.
// test/data/keep_out_vectors.csv (Python 이 만든 자세와 판정) 로 두 구현이 같은지 시험한다.
#pragma once

#include <array>
#include <cstdint>

namespace orchard_hw
{

enum KeepOut : uint32_t { kKeepOutNone = 0, kKeepOutKF = 1, kKeepOutKR = 2 };

constexpr double kKrDropMm = 120.0;
constexpr double kUpperMm = 500.0;       // J2 → J3
constexpr double kJ3J5Mm = 422.0;        // J3 → J5
constexpr double kJ5FlangeMm = 128.0;    // J5 → ISO 플랜지 면
constexpr double kFlangeRadiusMm = 31.5;

// 툴 끝까지 넣은 구역 (motion_check TOOL_KEEP_OUT). 툴 축 8 점을 반경 kToolRMm + kToolMarginMm 원통으로 보고
// 차체 상자 (구동체 좌표) 또는 J1 탑 상자 (팔 좌표 X·Y, 구동체 Z) 에 들어가면 금지. 비트는 |J1| ≤ 90 이면 KF, 아니면 KR.
constexpr double kToolLenMm = 337.0;
constexpr double kToolRMm = 83.0;
constexpr double kToolMarginMm = 10.0;
constexpr int kToolSamples = 8;
constexpr double kChassisBox[4] = {-580.0, 575.0, 591.0, 820.0};          // X 최소, X 최대, |Y| 최대, Z 최대
constexpr double kTowerBox[5] = {-90.0, 90.0, -95.0, 285.0, 1050.0};      // X 최소·최대, Y 최소·최대, Z 최대
constexpr double kJ2Origin[3] = {300.0, 0.0, 958.0};

bool tool_zone_hit(const std::array<double, 6> & q_deg);

double wrist_tip_z(const std::array<double, 6> & q_deg);
double wrist_drop(const std::array<double, 6> & q_deg);
// tool=false: 팔만 (motion_check.keep_out(q, tool=False)).
uint32_t keep_out(const std::array<double, 6> & q_deg, bool tool = true);

}  // namespace orchard_hw
