#include "orchard_hw/keep_out.hpp"

#include <algorithm>
#include <cmath>

namespace orchard_hw
{
namespace
{
constexpr double kDeg = 3.14159265358979323846 / 180.0;
}

namespace
{
using Pts = std::array<std::array<double, 3>, kToolSamples>;

// origin 을 지나는 좌표축 (0 X, 1 Y, 2 Z) 둘레 회전 (motion_check._rot 과 같음)
void rot(Pts & pts, const double origin[3], int axis, double deg)
{
  if (std::abs(deg) < 1e-12) {
    return;
  }
  static const int idx[3][2] = {{1, 2}, {2, 0}, {0, 1}};
  const int i = idx[axis][0], j = idx[axis][1];
  const double c = std::cos(deg * kDeg), s = std::sin(deg * kDeg);
  for (auto & p : pts) {
    const double a = p[i] - origin[i], b = p[j] - origin[j];
    p[i] = c * a - s * b + origin[i];
    p[j] = s * a + c * b + origin[j];
  }
}

Pts tool_axis_points(const std::array<double, 6> & q, bool j1)
{
  Pts pts{};
  const double x_fl = kJ5FlangeMm + 922.0;
  for (int k = 0; k < kToolSamples; ++k) {
    pts[k] = {x_fl + kToolLenMm * k / (kToolSamples - 1), 0.0, 0.0};
  }
  const double o5[3] = {922.0, 0, 0}, o4[3] = {600.0, 0, 0}, o3[3] = {500.0, 0, 0}, o0[3] = {0, 0, 0};
  rot(pts, o5, 1, -q[4]);
  rot(pts, o4, 0, q[3]);
  rot(pts, o3, 1, -q[2]);
  rot(pts, o0, 1, -q[1]);
  if (j1) {
    rot(pts, o0, 2, q[0]);
  }
  for (auto & p : pts) {
    if (j1) {
      p[0] += kJ2Origin[0];
      p[1] += kJ2Origin[1];
    }
    p[2] += kJ2Origin[2];
  }
  return pts;
}
}  // namespace

bool tool_zone_hit(const std::array<double, 6> & q)
{
  const double m = kToolRMm + kToolMarginMm;
  for (const auto & w : tool_axis_points(q, true)) {
    if (w[0] >= kChassisBox[0] - m && w[0] <= kChassisBox[1] + m && std::abs(w[1]) <= kChassisBox[2] + m &&
      w[2] <= kChassisBox[3] + m)
    {
      return true;
    }
  }
  for (const auto & a : tool_axis_points(q, false)) {
    if (a[0] >= kTowerBox[0] - m && a[0] <= kTowerBox[1] + m && a[1] >= kTowerBox[2] - m &&
      a[1] <= kTowerBox[3] + m && a[2] <= kTowerBox[4] + m)
    {
      return true;
    }
  }
  return false;
}

double wrist_tip_z(const std::array<double, 6> & q)
{
  const double j2 = q[1] * kDeg, j23 = (q[1] + q[2]) * kDeg, j4 = q[3] * kDeg, j5 = q[4] * kDeg;
  const double z5 = kUpperMm * std::sin(j2) + kJ3J5Mm * std::sin(j23);
  const double dz = std::cos(j5) * std::sin(j23) + std::sin(j5) * std::cos(j4) * std::cos(j23);
  return z5 + kJ5FlangeMm * dz - kFlangeRadiusMm * std::sqrt(std::max(0.0, 1.0 - dz * dz));
}

double wrist_drop(const std::array<double, 6> & q)
{
  const double j2 = q[1] * kDeg, j23 = (q[1] + q[2]) * kDeg;
  const double z3 = kUpperMm * std::sin(j2);
  return std::min({z3, z3 + kJ3J5Mm * std::sin(j23), wrist_tip_z(q)});
}

uint32_t keep_out(const std::array<double, 6> & q, bool tool)
{
  uint32_t out = kKeepOutNone;
  if (std::abs(q[0]) <= 90.0 && q[1] + q[2] <= -90.0) {
    out |= kKeepOutKF;
  }
  if (std::abs(q[0]) > 90.0 && wrist_drop(q) < -kKrDropMm) {
    out |= kKeepOutKR;
  }
  if (tool && tool_zone_hit(q)) {
    out |= std::abs(q[0]) <= 90.0 ? kKeepOutKF : kKeepOutKR;
  }
  return out;
}

}  // namespace orchard_hw
