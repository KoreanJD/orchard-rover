// C++ 금지 구역 판정이 Python motion_check.keep_out 과 같은지 (기준 벡터 608 개, 경계 부근 200 개 포함).
#include <gtest/gtest.h>

#include <string>

#include "csv.hpp"
#include "orchard_hw/keep_out.hpp"

TEST(KeepOut, MatchesPythonVectors)
{
  const auto rows = read_csv(std::string(TEST_DATA_DIR) + "/keep_out_vectors.csv");
  ASSERT_GE(rows.size(), 400u);
  int kf = 0, kr = 0, tool_only = 0;
  for (const auto & r : rows) {
    std::array<double, 6> q{};
    for (int i = 0; i < 6; ++i) {
      q[i] = std::stod(r[i]);
    }
    const auto want = static_cast<uint32_t>(std::stoi(r[6]));
    EXPECT_EQ(orchard_hw::keep_out(q), want) << r[0] << "," << r[1] << "," << r[2] << "," << r[4];
    const auto want_arm = static_cast<uint32_t>(std::stoi(r[7]));
    EXPECT_EQ(orchard_hw::keep_out(q, false), want_arm) << r[0] << "," << r[1] << "," << r[2] << "," << r[4];
    tool_only += want_arm != want;
    kf += (want & 1) != 0;
    kr += (want & 2) != 0;
  }
  EXPECT_GT(kf, 10);   // 벡터가 두 구역을 모두 포함하는지
  EXPECT_GT(kr, 10);
  EXPECT_GT(tool_only, 10);  // 툴 때문에만 금지되는 자세가 있어야 한다
}

TEST(KeepOut, TransportPoseAllowed)
{
  EXPECT_EQ(orchard_hw::keep_out({180, 60, -120, 0, 60, 0}), 0u);
  EXPECT_EQ(orchard_hw::keep_out({0, 0, -100, 0, 0, 0}), orchard_hw::kKeepOutKF);
}
