#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "amr_safety/guard_logic.hpp"

namespace
{

using amr_safety::CmdInput;
using amr_safety::GuardConfig;
using amr_safety::GuardDecision;
using amr_safety::GuardLogic;
using amr_safety::GuardState;
using amr_safety::ScanInput;

ScanInput make_clear_scan(
  double rx_steady_s, double stamp_s, uint64_t seq, float default_range = 4.0f)
{
  ScanInput s;
  s.has_received = true;
  s.rx_steady_s = rx_steady_s;
  s.stamp_s = stamp_s;
  s.sequence_id = seq;
  s.frame_id = "laser_link";
  s.angle_min = -M_PI;
  s.angle_increment = (2.0 * M_PI) / 360.0;
  s.angle_max = s.angle_min + 359.0 * s.angle_increment;
  s.range_min = 0.12;
  s.range_max = 8.0;
  s.ranges.assign(360, default_range);
  return s;
}

void set_obstacle_point(ScanInput & scan, double x, double y)
{
  const double r = std::hypot(x, y);
  const double phi = std::atan2(y, x);
  int idx = static_cast<int>(std::llround((phi - scan.angle_min) / scan.angle_increment));
  idx = ((idx % 360) + 360) % 360;
  scan.ranges[static_cast<size_t>(idx)] = static_cast<float>(r);
}

CmdInput make_cmd(double rx_steady_s, double vx, double wz)
{
  CmdInput c;
  c.has_received = true;
  c.rx_steady_s = rx_steady_s;
  c.linear_x = vx;
  c.angular_z = wz;
  return c;
}

TEST(GuardLogicTest, StartupHoldBeforeFirstScan)
{
  GuardLogic guard;
  ScanInput no_scan;
  CmdInput cmd = make_cmd(1.0, 0.20, 0.0);
  auto d = guard.evaluate(1.0, no_scan, cmd);
  EXPECT_EQ(d.state, GuardState::STARTUP_HOLD);
  EXPECT_DOUBLE_EQ(d.output_vx, 0.0);
  EXPECT_DOUBLE_EQ(d.output_wz, 0.0);
}

TEST(GuardLogicTest, NominalPassThroughAndClamping)
{
  GuardLogic guard;
  auto scan = make_clear_scan(1.0, 1.0, 1);
  auto d1 = guard.evaluate(1.05, scan, make_cmd(1.02, 0.20, -0.40));
  EXPECT_EQ(d1.state, GuardState::NORMAL);
  EXPECT_FALSE(d1.clamped);
  EXPECT_DOUBLE_EQ(d1.output_vx, 0.20);
  EXPECT_DOUBLE_EQ(d1.output_wz, -0.40);

  auto d2 = guard.evaluate(1.10, make_clear_scan(1.10, 1.1, 2), make_cmd(1.08, 1.0, 2.0));
  EXPECT_EQ(d2.state, GuardState::NORMAL);
  EXPECT_TRUE(d2.clamped);
  EXPECT_DOUBLE_EQ(d2.output_vx, 0.25);
  EXPECT_DOUBLE_EQ(d2.output_wz, 0.80);
}

TEST(GuardLogicTest, NonFiniteCommandFaultsAndRequiresFreshCommand)
{
  GuardLogic guard;
  auto scan = make_clear_scan(1.0, 1.0, 1);
  CmdInput bad = make_cmd(1.0, 0.1, 0.0);
  bad.linear_y = std::numeric_limits<double>::quiet_NaN();
  auto d = guard.evaluate(1.0, scan, bad);
  EXPECT_EQ(d.state, GuardState::FAULT);
  EXPECT_EQ(d.reason_code, "CMD_NON_FINITE");
  EXPECT_DOUBLE_EQ(d.output_vx, 0.0);

  // Recover with 3 distinct valid scans
  for (int i = 1; i <= 3; ++i) {
    auto s = make_clear_scan(1.0 + 0.1 * i, 1.0 + 0.1 * i, static_cast<uint64_t>(i + 1));
    d = guard.evaluate(1.0 + 0.1 * i, s, make_cmd(1.0, 0.2, 0.0));  // old pre-fault cmd
  }
  // Must stay zero until a fresh command arrives after fault clearance
  EXPECT_EQ(d.state, GuardState::IDLE_CMD_TIMEOUT);
  EXPECT_EQ(d.reason_code, "WAITING_FOR_FRESH_CMD");
  EXPECT_DOUBLE_EQ(d.output_vx, 0.0);

  auto s4 = make_clear_scan(1.4, 1.4, 5);
  auto d_ok = guard.evaluate(1.4, s4, make_cmd(1.4, 0.2, 0.0));
  EXPECT_EQ(d_ok.state, GuardState::NORMAL);
  EXPECT_DOUBLE_EQ(d_ok.output_vx, 0.2);
}

TEST(GuardLogicTest, DirectionAwareForwardReverseAndNarrowCorridor)
{
  GuardLogic guard;
  // Front obstacle at (+0.32, 0.0): blocks v_x=0.25, allows slow v_x=0.04, allows reverse
  auto scan = make_clear_scan(1.0, 1.0, 1);
  set_obstacle_point(scan, 0.32, 0.0);

  auto d_fast = guard.evaluate(1.0, scan, make_cmd(1.0, 0.25, 0.0));
  EXPECT_EQ(d_fast.state, GuardState::OBSTACLE_BLOCKED);
  EXPECT_DOUBLE_EQ(d_fast.output_vx, 0.0);

  // Reverse is clear after clear_debounce_scans (2)
  guard.evaluate(1.04, make_clear_scan(1.04, 1.04, 2), make_cmd(1.04, -0.15, 0.0));
  auto d_rev = guard.evaluate(1.08, make_clear_scan(1.08, 1.08, 3), make_cmd(1.08, -0.15, 0.0));
  EXPECT_EQ(d_rev.state, GuardState::NORMAL);
  EXPECT_DOUBLE_EQ(d_rev.output_vx, -0.15);

  // Side wall at (0.0, +0.26): narrow corridor allows straight, blocks turning into wall
  auto wall_scan = make_clear_scan(1.12, 1.12, 4);
  set_obstacle_point(wall_scan, 0.0, 0.26);
  auto d_straight = guard.evaluate(1.12, wall_scan, make_cmd(1.12, 0.25, 0.0));
  EXPECT_EQ(d_straight.state, GuardState::NORMAL);
  EXPECT_DOUBLE_EQ(d_straight.output_vx, 0.25);

  auto wall_scan2 = make_clear_scan(1.20, 1.20, 5);
  set_obstacle_point(wall_scan2, 0.12, 0.26);
  auto d_rot = guard.evaluate(1.20, wall_scan2, make_cmd(1.20, 0.0, 0.80));
  EXPECT_EQ(d_rot.state, GuardState::OBSTACLE_BLOCKED);
  EXPECT_DOUBLE_EQ(d_rot.output_wz, 0.0);
}

TEST(GuardLogicTest, CombinedArcDetectsCurvedObstacle)
{
  GuardLogic guard;
  auto scan = make_clear_scan(1.0, 1.0, 1);
  // Point off to the front-left along curved arc (vx=0.25, wz=+0.8)
  set_obstacle_point(scan, 0.24, 0.25);
  auto d = guard.evaluate(1.0, scan, make_cmd(1.0, 0.25, 0.80));
  EXPECT_EQ(d.state, GuardState::OBSTACLE_BLOCKED);
  EXPECT_DOUBLE_EQ(d.output_vx, 0.0);
  EXPECT_DOUBLE_EQ(d.output_wz, 0.0);
}

TEST(GuardLogicTest, SafeRetreatAndBlockedRetreat)
{
  GuardLogic guard;
  auto scan = make_clear_scan(1.0, 1.0, 1);
  // Encroaching obstacle inside buffered front (+0.205, 0.0)
  set_obstacle_point(scan, 0.205, 0.0);

  auto d_fwd = guard.evaluate(1.0, scan, make_cmd(1.0, 0.20, 0.0));
  EXPECT_EQ(d_fwd.state, GuardState::OBSTACLE_BLOCKED);

  // Reverse widens clearance -> SAFE_RETREAT (capped to 0.15 m/s)
  auto d_back = guard.evaluate(1.05, scan, make_cmd(1.05, -0.25, 0.0));
  EXPECT_EQ(d_back.state, GuardState::SAFE_RETREAT);
  EXPECT_DOUBLE_EQ(d_back.output_vx, -0.15);

  // Add second obstacle behind (-0.28, 0.0) -> blocks retreat too
  auto scan_both = make_clear_scan(1.10, 1.10, 2);
  set_obstacle_point(scan_both, 0.205, 0.0);
  set_obstacle_point(scan_both, -0.28, 0.0);
  auto d_trapped = guard.evaluate(1.10, scan_both, make_cmd(1.10, -0.15, 0.0));
  EXPECT_EQ(d_trapped.state, GuardState::OBSTACLE_BLOCKED);
  EXPECT_DOUBLE_EQ(d_trapped.output_vx, 0.0);
}

TEST(GuardLogicTest, ConservativeMomentumOnRapidDecelAndReversal)
{
  GuardLogic guard;
  auto s1 = make_clear_scan(1.0, 1.0, 1);
  // Driving fast forward at 0.25 m/s
  auto d1 = guard.evaluate(1.0, s1, make_cmd(1.0, 0.25, 0.0));
  EXPECT_EQ(d1.state, GuardState::NORMAL);
  EXPECT_DOUBLE_EQ(d1.momentum_vx, 0.25);

  // 50 ms later, obstacle at (+0.34, 0.0): command drops to 0.05 or reverses to -0.10,
  // but residual momentum (~0.23 m/s) still reaches +0.34 m -> must block!
  auto s2 = make_clear_scan(1.05, 1.05, 2);
  set_obstacle_point(s2, 0.34, 0.0);
  auto d2 = guard.evaluate(1.05, s2, make_cmd(1.05, 0.05, 0.0));
  EXPECT_EQ(d2.state, GuardState::OBSTACLE_BLOCKED);
  EXPECT_EQ(d2.reason_code, "OBSTACLE_BLOCKED_MOMENTUM");

  auto d3 = guard.evaluate(1.08, s2, make_cmd(1.08, -0.10, 0.0));
  EXPECT_EQ(d3.state, GuardState::OBSTACLE_BLOCKED);
}

TEST(GuardLogicTest, MalformedScansAndInsufficientCoverageFailClosed)
{
  // Empty ranges
  {
    GuardLogic guard;
    auto s = make_clear_scan(1.0, 1.0, 1);
    s.ranges.clear();
    EXPECT_EQ(guard.evaluate(1.0, s, make_cmd(1.0, 0.1, 0.0)).state, GuardState::FAULT);
  }
  // Wrong frame
  {
    GuardLogic guard;
    auto s = make_clear_scan(1.0, 1.0, 1);
    s.frame_id = "base_link";
    EXPECT_EQ(guard.evaluate(1.0, s, make_cmd(1.0, 0.1, 0.0)).reason_code, "SCAN_WRONG_FRAME");
  }
  // Insufficient coverage (< 60 beams / < 5.5 rad)
  {
    GuardLogic guard;
    auto s = make_clear_scan(1.0, 1.0, 1);
    s.ranges.resize(30, 4.0f);
    EXPECT_EQ(
      guard.evaluate(1.0, s, make_cmd(1.0, 0.1, 0.0)).reason_code,
      "SCAN_INSUFFICIENT_COVERAGE");
  }
  // >25% NaN beams (non-contiguous)
  {
    GuardLogic guard;
    auto s = make_clear_scan(1.0, 1.0, 1);
    for (int i = 0; i < 360; i += 3) {
      s.ranges[static_cast<size_t>(i)] = std::numeric_limits<float>::quiet_NaN();
    }
    EXPECT_EQ(guard.evaluate(1.0, s, make_cmd(1.0, 0.1, 0.0)).reason_code, "SCAN_INVALID_RANGES");
  }
  // Contiguous invalid sector (<25% total, but >10 contiguous beams ahead) must fail closed
  {
    GuardLogic guard;
    auto s = make_clear_scan(1.0, 1.0, 1);
    for (int i = 170; i < 190; ++i) {
      s.ranges[static_cast<size_t>(i)] = std::numeric_limits<float>::quiet_NaN();
    }
    auto d = guard.evaluate(1.0, s, make_cmd(1.0, 0.2, 0.0));
    EXPECT_EQ(d.state, GuardState::FAULT);
    EXPECT_EQ(d.reason_code, "SCAN_INVALID_SECTOR");
    EXPECT_DOUBLE_EQ(d.output_vx, 0.0);
  }
  // +Inf-only scan is treated as clear free space
  {
    GuardLogic guard;
    auto s = make_clear_scan(1.0, 1.0, 1, std::numeric_limits<float>::infinity());
    EXPECT_EQ(guard.evaluate(1.0, s, make_cmd(1.0, 0.2, 0.0)).state, GuardState::NORMAL);
  }
  // Blind zone finite hit (< range_min)
  {
    GuardLogic guard;
    auto s = make_clear_scan(1.0, 1.0, 1);
    s.ranges[0] = 0.08f;
    EXPECT_EQ(guard.evaluate(1.0, s, make_cmd(1.0, 0.1, 0.0)).reason_code, "SCAN_BLIND_ZONE_HIT");
  }
}

TEST(GuardLogicTest, ClockResetsFrozenStampsAndDistinctScanRecovery)
{
  GuardLogic guard;
  auto s1 = make_clear_scan(1.0, 10.0, 1);
  EXPECT_EQ(guard.evaluate(1.0, s1, make_cmd(1.0, 0.2, 0.0)).state, GuardState::NORMAL);

  // Backward clock jump
  auto s_back = make_clear_scan(1.1, 2.0, 2);
  auto d_fault = guard.evaluate(1.1, s_back, make_cmd(1.1, 0.2, 0.0));
  EXPECT_EQ(d_fault.state, GuardState::FAULT);
  EXPECT_EQ(d_fault.reason_code, "CLOCK_BACKWARD_JUMP");

  // Replaying the SAME sequence_id/stamp 3 times must NOT recover
  auto s_dup = make_clear_scan(1.2, 2.1, 3);
  EXPECT_EQ(guard.evaluate(1.2, s_dup, make_cmd(1.2, 0.2, 0.0)).state, GuardState::FAULT);
  EXPECT_EQ(guard.evaluate(1.25, s_dup, make_cmd(1.25, 0.2, 0.0)).state, GuardState::FAULT);
  EXPECT_EQ(guard.evaluate(1.30, s_dup, make_cmd(1.30, 0.2, 0.0)).state, GuardState::FAULT);

  // 2 more distinct valid scans (total 3 distinct) -> clears FAULT to IDLE waiting for fresh cmd
  auto d_rec2 = guard.evaluate(
    1.35, make_clear_scan(1.35, 2.2, 4), make_cmd(1.35, 0.2, 0.0));
  EXPECT_EQ(d_rec2.state, GuardState::FAULT);
  auto d_rec3 = guard.evaluate(
    1.40, make_clear_scan(1.40, 2.3, 5), make_cmd(1.35, 0.2, 0.0));
  EXPECT_EQ(d_rec3.state, GuardState::IDLE_CMD_TIMEOUT);
  auto d_ok = guard.evaluate(
    1.45, make_clear_scan(1.45, 2.4, 6), make_cmd(1.45, 0.2, 0.0));
  EXPECT_EQ(d_ok.state, GuardState::NORMAL);
}

TEST(GuardLogicTest, SteadyClockWatchdogsAndEstopLatch)
{
  GuardLogic guard;
  auto s1 = make_clear_scan(1.0, 1.0, 1);
  EXPECT_EQ(guard.evaluate(1.0, s1, make_cmd(1.0, 0.2, 0.0)).state, GuardState::NORMAL);

  // Command timeout (> 0.50 s) with scan stamps advancing monotonically (< 0.50 s gap)
  guard.evaluate(1.3, make_clear_scan(1.3, 1.3, 2), make_cmd(1.0, 0.2, 0.0));
  auto s2 = make_clear_scan(1.6, 1.6, 3);
  auto d_cmd_to = guard.evaluate(1.6, s2, make_cmd(1.0, 0.2, 0.0));
  EXPECT_EQ(d_cmd_to.state, GuardState::IDLE_CMD_TIMEOUT);
  EXPECT_DOUBLE_EQ(d_cmd_to.output_vx, 0.0);

  // Scan stale (> 0.50 s)
  auto d_scan_to = guard.evaluate(2.2, s2, make_cmd(2.2, 0.2, 0.0));
  EXPECT_EQ(d_scan_to.state, GuardState::FAULT);
  EXPECT_EQ(d_scan_to.reason_code, "SCAN_STALE");

  // Recover from SCAN_STALE with 3 distinct scans (1.9 -> 2.1 -> 2.3)
  guard.evaluate(2.25, make_clear_scan(2.25, 1.9, 4), make_cmd(2.25, 0.2, 0.0));
  guard.evaluate(2.28, make_clear_scan(2.28, 2.1, 5), make_cmd(2.28, 0.2, 0.0));
  guard.evaluate(2.30, make_clear_scan(2.30, 2.3, 6), make_cmd(2.30, 0.2, 0.0));

  // E-stop latch & release requires fresh command
  guard.set_estop(true, 2.32);
  auto s3 = make_clear_scan(2.35, 2.35, 7);
  EXPECT_EQ(guard.evaluate(2.35, s3, make_cmd(2.35, 0.2, 0.0)).state, GuardState::ESTOP_LATCHED);
  guard.set_estop(false, 2.38);
  EXPECT_EQ(
    guard.evaluate(2.40, make_clear_scan(2.40, 2.40, 8), make_cmd(2.35, 0.2, 0.0)).reason_code,
    "WAITING_FOR_FRESH_CMD");
  EXPECT_EQ(
    guard.evaluate(2.45, make_clear_scan(2.45, 2.45, 9), make_cmd(2.45, 0.2, 0.0)).state,
    GuardState::NORMAL);
}

}  // namespace
