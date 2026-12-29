#include "amr_safety/guard_logic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace amr_safety
{
namespace
{

struct BoxBounds
{
  double min_x;
  double max_x;
  double min_y;
  double max_y;
};

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

struct SweptEval
{
  bool clear{true};
  bool safe_retreat_possible{false};
  double min_clearance_m{std::numeric_limits<double>::infinity()};
  std::string block_reason{"OK"};
};

// Signed distance from point p to axis-aligned box B (negative inside, positive outside).
double signed_box_distance(const Point2D & p, const BoxBounds & b)
{
  const double dx = std::max({b.min_x - p.x, 0.0, p.x - b.max_x});
  const double dy = std::max({b.min_y - p.y, 0.0, p.y - b.max_y});
  if (dx > 0.0 || dy > 0.0) {
    return std::hypot(dx, dy);
  }
  const double inside_x = std::min(p.x - b.min_x, b.max_x - p.x);
  const double inside_y = std::min(p.y - b.min_y, b.max_y - p.y);
  return -std::min(inside_x, inside_y);
}

BoxBounds padded_box(const GuardConfig & cfg)
{
  const double hx = cfg.footprint_half_x + cfg.footprint_padding;
  const double hy = cfg.footprint_half_y + cfg.footprint_padding;
  return BoxBounds{-hx, hx, -hy, hy};
}

BoxBounds unpadded_box(const GuardConfig & cfg)
{
  return BoxBounds{
    -cfg.footprint_half_x, cfg.footprint_half_x,
    -cfg.footprint_half_y, cfg.footprint_half_y};
}

BoxBounds buffered_box(const GuardConfig & cfg, double vx, double wz, double inter_pose_pad)
{
  const BoxBounds pad = padded_box(cfg);
  double front_ext = inter_pose_pad;
  double rear_ext = inter_pose_pad;
  if (vx > 1e-6) {
    front_ext += cfg.longitudinal_margin;
  } else if (vx < -1e-6) {
    rear_ext += cfg.longitudinal_margin;
  } else if (std::abs(wz) > 1e-6) {
    front_ext += cfg.longitudinal_margin;
    rear_ext += cfg.longitudinal_margin;
  }
  const double lat_ext = cfg.lateral_margin + inter_pose_pad;
  return BoxBounds{
    pad.min_x - rear_ext,
    pad.max_x + front_ext,
    pad.min_y - lat_ext,
    pad.max_y + lat_ext};
}

std::vector<Pose2D> rollout_trajectory(
  double vx, double wz, const GuardConfig & cfg, double & out_inter_pose_pad)
{
  const double t_lat = std::max(0.0, cfg.latency_budget_s);
  const double a_lin = std::max(1e-3, cfg.conservative_linear_decel_mps2);
  const double a_ang = std::max(1e-3, cfg.conservative_angular_decel_radps2);
  const double t_brake = std::max(std::abs(vx) / a_lin, std::abs(wz) / a_ang);
  const double t_total = t_lat + t_brake;

  // Choose fine step so inter-pose travel <= 0.02 m and <= 0.03 rad
  const double max_dt_lin = (std::abs(vx) > 1e-6) ? (0.02 / std::abs(vx)) : 0.05;
  const double max_dt_ang = (std::abs(wz) > 1e-6) ? (0.03 / std::abs(wz)) : 0.05;
  const double dt = std::min({0.05, max_dt_lin, max_dt_ang});
  const int steps = std::max(1, static_cast<int>(std::ceil(t_total / dt)));
  const double h = t_total / static_cast<double>(steps);

  // Half-step inflation accounts for chord/discretization error between sampled poses
  const double step_lin = std::abs(vx) * h;
  const double step_ang_arc = std::abs(wz) * h *
    std::hypot(cfg.footprint_half_x + cfg.footprint_padding,
      cfg.footprint_half_y + cfg.footprint_padding);
  out_inter_pose_pad = 0.5 * std::max(step_lin, step_ang_arc);

  std::vector<Pose2D> poses;
  poses.reserve(static_cast<size_t>(steps) + 1);
  Pose2D cur{0.0, 0.0, 0.0};
  poses.push_back(cur);

  double t = 0.0;
  for (int i = 0; i < steps; ++i) {
    const double t_mid = t + 0.5 * h;
    double cur_v = vx;
    double cur_w = wz;
    if (t_mid > t_lat) {
      const double dt_b = t_mid - t_lat;
      const double lin_frac = std::max(0.0, 1.0 - (a_lin * dt_b) / std::max(std::abs(vx), 1e-9));
      const double ang_frac = std::max(0.0, 1.0 - (a_ang * dt_b) / std::max(std::abs(wz), 1e-9));
      cur_v = (std::abs(vx) > 1e-9) ? vx * lin_frac : 0.0;
      cur_w = (std::abs(wz) > 1e-9) ? wz * ang_frac : 0.0;
    }
    cur.x += cur_v * std::cos(cur.theta) * h;
    cur.y += cur_v * std::sin(cur.theta) * h;
    cur.theta += cur_w * h;
    poses.push_back(cur);
    t += h;
  }
  return poses;
}

SweptEval evaluate_single_rollout(
  const std::vector<Point2D> & points, double vx, double wz, const GuardConfig & cfg)
{
  SweptEval ev;
  if (points.empty()) {
    return ev;
  }

  double inter_pose_pad = 0.0;
  const std::vector<Pose2D> poses = rollout_trajectory(vx, wz, cfg, inter_pose_pad);
  const BoxBounds f_buf = buffered_box(cfg, vx, wz, inter_pose_pad);
  const BoxBounds f_pad = padded_box(cfg);
  const BoxBounds f_hull = unpadded_box(cfg);

  std::vector<bool> is_encroaching(points.size(), false);
  std::vector<double> d0_pad(points.size(), 0.0);

  for (size_t i = 0; i < points.size(); ++i) {
    const double d_buf0 = signed_box_distance(points[i], f_buf);
    d0_pad[i] = signed_box_distance(points[i], f_pad);
    if (d_buf0 <= 0.0) {
      is_encroaching[i] = true;
    }
    ev.min_clearance_m = std::min(ev.min_clearance_m, d_buf0);
  }

  bool any_normal_blocked = false;
  bool any_encroaching = false;
  bool retreat_ok = true;

  for (size_t k = 1; k < poses.size(); ++k) {
    const double c = std::cos(poses[k].theta);
    const double s = std::sin(poses[k].theta);
    for (size_t i = 0; i < points.size(); ++i) {
      const double dx = points[i].x - poses[k].x;
      const double dy = points[i].y - poses[k].y;
      const Point2D p_k{c * dx + s * dy, -s * dx + c * dy};

      const double d_buf = signed_box_distance(p_k, f_buf);
      ev.min_clearance_m = std::min(ev.min_clearance_m, d_buf);

      if (!is_encroaching[i]) {
        if (d_buf <= 0.0) {
          any_normal_blocked = true;
        }
      } else {
        any_encroaching = true;
        const double d_pad_k = signed_box_distance(p_k, f_pad);
        const double d_hull_k = signed_box_distance(p_k, f_hull);
        if (d_hull_k <= 0.0 || d_pad_k < d0_pad[i] - 0.002) {
          retreat_ok = false;
        }
        if (k + 1 == poses.size() && d_pad_k <= d0_pad[i] + cfg.retreat_min_clearance_gain_m) {
          retreat_ok = false;
        }
      }
    }
  }

  if (!any_normal_blocked && !any_encroaching) {
    ev.clear = true;
    ev.safe_retreat_possible = false;
    ev.block_reason = "OK";
    return ev;
  }

  ev.clear = false;
  if (any_encroaching && !any_normal_blocked && retreat_ok) {
    ev.safe_retreat_possible = true;
    ev.block_reason = "SAFE_RETREAT_CANDIDATE";
  } else {
    ev.safe_retreat_possible = false;
    ev.block_reason = "OBSTACLE_BLOCKED";
  }
  return ev;
}

SweptEval check_swept_with_momentum(
  const std::vector<Point2D> & points,
  double cmd_vx, double cmd_wz,
  double mom_vx, double mom_wz,
  const GuardConfig & cfg)
{
  SweptEval ev_cmd = evaluate_single_rollout(points, cmd_vx, cmd_wz, cfg);
  if (!ev_cmd.clear) {
    return ev_cmd;
  }

  // Also check residual momentum envelope if higher magnitude or opposite sign
  const bool lin_higher = std::abs(mom_vx) > std::abs(cmd_vx) + 1e-4 || (mom_vx * cmd_vx < -1e-6);
  const bool ang_higher = std::abs(mom_wz) > std::abs(cmd_wz) + 1e-4 || (mom_wz * cmd_wz < -1e-6);
  if (lin_higher || ang_higher) {
    const double check_vx = lin_higher ? mom_vx : cmd_vx;
    const double check_wz = ang_higher ? mom_wz : cmd_wz;
    SweptEval ev_mom = evaluate_single_rollout(points, check_vx, check_wz, cfg);
    ev_mom.min_clearance_m = std::min(ev_cmd.min_clearance_m, ev_mom.min_clearance_m);
    if (!ev_mom.clear) {
      ev_mom.block_reason = "OBSTACLE_BLOCKED_MOMENTUM";
      // Safe retreat is only judged by the commanded retreat direction, not residual momentum
      ev_mom.safe_retreat_possible = false;
      return ev_mom;
    }
    return ev_mom;
  }
  return ev_cmd;
}

}  // namespace

GuardLogic::GuardLogic(const GuardConfig & cfg)
: cfg_(cfg)
{
}

void GuardLogic::set_estop(bool latch, double now_steady_s)
{
  if (latch) {
    estop_latched_ = true;
    state_ = GuardState::ESTOP_LATCHED;
    mom_vx_ = 0.0;
    mom_wz_ = 0.0;
  } else if (estop_latched_) {
    estop_latched_ = false;
    require_fresh_cmd_ = true;
    fresh_cmd_after_steady_s_ = now_steady_s;
    state_ = have_scan_seq_ ? GuardState::IDLE_CMD_TIMEOUT : GuardState::STARTUP_HOLD;
  }
}

GuardLogic::ValidatedScan GuardLogic::validate_scan(const ScanInput & scan)
{
  ValidatedScan out;
  if (scan.ranges.empty()) {
    out.reason = "SCAN_EMPTY";
    return out;
  }
  if (scan.frame_id != cfg_.expected_scan_frame) {
    out.reason = "SCAN_WRONG_FRAME";
    return out;
  }
  if (!std::isfinite(scan.stamp_s) || !std::isfinite(scan.angle_min) ||
    !std::isfinite(scan.angle_max) || !std::isfinite(scan.angle_increment) ||
    !std::isfinite(scan.range_min) || !std::isfinite(scan.range_max))
  {
    out.reason = "SCAN_NON_FINITE_META";
    return out;
  }
  if (scan.angle_increment <= 0.0 || scan.angle_max < scan.angle_min ||
    scan.range_min <= 0.0 || scan.range_max <= scan.range_min)
  {
    out.reason = "SCAN_INVALID_META";
    return out;
  }

  const size_t n = scan.ranges.size();
  const double fov_span = (n >
    1) ? std::abs(scan.angle_increment * static_cast<double>(n - 1)) : 0.0;
  if (static_cast<int>(n) < cfg_.min_scan_beams || fov_span < cfg_.min_scan_fov_rad) {
    out.reason = "SCAN_INSUFFICIENT_COVERAGE";
    return out;
  }

  const bool is_new_seq = !have_scan_seq_ || (scan.sequence_id != last_scan_seq_);
  if (cfg_.enforce_scan_stamp_monotonic && have_scan_seq_ && is_new_seq) {
    const double dt_stamp = scan.stamp_s - last_scan_stamp_s_;
    if (dt_stamp < -1e-9) {
      last_scan_stamp_s_ = scan.stamp_s;
      last_scan_seq_ = scan.sequence_id;
      duplicate_stamp_count_ = 0;
      recovery_streak_ = 0;
      last_recovery_stamp_s_ = -1e9;
      out.clock_anomaly = true;
      out.reason = "CLOCK_BACKWARD_JUMP";
      return out;
    }
    if (std::abs(dt_stamp) <= 1e-9) {
      if (++duplicate_stamp_count_ >= cfg_.max_duplicate_stamps) {
        last_scan_seq_ = scan.sequence_id;
        recovery_streak_ = 0;
        out.clock_anomaly = true;
        out.reason = "CLOCK_FROZEN";
        return out;
      }
    } else {
      duplicate_stamp_count_ = 0;
      if (dt_stamp > cfg_.max_scan_stamp_gap_s) {
        last_scan_stamp_s_ = scan.stamp_s;
        last_scan_seq_ = scan.sequence_id;
        recovery_streak_ = 0;
        out.clock_anomaly = true;
        out.reason = "CLOCK_GAP";
        return out;
      }
    }
  }

  if (is_new_seq) {
    have_scan_seq_ = true;
    last_scan_seq_ = scan.sequence_id;
    last_scan_stamp_s_ = scan.stamp_s;
  }

  int pos_inf_count = 0;
  int over_max_count = 0;
  int below_min_count = 0;
  int contiguous_invalid = 0;
  int max_contiguous_invalid = 0;
  int leading_invalid = 0;
  bool in_leading = true;
  double min_valid = std::numeric_limits<double>::infinity();
  out.points_xy.reserve(n);

  for (size_t i = 0; i < n; ++i) {
    const float rf = scan.ranges[i];
    bool beam_invalid = false;
    if (std::isnan(rf) || rf < 0.0f) {
      ++out.invalid_beams;
      beam_invalid = true;
    } else if (std::isinf(rf)) {
      if (rf > 0.0f && cfg_.allow_positive_inf) {
        ++pos_inf_count;
      } else {
        ++out.invalid_beams;
        beam_invalid = true;
      }
    }

    if (beam_invalid) {
      ++contiguous_invalid;
      max_contiguous_invalid = std::max(max_contiguous_invalid, contiguous_invalid);
      if (in_leading) {
        ++leading_invalid;
      }
      continue;
    }
    in_leading = false;
    contiguous_invalid = 0;

    const double r = static_cast<double>(rf);
    if (r < scan.range_min) {
      ++below_min_count;
      continue;
    }
    if (r > scan.range_max) {
      ++over_max_count;
      continue;
    }
    min_valid = std::min(min_valid, r);
    const double phi = scan.angle_min + static_cast<double>(i) * scan.angle_increment +
      cfg_.laser_offset_yaw;
    out.points_xy.push_back(Point2D{
        cfg_.laser_offset_x + r * std::cos(phi),
        cfg_.laser_offset_y + r * std::sin(phi)});
  }

  if (!in_leading) {
    max_contiguous_invalid = std::max(max_contiguous_invalid, contiguous_invalid + leading_invalid);
  }
  if (max_contiguous_invalid > cfg_.max_contiguous_invalid_beams) {
    out.reason = "SCAN_INVALID_SECTOR";
    return out;
  }

  if (below_min_count >= cfg_.min_close_points) {
    out.reason = "SCAN_BLIND_ZONE_HIT";
    return out;
  }

  const int usable_beams = static_cast<int>(out.points_xy.size()) + pos_inf_count + over_max_count;
  const double invalid_ratio = static_cast<double>(out.invalid_beams) / static_cast<double>(n);
  if (usable_beams == 0 || invalid_ratio > cfg_.max_invalid_beam_ratio) {
    out.reason = "SCAN_INVALID_RANGES";
    return out;
  }

  out.ok = true;
  out.min_valid_range_m = min_valid;
  out.reason = "OK";
  return out;
}

void GuardLogic::update_momentum(double now_steady_s, double target_vx, double target_wz)
{
  double dt = 0.0;
  if (have_eval_time_) {
    dt = std::clamp(now_steady_s - last_eval_steady_s_, 0.0, 0.25);
  }
  have_eval_time_ = true;
  last_eval_steady_s_ = now_steady_s;

  auto step_axis = [dt](double cur, double target, double decel) {
      if (std::abs(target) >= std::abs(cur) && (cur * target >= 0.0)) {
        return target;
      }
      const double max_drop = std::max(0.0, decel) * dt;
      if (std::abs(target - cur) <= max_drop) {
        return target;
      }
      return cur + std::copysign(max_drop, target - cur);
    };

  mom_vx_ = step_axis(mom_vx_, target_vx, cfg_.conservative_linear_decel_mps2);
  mom_wz_ = step_axis(mom_wz_, target_wz, cfg_.conservative_angular_decel_radps2);
}

GuardDecision GuardLogic::make_zero(
  GuardState s, const std::string & reason,
  double scan_age_ms, double cmd_age_ms,
  double min_range_m, double min_clear_m, int invalid_beams)
{
  state_ = s;
  GuardDecision d;
  d.state = s;
  d.reason_code = reason;
  d.output_vx = 0.0;
  d.output_wz = 0.0;
  d.clamped = false;
  d.scan_age_ms = scan_age_ms;
  d.cmd_age_ms = cmd_age_ms;
  d.min_valid_range_m = min_range_m;
  d.min_swept_clearance_m = min_clear_m;
  d.invalid_beams = invalid_beams;
  d.momentum_vx = mom_vx_;
  d.momentum_wz = mom_wz_;
  return d;
}

GuardDecision GuardLogic::evaluate(
  double now_steady_s, const ScanInput & scan, const CmdInput & cmd)
{
  const double scan_age_s = scan.has_received ? (now_steady_s - scan.rx_steady_s) : 0.0;
  const double cmd_age_s = cmd.has_received ? (now_steady_s - cmd.rx_steady_s) : 0.0;
  const double scan_age_ms = scan_age_s * 1000.0;
  const double cmd_age_ms = cmd_age_s * 1000.0;

  // 1. Highest priority: software E-stop latch
  if (estop_latched_) {
    update_momentum(now_steady_s, 0.0, 0.0);
    return make_zero(
      GuardState::ESTOP_LATCHED, "ESTOP_LATCHED",
      scan_age_ms, cmd_age_ms, 0.0, 0.0, 0);
  }

  // 2. Startup hold until first scan arrives
  if (!scan.has_received) {
    update_momentum(now_steady_s, 0.0, 0.0);
    return make_zero(
      GuardState::STARTUP_HOLD, "WAITING_FOR_SCAN",
      0.0, cmd_age_ms, 0.0, 0.0, 0);
  }

  auto enter_fault = [&](const std::string & reason, int inv_beams) {
      fault_reason_ = reason;
      recovery_streak_ = 0;
      clear_streak_ = 0;
      require_fresh_cmd_ = true;
      fresh_cmd_after_steady_s_ = now_steady_s;
      update_momentum(now_steady_s, 0.0, 0.0);
      return make_zero(
      GuardState::FAULT, reason, scan_age_ms, cmd_age_ms, 0.0, 0.0, inv_beams);
    };

  // 3. Steady-clock scan freshness
  if (scan_age_s > cfg_.scan_timeout_s || scan_age_s < -1e-6) {
    return enter_fault("SCAN_STALE", 0);
  }

  // 4. Scan integrity, coverage & sim-clock anomaly checks
  const ValidatedScan vscan = validate_scan(scan);
  if (!vscan.ok) {
    return enter_fault(vscan.reason, vscan.invalid_beams);
  }

  // 5. Fault recovery hysteresis (distinct new scans only)
  if (state_ == GuardState::FAULT) {
    if (cfg_.latch_sensor_faults && !reset_requested_) {
      update_momentum(now_steady_s, 0.0, 0.0);
      return make_zero(
        GuardState::FAULT, fault_reason_,
        scan_age_ms, cmd_age_ms, vscan.min_valid_range_m, 0.0, vscan.invalid_beams);
    }

    const bool distinct_scan =
      (scan.sequence_id != last_recovery_seq_) && (scan.stamp_s > last_recovery_stamp_s_ + 1e-9);
    if (distinct_scan) {
      last_recovery_seq_ = scan.sequence_id;
      last_recovery_stamp_s_ = scan.stamp_s;
      ++recovery_streak_;
    }

    if (recovery_streak_ < cfg_.recovery_valid_scans) {
      update_momentum(now_steady_s, 0.0, 0.0);
      return make_zero(
        GuardState::FAULT, "RECOVERING_SCAN_HYSTERESIS",
        scan_age_ms, cmd_age_ms, vscan.min_valid_range_m, 0.0, vscan.invalid_beams);
    }

    // Fault cleared: require a fresh command arriving after this instant
    reset_requested_ = false;
    recovery_streak_ = 0;
    require_fresh_cmd_ = true;
    fresh_cmd_after_steady_s_ = now_steady_s;
    state_ = GuardState::IDLE_CMD_TIMEOUT;
  }

  // 6. Command finiteness check (all 6 axes)
  const bool all_finite =
    std::isfinite(cmd.linear_x) && std::isfinite(cmd.linear_y) && std::isfinite(cmd.linear_z) &&
    std::isfinite(cmd.angular_x) && std::isfinite(cmd.angular_y) && std::isfinite(cmd.angular_z);
  if (cmd.has_received && !all_finite) {
    return enter_fault("CMD_NON_FINITE", vscan.invalid_beams);
  }

  // 7. Command freshness & fresh-command-after-fault gating
  if (!cmd.has_received || cmd_age_s > cfg_.cmd_timeout_s || cmd_age_s < -1e-6) {
    update_momentum(now_steady_s, 0.0, 0.0);
    return make_zero(
      GuardState::IDLE_CMD_TIMEOUT, "CMD_TIMEOUT_IDLE",
      scan_age_ms, cmd_age_ms, vscan.min_valid_range_m, 0.0, vscan.invalid_beams);
  }
  if (require_fresh_cmd_) {
    if (cmd.rx_steady_s <= fresh_cmd_after_steady_s_ + 1e-9) {
      update_momentum(now_steady_s, 0.0, 0.0);
      return make_zero(
        GuardState::IDLE_CMD_TIMEOUT, "WAITING_FOR_FRESH_CMD",
        scan_age_ms, cmd_age_ms, vscan.min_valid_range_m, 0.0, vscan.invalid_beams);
    }
    require_fresh_cmd_ = false;
  }

  // 8. Differential-drive clamping & zero unused axes
  const double clamped_vx = std::clamp(cmd.linear_x, -cfg_.max_reverse_vel, cfg_.max_linear_vel);
  const double clamped_wz = std::clamp(cmd.angular_z, -cfg_.max_angular_vel, cfg_.max_angular_vel);
  const bool was_clamped =
    (std::abs(clamped_vx - cmd.linear_x) > 1e-9) ||
    (std::abs(clamped_wz - cmd.angular_z) > 1e-9) ||
    (std::abs(cmd.linear_y) > 1e-9) || (std::abs(cmd.linear_z) > 1e-9) ||
    (std::abs(cmd.angular_x) > 1e-9) || (std::abs(cmd.angular_y) > 1e-9);

  if (std::abs(clamped_vx) < 1e-6 && std::abs(clamped_wz) < 1e-6) {
    update_momentum(now_steady_s, 0.0, 0.0);
    state_ = GuardState::NORMAL;
    GuardDecision d;
    d.state = GuardState::NORMAL;
    d.reason_code = "ZERO_CMD";
    d.clamped = was_clamped;
    d.scan_age_ms = scan_age_ms;
    d.cmd_age_ms = cmd_age_ms;
    d.min_valid_range_m = vscan.min_valid_range_m;
    d.min_swept_clearance_m = std::numeric_limits<double>::infinity();
    d.invalid_beams = vscan.invalid_beams;
    d.momentum_vx = mom_vx_;
    d.momentum_wz = mom_wz_;
    return d;
  }

  // 9. Swept-footprint collision evaluation (with conservative momentum envelope)
  const SweptEval res = check_swept_with_momentum(
    vscan.points_xy, clamped_vx, clamped_wz, mom_vx_, mom_wz_, cfg_);

  if (res.clear) {
    if (state_ == GuardState::OBSTACLE_BLOCKED && ++clear_streak_ < cfg_.clear_debounce_scans) {
      update_momentum(now_steady_s, 0.0, 0.0);
      return make_zero(
        GuardState::OBSTACLE_BLOCKED, "CLEAR_DEBOUNCING",
        scan_age_ms, cmd_age_ms, vscan.min_valid_range_m, res.min_clearance_m, vscan.invalid_beams);
    }
    clear_streak_ = 0;
    update_momentum(now_steady_s, clamped_vx, clamped_wz);
    state_ = GuardState::NORMAL;
    GuardDecision d;
    d.state = GuardState::NORMAL;
    d.reason_code = was_clamped ? "OK_CLAMPED" : "OK";
    d.output_vx = clamped_vx;
    d.output_wz = clamped_wz;
    d.clamped = was_clamped;
    d.scan_age_ms = scan_age_ms;
    d.cmd_age_ms = cmd_age_ms;
    d.min_valid_range_m = vscan.min_valid_range_m;
    d.min_swept_clearance_m = res.min_clearance_m;
    d.invalid_beams = vscan.invalid_beams;
    d.momentum_vx = mom_vx_;
    d.momentum_wz = mom_wz_;
    return d;
  }

  clear_streak_ = 0;

  // 10. Safe retreat evaluation
  if (res.safe_retreat_possible) {
    const double rvx = std::clamp(
      clamped_vx, -cfg_.max_retreat_linear_vel, cfg_.max_retreat_linear_vel);
    const double rwz = std::clamp(
      clamped_wz, -cfg_.max_retreat_angular_vel, cfg_.max_retreat_angular_vel);
    const SweptEval ret_eval = evaluate_single_rollout(vscan.points_xy, rvx, rwz, cfg_);
    if (ret_eval.clear || ret_eval.safe_retreat_possible) {
      update_momentum(now_steady_s, rvx, rwz);
      state_ = GuardState::SAFE_RETREAT;
      GuardDecision d;
      d.state = GuardState::SAFE_RETREAT;
      d.reason_code = "SAFE_RETREAT_ACTIVE";
      d.output_vx = rvx;
      d.output_wz = rwz;
      d.clamped = (std::abs(rvx - cmd.linear_x) > 1e-9) || (std::abs(rwz - cmd.angular_z) > 1e-9);
      d.scan_age_ms = scan_age_ms;
      d.cmd_age_ms = cmd_age_ms;
      d.min_valid_range_m = vscan.min_valid_range_m;
      d.min_swept_clearance_m = ret_eval.min_clearance_m;
      d.invalid_beams = vscan.invalid_beams;
      d.momentum_vx = mom_vx_;
      d.momentum_wz = mom_wz_;
      return d;
    }
  }

  update_momentum(now_steady_s, 0.0, 0.0);
  return make_zero(
    GuardState::OBSTACLE_BLOCKED, res.block_reason,
    scan_age_ms, cmd_age_ms, vscan.min_valid_range_m, res.min_clearance_m, vscan.invalid_beams);
}

}  // namespace amr_safety
