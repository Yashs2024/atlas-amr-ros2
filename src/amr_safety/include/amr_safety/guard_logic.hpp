#ifndef AMR_SAFETY__GUARD_LOGIC_HPP_
#define AMR_SAFETY__GUARD_LOGIC_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace amr_safety
{

enum class GuardState
{
  STARTUP_HOLD = 0,
  IDLE_CMD_TIMEOUT = 1,
  NORMAL = 2,
  OBSTACLE_BLOCKED = 3,
  SAFE_RETREAT = 4,
  FAULT = 5,
  ESTOP_LATCHED = 6
};

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct GuardConfig
{
  // Watchdog timeouts (steady clock, seconds)
  double scan_timeout_s{0.50};
  double cmd_timeout_s{0.50};

  // Velocity limits (m/s, rad/s)
  double max_linear_vel{0.25};
  double max_reverse_vel{0.25};
  double max_angular_vel{0.80};

  // Conservative braking & latency assumptions (under-promise vs 0.50 / 1.50 max)
  double conservative_linear_decel_mps2{0.40};
  double conservative_angular_decel_radps2{1.20};
  double latency_budget_s{0.20};

  // Footprint & margins (m) in base_link
  double footprint_half_x{0.18};
  double footprint_half_y{0.19};
  double footprint_padding{0.02};
  double longitudinal_margin{0.05};
  double lateral_margin{0.02};

  // Safe retreat limits
  double max_retreat_linear_vel{0.15};
  double max_retreat_angular_vel{0.50};
  double retreat_min_clearance_gain_m{0.005};

  // Scan geometry & validation
  double laser_offset_x{0.0};
  double laser_offset_y{0.0};
  double laser_offset_yaw{0.0};
  std::string expected_scan_frame{"laser_link"};
  bool allow_positive_inf{true};
  double max_invalid_beam_ratio{0.25};
  int max_contiguous_invalid_beams{10};
  int min_close_points{1};
  int min_scan_beams{60};
  double min_scan_fov_rad{5.5};  // ~315 deg minimum coverage for 360 deg LiDAR

  // Sim-clock anomaly checks
  bool enforce_scan_stamp_monotonic{true};
  int max_duplicate_stamps{3};
  double max_scan_stamp_gap_s{0.50};

  // Recovery & hysteresis
  int recovery_valid_scans{3};
  int clear_debounce_scans{2};
  bool latch_sensor_faults{false};
};

struct ScanInput
{
  bool has_received{false};
  double rx_steady_s{0.0};
  double stamp_s{0.0};
  uint64_t sequence_id{0};
  std::string frame_id{"laser_link"};
  double angle_min{0.0};
  double angle_max{0.0};
  double angle_increment{0.0};
  double range_min{0.12};
  double range_max{8.0};
  std::vector<float> ranges;
};

struct CmdInput
{
  bool has_received{false};
  double rx_steady_s{0.0};
  double linear_x{0.0};
  double linear_y{0.0};
  double linear_z{0.0};
  double angular_x{0.0};
  double angular_y{0.0};
  double angular_z{0.0};
};

struct GuardDecision
{
  GuardState state{GuardState::STARTUP_HOLD};
  std::string reason_code{"WAITING_FOR_SCAN"};
  double output_vx{0.0};
  double output_wz{0.0};
  bool clamped{false};
  double scan_age_ms{0.0};
  double cmd_age_ms{0.0};
  double min_valid_range_m{0.0};
  double min_swept_clearance_m{0.0};
  int invalid_beams{0};
  double momentum_vx{0.0};
  double momentum_wz{0.0};
};

class GuardLogic
{
public:
  explicit GuardLogic(const GuardConfig & cfg = GuardConfig{});

  void set_estop(bool latch, double now_steady_s);
  bool estop_latched() const noexcept {return estop_latched_;}

  void request_reset() noexcept {reset_requested_ = true;}

  GuardDecision evaluate(double now_steady_s, const ScanInput & scan, const CmdInput & cmd);

  GuardState state() const noexcept {return state_;}
  const GuardConfig & config() const noexcept {return cfg_;}

private:
  struct ValidatedScan
  {
    bool ok{false};
    bool clock_anomaly{false};
    std::string reason;
    std::vector<Point2D> points_xy;
    double min_valid_range_m{0.0};
    int invalid_beams{0};
  };

  ValidatedScan validate_scan(const ScanInput & scan);
  void update_momentum(double now_steady_s, double target_vx, double target_wz);
  GuardDecision make_zero(
    GuardState s, const std::string & reason,
    double scan_age_ms, double cmd_age_ms,
    double min_range_m, double min_clear_m, int invalid_beams);

  GuardConfig cfg_;
  GuardState state_{GuardState::STARTUP_HOLD};
  bool estop_latched_{false};
  bool reset_requested_{false};
  bool require_fresh_cmd_{false};
  double fresh_cmd_after_steady_s_{-1.0};
  std::string fault_reason_;

  // Scan tracking
  bool have_scan_seq_{false};
  uint64_t last_scan_seq_{0};
  double last_scan_stamp_s_{0.0};
  int duplicate_stamp_count_{0};

  // Recovery tracking (distinct scans only)
  int recovery_streak_{0};
  uint64_t last_recovery_seq_{0};
  double last_recovery_stamp_s_{-1e9};
  int clear_streak_{0};

  // Conservative momentum envelope
  bool have_eval_time_{false};
  double last_eval_steady_s_{0.0};
  double mom_vx_{0.0};
  double mom_wz_{0.0};
};

}  // namespace amr_safety

#endif  // AMR_SAFETY__GUARD_LOGIC_HPP_
