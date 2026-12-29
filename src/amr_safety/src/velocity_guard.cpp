#include "amr_safety/velocity_guard_node.hpp"

#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace amr_safety
{

VelocityGuardNode::VelocityGuardNode(const rclcpp::NodeOptions & options)
: Node("velocity_guard", options),
  logic_(load_and_validate_config())
{
  cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_requested", rclcpp::QoS(10),
    std::bind(&VelocityGuardNode::on_cmd, this, std::placeholders::_1));

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    std::bind(&VelocityGuardNode::on_scan, this, std::placeholders::_1));

  cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
    "/cmd_vel", rclcpp::QoS(10));

  diag_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(10));

  estop_srv_ = this->create_service<std_srvs::srv::SetBool>(
    "/safety/estop",
    std::bind(
      &VelocityGuardNode::on_estop, this,
      std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS());

  reset_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/safety/reset",
    std::bind(
      &VelocityGuardNode::on_reset, this,
      std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS());

  const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
  control_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&VelocityGuardNode::on_control_timer, this));

  RCLCPP_INFO(
    this->get_logger(),
    "velocity_guard started (%.1f Hz steady wall timer, scan_timeout=%.2fs, cmd_timeout=%.2fs)",
    control_rate_hz_, logic_.config().scan_timeout_s, logic_.config().cmd_timeout_s);
}

VelocityGuardNode::~VelocityGuardNode()
{
  publish_zero_cmd();
}

GuardConfig VelocityGuardNode::load_and_validate_config()
{
  GuardConfig cfg;
  control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 20.0);
  diagnostics_rate_hz_ = this->declare_parameter<double>("diagnostics_rate_hz", 2.0);
  cfg.scan_timeout_s = this->declare_parameter<double>("scan_timeout_s", cfg.scan_timeout_s);
  cfg.cmd_timeout_s = this->declare_parameter<double>("cmd_timeout_s", cfg.cmd_timeout_s);
  cfg.max_linear_vel = this->declare_parameter<double>("max_linear_vel", cfg.max_linear_vel);
  cfg.max_reverse_vel = this->declare_parameter<double>("max_reverse_vel", cfg.max_reverse_vel);
  cfg.max_angular_vel = this->declare_parameter<double>("max_angular_vel", cfg.max_angular_vel);
  cfg.conservative_linear_decel_mps2 = this->declare_parameter<double>(
    "conservative_linear_decel_mps2", cfg.conservative_linear_decel_mps2);
  cfg.conservative_angular_decel_radps2 = this->declare_parameter<double>(
    "conservative_angular_decel_radps2", cfg.conservative_angular_decel_radps2);
  cfg.latency_budget_s = this->declare_parameter<double>("latency_budget_s", cfg.latency_budget_s);
  cfg.footprint_half_x = this->declare_parameter<double>("footprint_half_x", cfg.footprint_half_x);
  cfg.footprint_half_y = this->declare_parameter<double>("footprint_half_y", cfg.footprint_half_y);
  cfg.footprint_padding = this->declare_parameter<double>(
    "footprint_padding", cfg.footprint_padding);
  cfg.longitudinal_margin = this->declare_parameter<double>(
    "longitudinal_margin", cfg.longitudinal_margin);
  cfg.lateral_margin = this->declare_parameter<double>("lateral_margin", cfg.lateral_margin);
  cfg.max_retreat_linear_vel = this->declare_parameter<double>(
    "max_retreat_linear_vel", cfg.max_retreat_linear_vel);
  cfg.max_retreat_angular_vel = this->declare_parameter<double>(
    "max_retreat_angular_vel", cfg.max_retreat_angular_vel);
  cfg.retreat_min_clearance_gain_m = this->declare_parameter<double>(
    "retreat_min_clearance_gain_m", cfg.retreat_min_clearance_gain_m);
  cfg.laser_offset_x = this->declare_parameter<double>("laser_offset_x", cfg.laser_offset_x);
  cfg.laser_offset_y = this->declare_parameter<double>("laser_offset_y", cfg.laser_offset_y);
  cfg.laser_offset_yaw = this->declare_parameter<double>("laser_offset_yaw", cfg.laser_offset_yaw);
  cfg.expected_scan_frame = this->declare_parameter<std::string>(
    "expected_scan_frame", cfg.expected_scan_frame);
  cfg.allow_positive_inf = this->declare_parameter<bool>(
    "allow_positive_inf", cfg.allow_positive_inf);
  cfg.max_invalid_beam_ratio = this->declare_parameter<double>(
    "max_invalid_beam_ratio", cfg.max_invalid_beam_ratio);
  cfg.max_contiguous_invalid_beams = this->declare_parameter<int>(
    "max_contiguous_invalid_beams", cfg.max_contiguous_invalid_beams);
  cfg.min_close_points = this->declare_parameter<int>("min_close_points", cfg.min_close_points);
  cfg.min_scan_beams = this->declare_parameter<int>("min_scan_beams", cfg.min_scan_beams);
  cfg.min_scan_fov_rad = this->declare_parameter<double>("min_scan_fov_rad", cfg.min_scan_fov_rad);
  cfg.enforce_scan_stamp_monotonic = this->declare_parameter<bool>(
    "enforce_scan_stamp_monotonic", cfg.enforce_scan_stamp_monotonic);
  cfg.max_duplicate_stamps = this->declare_parameter<int>(
    "max_duplicate_stamps", cfg.max_duplicate_stamps);
  cfg.max_scan_stamp_gap_s = this->declare_parameter<double>(
    "max_scan_stamp_gap_s", cfg.max_scan_stamp_gap_s);
  cfg.recovery_valid_scans = this->declare_parameter<int>(
    "recovery_valid_scans", cfg.recovery_valid_scans);
  cfg.clear_debounce_scans = this->declare_parameter<int>(
    "clear_debounce_scans", cfg.clear_debounce_scans);
  cfg.latch_sensor_faults = this->declare_parameter<bool>(
    "latch_sensor_faults", cfg.latch_sensor_faults);

  if (control_rate_hz_ <= 0.0 || diagnostics_rate_hz_ <= 0.0 ||
    cfg.scan_timeout_s <= 0.0 || cfg.cmd_timeout_s <= 0.0 ||
    cfg.max_linear_vel < 0.0 || cfg.max_reverse_vel < 0.0 || cfg.max_angular_vel < 0.0 ||
    cfg.conservative_linear_decel_mps2 <= 0.0 || cfg.conservative_angular_decel_radps2 <= 0.0 ||
    cfg.expected_scan_frame.empty() || cfg.min_scan_beams < 1 || cfg.recovery_valid_scans < 1)
  {
    throw std::invalid_argument("Invalid velocity_guard parameter configuration");
  }
  return cfg;
}

double VelocityGuardNode::steady_now_s()
{
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration<double>(now).count();
}

std::string VelocityGuardNode::state_name(GuardState s)
{
  switch (s) {
    case GuardState::STARTUP_HOLD: return "STARTUP_HOLD";
    case GuardState::IDLE_CMD_TIMEOUT: return "IDLE_CMD_TIMEOUT";
    case GuardState::NORMAL: return "NORMAL";
    case GuardState::OBSTACLE_BLOCKED: return "OBSTACLE_BLOCKED";
    case GuardState::SAFE_RETREAT: return "SAFE_RETREAT";
    case GuardState::FAULT: return "FAULT";
    case GuardState::ESTOP_LATCHED: return "ESTOP_LATCHED";
  }
  return "UNKNOWN";
}

void VelocityGuardNode::on_cmd(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  const double now_s = steady_now_s();
  std::lock_guard<std::mutex> lock(mutex_);
  latest_cmd_.has_received = true;
  latest_cmd_.rx_steady_s = now_s;
  latest_cmd_.linear_x = msg->linear.x;
  latest_cmd_.linear_y = msg->linear.y;
  latest_cmd_.linear_z = msg->linear.z;
  latest_cmd_.angular_x = msg->angular.x;
  latest_cmd_.angular_y = msg->angular.y;
  latest_cmd_.angular_z = msg->angular.z;
}

void VelocityGuardNode::on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  const double now_s = steady_now_s();
  std::lock_guard<std::mutex> lock(mutex_);
  latest_scan_.has_received = true;
  latest_scan_.rx_steady_s = now_s;
  latest_scan_.stamp_s = static_cast<double>(msg->header.stamp.sec) +
    static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
  latest_scan_.sequence_id = ++scan_seq_;
  latest_scan_.frame_id = msg->header.frame_id;
  latest_scan_.angle_min = msg->angle_min;
  latest_scan_.angle_max = msg->angle_max;
  latest_scan_.angle_increment = msg->angle_increment;
  latest_scan_.range_min = msg->range_min;
  latest_scan_.range_max = msg->range_max;
  latest_scan_.ranges = msg->ranges;
}

void VelocityGuardNode::on_estop(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
  std::shared_ptr<std_srvs::srv::SetBool::Response> res)
{
  const double now_s = steady_now_s();
  std::lock_guard<std::mutex> lock(mutex_);
  logic_.set_estop(req->data, now_s);
  res->success = true;
  res->message = req->data ? "E-stop latched" : "E-stop released (fresh command required)";
  RCLCPP_WARN(this->get_logger(), "/safety/estop: %s", res->message.c_str());
}

void VelocityGuardNode::on_reset(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  (void)req;
  std::lock_guard<std::mutex> lock(mutex_);
  if (logic_.estop_latched()) {
    res->success = false;
    res->message = "Cannot reset while E-stop is latched; call /safety/estop false first";
    return;
  }
  logic_.request_reset();
  res->success = true;
  res->message = "Fault reset requested (requires healthy scans and fresh command)";
  RCLCPP_INFO(this->get_logger(), "/safety/reset requested");
}

void VelocityGuardNode::on_control_timer()
{
  const double now_s = steady_now_s();
  GuardDecision decision;
  bool state_changed = false;
  bool emit_diag = false;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_) {
      return;
    }
    decision = logic_.evaluate(now_s, latest_scan_, latest_cmd_);
    state_changed = !has_published_state_ || (decision.state != last_state_);
    if (state_changed) {
      has_published_state_ = true;
      last_state_ = decision.state;
      emit_diag = true;
    } else if ((now_s - last_diag_steady_s_) >= (1.0 / diagnostics_rate_hz_)) {
      emit_diag = true;
    }
    if (emit_diag) {
      last_diag_steady_s_ = now_s;
    }
  }

  geometry_msgs::msg::Twist out_cmd;
  out_cmd.linear.x = decision.output_vx;
  out_cmd.angular.z = decision.output_wz;
  cmd_pub_->publish(out_cmd);

  if (state_changed) {
    if (decision.state == GuardState::FAULT || decision.state == GuardState::ESTOP_LATCHED ||
      decision.state == GuardState::OBSTACLE_BLOCKED)
    {
      RCLCPP_WARN(
        this->get_logger(), "Guard state -> %s (%s)",
        state_name(decision.state).c_str(), decision.reason_code.c_str());
    } else {
      RCLCPP_INFO(
        this->get_logger(), "Guard state -> %s (%s)",
        state_name(decision.state).c_str(), decision.reason_code.c_str());
    }
  }

  if (emit_diag) {
    publish_diagnostics(decision, now_s);
  }
}

void VelocityGuardNode::publish_diagnostics(const GuardDecision & d, double now_steady_s)
{
  (void)now_steady_s;
  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = this->now();
  diagnostic_msgs::msg::DiagnosticStatus st;
  st.name = "amr_safety/velocity_guard";
  st.hardware_id = "atlas_amr_sim";
  if (d.state == GuardState::NORMAL || d.state == GuardState::IDLE_CMD_TIMEOUT) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  } else if (d.state == GuardState::FAULT || d.state == GuardState::ESTOP_LATCHED) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  } else {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  }
  st.message = state_name(d.state) + ": " + d.reason_code;

  auto kv = [](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = k;
      item.value = v;
      return item;
    };
  auto fmt = [](double v) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(4) << v;
      return oss.str();
    };

  st.values.push_back(kv("state", state_name(d.state)));
  st.values.push_back(kv("reason_code", d.reason_code));
  st.values.push_back(kv("scan_age_ms", fmt(d.scan_age_ms)));
  st.values.push_back(kv("cmd_age_ms", fmt(d.cmd_age_ms)));
  st.values.push_back(kv("min_valid_range_m", fmt(d.min_valid_range_m)));
  st.values.push_back(kv("min_swept_clearance_m", fmt(d.min_swept_clearance_m)));
  st.values.push_back(kv("invalid_beams", std::to_string(d.invalid_beams)));
  st.values.push_back(kv("output_vx", fmt(d.output_vx)));
  st.values.push_back(kv("output_wz", fmt(d.output_wz)));
  st.values.push_back(kv("clamped", d.clamped ? "true" : "false"));
  arr.status.push_back(st);
  diag_pub_->publish(arr);
}

void VelocityGuardNode::publish_zero_cmd()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_) {
      return;
    }
    shutting_down_ = true;
  }
  if (control_timer_) {
    control_timer_->cancel();
  }
  if (cmd_pub_ && this->get_node_base_interface()->get_context()->is_valid()) {
    geometry_msgs::msg::Twist zero;
    cmd_pub_->publish(zero);
    RCLCPP_INFO(this->get_logger(), "Published shutdown zero /cmd_vel");
  }
}

}  // namespace amr_safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<amr_safety::VelocityGuardNode>();
  auto ctx = node->get_node_base_interface()->get_context();
  ctx->add_pre_shutdown_callback([node]() {node->publish_zero_cmd();});
  rclcpp::spin(node);
  node->publish_zero_cmd();
  rclcpp::shutdown();
  return 0;
}
