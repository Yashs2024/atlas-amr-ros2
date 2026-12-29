#ifndef AMR_SAFETY__VELOCITY_GUARD_NODE_HPP_
#define AMR_SAFETY__VELOCITY_GUARD_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "amr_safety/guard_logic.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace amr_safety
{

class VelocityGuardNode : public rclcpp::Node
{
public:
  explicit VelocityGuardNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~VelocityGuardNode() override;

  void publish_zero_cmd();

private:
  GuardConfig load_and_validate_config();
  void on_cmd(const geometry_msgs::msg::Twist::SharedPtr msg);
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void on_estop(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    std::shared_ptr<std_srvs::srv::SetBool::Response> res);
  void on_reset(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void on_control_timer();
  void publish_diagnostics(const GuardDecision & d, double now_steady_s);

  static double steady_now_s();
  static std::string state_name(GuardState s);

  double control_rate_hz_{20.0};
  double diagnostics_rate_hz_{2.0};

  std::mutex mutex_;
  GuardLogic logic_;
  ScanInput latest_scan_;
  CmdInput latest_cmd_;
  uint64_t scan_seq_{0};
  GuardState last_state_{GuardState::STARTUP_HOLD};
  bool has_published_state_{false};
  double last_diag_steady_s_{-1e9};
  bool shutting_down_{false};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr estop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace amr_safety

#endif  // AMR_SAFETY__VELOCITY_GUARD_NODE_HPP_
