#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "unitree_navigation_msgs/msg/localization_quality.hpp"
#include "unitree_navigation_msgs/msg/navigation_safety_status.hpp"
#include "unitree_navigation_msgs/msg/route_context.hpp"

#include "unitree_nav_safety/supervisor_gate.hpp"

namespace unitree_nav_safety
{
namespace
{

using unitree_navigation_msgs::msg::LocalizationQuality;
using unitree_navigation_msgs::msg::NavigationSafetyStatus;
using unitree_navigation_msgs::msg::RouteContext;

EvidenceState evidenceStateFromMsg(std::uint8_t state)
{
  switch (state) {
    case NavigationSafetyStatus::EVIDENCE_HEALTHY:
      return EvidenceState::kHealthy;
    case NavigationSafetyStatus::EVIDENCE_WARNING:
      return EvidenceState::kWarning;
    case NavigationSafetyStatus::EVIDENCE_SUSPECT:
      return EvidenceState::kSuspect;
    case NavigationSafetyStatus::EVIDENCE_HARD_FAULT:
      return EvidenceState::kHardFault;
    case NavigationSafetyStatus::EVIDENCE_STALE:
      return EvidenceState::kStale;
    case NavigationSafetyStatus::EVIDENCE_UNKNOWN:
    default:
      return EvidenceState::kUnknown;
  }
}

SafetyState safetyStateFromMsg(std::uint8_t state)
{
  switch (state) {
    case NavigationSafetyStatus::GLOBAL_STATE_NORMAL:
      return SafetyState::kNormal;
    case NavigationSafetyStatus::GLOBAL_STATE_PROTECTIVE_STOP:
      return SafetyState::kProtectiveStop;
    case NavigationSafetyStatus::GLOBAL_STATE_FAULT_LOCKED:
      return SafetyState::kFaultLocked;
    case NavigationSafetyStatus::GLOBAL_STATE_RECOVERING:
      return SafetyState::kRecovering;
    default:
      return SafetyState::kFaultLocked;
  }
}

StopObservationPhase phaseFromMsg(std::uint8_t phase)
{
  switch (phase) {
    case NavigationSafetyStatus::PHASE_INACTIVE:
      return StopObservationPhase::kInactive;
    case NavigationSafetyStatus::PHASE_STOP_OBSERVE:
      return StopObservationPhase::kObserve;
    case NavigationSafetyStatus::PHASE_RECOVERY_CHECK:
      return StopObservationPhase::kRecoveryCheck;
    default:
      return StopObservationPhase::kInactive;
  }
}

EvidenceState qualityStateFromMsg(std::uint8_t state)
{
  switch (state) {
    case LocalizationQuality::STATE_HEALTHY:
      return EvidenceState::kHealthy;
    case LocalizationQuality::STATE_SUSPECT:
      return EvidenceState::kSuspect;
    case LocalizationQuality::STATE_LOST:
      return EvidenceState::kHardFault;
    case LocalizationQuality::STATE_UNKNOWN:
    default:
      return EvidenceState::kUnknown;
  }
}

geometry_msgs::msg::Twist toTwist(const VelocityCommand & command)
{
  geometry_msgs::msg::Twist msg;
  msg.linear.x = command.vx;
  msg.linear.y = command.vy;
  msg.angular.z = command.wz;
  return msg;
}

double steadyNowSeconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

class NavSafetySupervisor : public rclcpp::Node
{
public:
  NavSafetySupervisor()
  : Node("nav_safety_supervisor"), gate_(makeGateConfig())
  {
    const auto cmd_vel_nav_topic = this->declare_parameter<std::string>(
      "cmd_vel_nav_topic", "/cmd_vel_nav");
    const auto cmd_vel_topic = this->declare_parameter<std::string>(
      "cmd_vel_topic", "/cmd_vel");
    const auto safety_status_topic = this->declare_parameter<std::string>(
      "safety_status_topic", "/topo_nav/safety_status");
    const auto route_context_topic = this->declare_parameter<std::string>(
      "route_context_topic", "/topo_nav/route_context");
    const auto localization_quality_topic = this->declare_parameter<std::string>(
      "localization_quality_topic", "/localizer/quality");
    const double control_rate_hz = this->declare_parameter<double>("control_rate_hz", 20.0);

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_nav_topic, 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {commandCallback(*msg);});
    safety_sub_ = this->create_subscription<NavigationSafetyStatus>(
      safety_status_topic, 10,
      [this](const NavigationSafetyStatus::SharedPtr msg) {safetyCallback(*msg);});
    route_sub_ = this->create_subscription<RouteContext>(
      route_context_topic, 10,
      [this](const RouteContext::SharedPtr msg) {routeCallback(*msg);});
    quality_sub_ = this->create_subscription<LocalizationQuality>(
      localization_quality_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      [this](const LocalizationQuality::SharedPtr msg) {qualityCallback(*msg);});

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_hz));
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() {timerCallback();});

    RCLCPP_INFO(
      this->get_logger(),
      "nav_safety_supervisor started, input=%s, output=%s",
      cmd_vel_nav_topic.c_str(), cmd_vel_topic.c_str());
  }

private:
  SupervisorGateConfig makeGateConfig()
  {
    SupervisorGateConfig config;
    config.command_stale_timeout_sec = this->declare_parameter<double>(
      "command_stale_timeout_sec", config.command_stale_timeout_sec);
    config.safety_status_stale_timeout_sec = this->declare_parameter<double>(
      "safety_status_stale_timeout_sec", config.safety_status_stale_timeout_sec);
    config.route_context_stale_timeout_sec = this->declare_parameter<double>(
      "route_context_stale_timeout_sec", config.route_context_stale_timeout_sec);
    config.quality_stale_timeout_sec = this->declare_parameter<double>(
      "quality_stale_timeout_sec", config.quality_stale_timeout_sec);
    return config;
  }

  void commandCallback(const geometry_msgs::msg::Twist & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    input_.command.received = true;
    input_.command.steady_stamp_sec = steadyNowSeconds();
    input_.command.command.vx = msg.linear.x;
    input_.command.command.vy = msg.linear.y;
    input_.command.command.wz = msg.angular.z;
  }

  void safetyCallback(const NavigationSafetyStatus & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    input_.safety.received = true;
    input_.safety.steady_stamp_sec = steadyNowSeconds();
    input_.safety.event_id = msg.event_id;
    input_.safety.route_id = msg.route_id;
    input_.safety.segment_index = msg.segment_index;
    input_.safety.global_state = safetyStateFromMsg(msg.global_state);
    input_.safety.internal_phase = phaseFromMsg(msg.internal_phase);
    input_.safety.q_state = evidenceStateFromMsg(msg.q_state);
    input_.safety.c_state = evidenceStateFromMsg(msg.c_state);
    input_.safety.g_state = evidenceStateFromMsg(msg.g_state);
    input_.safety.p_state = evidenceStateFromMsg(msg.p_state);
    input_.safety.o_state = evidenceStateFromMsg(msg.o_state);
    input_.safety.h_state = evidenceStateFromMsg(msg.h_state);
    input_.safety.fault_code = msg.fault_code;
    input_.safety.reason = msg.reason;
  }

  void routeCallback(const RouteContext & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    input_.route.received = true;
    input_.route.steady_stamp_sec = steadyNowSeconds();
    input_.route.route_id = msg.route_id;
    input_.route.segment_index = msg.segment_index;
  }

  void qualityCallback(const LocalizationQuality & msg)
  {
    if (msg.mode != LocalizationQuality::MODE_TRACKING) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    input_.quality.received = true;
    input_.quality.steady_stamp_sec = steadyNowSeconds();
    input_.quality.sequence = msg.sequence;
    input_.quality.state = qualityStateFromMsg(msg.state);
  }

  void timerCallback()
  {
    SupervisorGateInput input;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      input = input_;
    }
    input.now_sec = steadyNowSeconds();
    const auto decision = gate_.evaluate(input);
    cmd_pub_->publish(toTwist(decision.command));
    if (!decision.command_allowed && decision.fault_code != last_fault_code_) {
      last_fault_code_ = decision.fault_code;
      RCLCPP_WARN(
        this->get_logger(), "supervisor zero command: %s (%s)",
        decision.fault_code.c_str(), decision.reason.c_str());
    }
    if (decision.command_allowed) {
      last_fault_code_.clear();
    }
  }

  mutable std::mutex mutex_;
  SupervisorGate gate_;
  SupervisorGateInput input_;
  std::string last_fault_code_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<NavigationSafetyStatus>::SharedPtr safety_sub_;
  rclcpp::Subscription<RouteContext>::SharedPtr route_sub_;
  rclcpp::Subscription<LocalizationQuality>::SharedPtr quality_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace unitree_nav_safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<unitree_nav_safety::NavSafetySupervisor>());
  rclcpp::shutdown();
  return 0;
}
