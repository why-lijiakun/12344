#include "localizer/localization_quality_publisher.hpp"

namespace localizer
{

rclcpp::QoS localizationQualityQos()
{
  rclcpp::QoS qos(rclcpp::KeepLast(10));
  qos.reliable();
  return qos;
}

unitree_navigation_msgs::msg::LocalizationQuality buildLocalizationQualityMessage(
  const AlignmentQualitySnapshot & quality,
  const builtin_interfaces::msg::Time & input_stamp,
  const builtin_interfaces::msg::Time & report_stamp,
  const std::string & frame_id)
{
  using QualityMessage = unitree_navigation_msgs::msg::LocalizationQuality;
  QualityMessage message;
  message.header.stamp = input_stamp;
  message.header.frame_id = frame_id;
  message.report_stamp = report_stamp;
  message.sequence = quality.sequence;
  message.mode = quality.mode == AlignmentMode::kRelocalize ?
    QualityMessage::MODE_RELOCALIZE : QualityMessage::MODE_TRACKING;

  switch (quality.health.state) {
    case TrackingState::kHealthy:
      message.state = QualityMessage::STATE_HEALTHY;
      break;
    case TrackingState::kSuspect:
      message.state = QualityMessage::STATE_SUSPECT;
      break;
    case TrackingState::kLost:
      message.state = QualityMessage::STATE_LOST;
      break;
    case TrackingState::kUnknown:
    default:
      message.state = QualityMessage::STATE_UNKNOWN;
      break;
  }

  message.accepted = quality.observation.accepted;
  message.rough_converged = quality.observation.rough_converged;
  message.refine_converged = quality.observation.refine_converged;
  message.rough_score = quality.observation.rough_score;
  message.refine_score = quality.observation.refine_score;
  message.input_points = quality.observation.input_points;
  message.correction_xy = quality.observation.correction_xy;
  message.correction_yaw = quality.observation.correction_yaw;
  message.consecutive_failures = quality.health.consecutive_failures;
  message.consecutive_successes = quality.health.consecutive_successes;
  message.reason = quality.observation.reason;
  return message;
}

}  // namespace localizer
