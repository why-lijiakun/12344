#pragma once

#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/qos.hpp"
#include "unitree_navigation_msgs/msg/localization_quality.hpp"

#include "localizer/alignment_quality_policy.hpp"

namespace localizer
{

rclcpp::QoS localizationQualityQos();

unitree_navigation_msgs::msg::LocalizationQuality buildLocalizationQualityMessage(
  const AlignmentQualitySnapshot & quality,
  const builtin_interfaces::msg::Time & input_stamp,
  const builtin_interfaces::msg::Time & report_stamp,
  const std::string & frame_id);

}  // namespace localizer
