#pragma once

#include <rclcpp/qos.hpp>

namespace fastlio2
{

inline rclcpp::QoS makeVisualizationCloudQos()
{
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.reliable();
    qos.durability_volatile();
    return qos;
}

} // namespace fastlio2
