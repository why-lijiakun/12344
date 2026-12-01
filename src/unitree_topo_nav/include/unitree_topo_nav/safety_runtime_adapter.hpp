#ifndef UNITREE_TOPO_NAV__SAFETY_RUNTIME_ADAPTER_HPP_
#define UNITREE_TOPO_NAV__SAFETY_RUNTIME_ADAPTER_HPP_

#include <string>

#include "rclcpp/time.hpp"
#include "unitree_nav_safety/safety_coordinator.hpp"
#include "unitree_topo_nav/localization_quality_adapter.hpp"
#include "unitree_topo_nav/navigation_session.hpp"
#include "unitree_topo_nav/obstacle_cloud_adapter.hpp"
#include "unitree_navigation_msgs/msg/navigation_safety_status.hpp"
#include "unitree_navigation_msgs/msg/safety_event.hpp"

namespace unitree_topo_nav
{

std::uint8_t toNavigationSafetyEvidenceState(unitree_nav_safety::EvidenceState state);
std::uint8_t toNavigationSafetyGlobalState(unitree_nav_safety::SafetyState state);
std::uint8_t toNavigationSafetyPhase(unitree_nav_safety::StopObservationPhase phase);

struct SafetyRuntimeContext
{
  std::uint64_t route_id{0U};
  std::uint32_t segment_index{0U};
  bool pose_ready{false};
  std::string pose_message;
};

unitree_nav_safety::SafetyCoordinatorInput makeSafetyCoordinatorInput(
  const SafetyRuntimeContext & context,
  const LocalizationQualityRuntimeDecision & quality,
  const ObstacleRuntimeDecision & obstacle,
  const NavigationSessionTickOutput & session);

unitree_navigation_msgs::msg::NavigationSafetyStatus toNavigationSafetyStatusMsg(
  const unitree_nav_safety::SafetyStatusSnapshot & status,
  const rclcpp::Time & stamp,
  const std::string & frame_id);

unitree_navigation_msgs::msg::SafetyEvent toSafetyEventMsg(
  const unitree_nav_safety::SafetyEventRecord & event,
  const rclcpp::Time & stamp,
  const std::string & frame_id);

}  // namespace unitree_topo_nav

#endif  // UNITREE_TOPO_NAV__SAFETY_RUNTIME_ADAPTER_HPP_
