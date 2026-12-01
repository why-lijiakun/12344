#include <cstdint>
#include <type_traits>

#include <gtest/gtest.h>

#include "unitree_navigation_msgs/action/navigate_to_node.hpp"
#include "unitree_navigation_msgs/msg/localization_quality.hpp"
#include "unitree_navigation_msgs/msg/navigation_safety_status.hpp"
#include "unitree_navigation_msgs/msg/route_context.hpp"
#include "unitree_navigation_msgs/msg/safety_event.hpp"
#include "unitree_navigation_msgs/msg/velocity_proposal.hpp"

namespace
{

using LocalizationQuality = unitree_navigation_msgs::msg::LocalizationQuality;
using NavigationSafetyStatus = unitree_navigation_msgs::msg::NavigationSafetyStatus;
using RouteContext = unitree_navigation_msgs::msg::RouteContext;
using SafetyEvent = unitree_navigation_msgs::msg::SafetyEvent;
using VelocityProposal = unitree_navigation_msgs::msg::VelocityProposal;
using NavigateToNode = unitree_navigation_msgs::action::NavigateToNode;

static_assert(std::is_default_constructible<LocalizationQuality>::value, "message must be constructible");
static_assert(std::is_default_constructible<NavigationSafetyStatus>::value, "message must be constructible");
static_assert(std::is_default_constructible<RouteContext>::value, "message must be constructible");
static_assert(std::is_default_constructible<SafetyEvent>::value, "message must be constructible");
static_assert(std::is_default_constructible<VelocityProposal>::value, "message must be constructible");
static_assert(std::is_default_constructible<NavigateToNode::Goal>::value, "action goal must be constructible");
static_assert(std::is_default_constructible<NavigateToNode::Result>::value, "action result must be constructible");
static_assert(std::is_default_constructible<NavigateToNode::Feedback>::value, "action feedback must be constructible");

static_assert(LocalizationQuality::MODE_RELOCALIZE == 0U, "relocalize mode wire value changed");
static_assert(LocalizationQuality::MODE_TRACKING == 1U, "tracking mode wire value changed");
static_assert(LocalizationQuality::STATE_UNKNOWN == 0U, "unknown quality state wire value changed");
static_assert(LocalizationQuality::STATE_HEALTHY == 1U, "healthy quality state wire value changed");
static_assert(LocalizationQuality::STATE_SUSPECT == 2U, "suspect quality state wire value changed");
static_assert(LocalizationQuality::STATE_LOST == 3U, "lost quality state wire value changed");

static_assert(RouteContext::FOLLOW_TOPO_EDGE == 0U, "topology-following mode wire value changed");
static_assert(RouteContext::LOCAL_AVOIDANCE_ACTIVE == 1U, "local-avoidance mode wire value changed");
static_assert(RouteContext::RETURNING_TO_TOPO_EDGE == 2U, "return-to-edge mode wire value changed");

static_assert(NavigationSafetyStatus::GLOBAL_STATE_NORMAL == 0U, "normal state wire value changed");
static_assert(
  NavigationSafetyStatus::GLOBAL_STATE_PROTECTIVE_STOP == 1U,
  "protective-stop state wire value changed");
static_assert(
  NavigationSafetyStatus::GLOBAL_STATE_FAULT_LOCKED == 2U,
  "fault-locked state wire value changed");
static_assert(
  NavigationSafetyStatus::GLOBAL_STATE_RECOVERING == 3U,
  "recovering state wire value changed");

static_assert(NavigationSafetyStatus::PHASE_INACTIVE == 0U, "inactive phase wire value changed");
static_assert(
  NavigationSafetyStatus::PHASE_STOP_OBSERVE == 1U,
  "stop-observe phase wire value changed");
static_assert(
  NavigationSafetyStatus::PHASE_RECOVERY_CHECK == 2U,
  "recovery-check phase wire value changed");

static_assert(NavigationSafetyStatus::EVIDENCE_UNKNOWN == 0U, "unknown evidence wire value changed");
static_assert(NavigationSafetyStatus::EVIDENCE_HEALTHY == 1U, "healthy evidence wire value changed");
static_assert(NavigationSafetyStatus::EVIDENCE_WARNING == 2U, "warning evidence wire value changed");
static_assert(NavigationSafetyStatus::EVIDENCE_SUSPECT == 3U, "suspect evidence wire value changed");
static_assert(
  NavigationSafetyStatus::EVIDENCE_HARD_FAULT == 4U,
  "hard-fault evidence wire value changed");
static_assert(NavigationSafetyStatus::EVIDENCE_STALE == 5U, "stale evidence wire value changed");

TEST(GeneratedInterfaces, DefaultValuesAreSafeAndEmpty)
{
  const LocalizationQuality quality;
  const NavigationSafetyStatus status;
  const SafetyEvent event;
  const RouteContext route;
  const VelocityProposal proposal;
  const NavigateToNode::Goal goal;
  const NavigateToNode::Result result;
  const NavigateToNode::Feedback feedback;

  EXPECT_EQ(quality.sequence, 0U);
  EXPECT_FALSE(quality.accepted);
  EXPECT_EQ(status.event_id, 0U);
  EXPECT_DOUBLE_EQ(status.speed_scale, 0.0);
  EXPECT_EQ(event.quality_sequence, 0U);
  EXPECT_EQ(route.route_id, 0U);
  EXPECT_EQ(route.segment_index, 0U);
  EXPECT_FALSE(route.final_segment);
  EXPECT_EQ(proposal.route_id, 0U);
  EXPECT_EQ(proposal.segment_index, 0U);
  EXPECT_FALSE(proposal.valid);
  EXPECT_TRUE(goal.target_node.empty());
  EXPECT_FALSE(goal.loop);
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(feedback.state.empty());
}

}  // namespace
