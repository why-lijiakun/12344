#ifndef UNITREE_TOPO_NAV__POSE_PROVIDER_HPP_
#define UNITREE_TOPO_NAV__POSE_PROVIDER_HPP_

#include <functional>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/time.h"
#include "tf2_ros/buffer_interface.h"
#include "unitree_nav_safety/types.hpp"

namespace unitree_topo_nav
{

struct PoseProviderFrames
{
  std::string map_frame{"map"};
  std::string odom_frame{"odom"};
  std::string body_frame{"body"};
};

struct PoseProviderConfig
{
  double lookup_timeout_sec{0.20};
  double source_stale_timeout_sec{0.50};
  double source_future_tolerance_sec{0.05};
};

struct CoherentPoseSample
{
  unitree_nav_safety::PlanarPose map_body;
  double map_body_z{0.0};
  unitree_nav_safety::PlanarPose odom_body;
  double source_stamp_sec{0.0};
  double steady_stamp_sec{0.0};
  bool unique_source_sample{false};
};

enum class PoseProviderState
{
  kReady,
  kInvalidConfiguration,
  kInvalidTime,
  kLookupFailure,
  kInvalidTransform,
  kIncoherentTransform,
  kSourceStale,
  kSourceRollback,
  kSteadyRollback,
};

struct PoseProviderResult
{
  PoseProviderState state{PoseProviderState::kInvalidConfiguration};
  CoherentPoseSample sample;
  std::string message;

  bool ready() const
  {
    return state == PoseProviderState::kReady;
  }
};

using TransformLookup = std::function<geometry_msgs::msg::TransformStamped(
      const std::string &,
      const std::string &,
      const tf2::TimePoint &,
      const tf2::Duration &)>;
using SourceClock = std::function<double ()>;

class PoseProvider
{
public:
  PoseProvider(
    tf2_ros::BufferInterface & buffer,
    PoseProviderFrames frames,
    PoseProviderConfig config,
    SourceClock source_clock);

  static std::unique_ptr<PoseProvider> createForTest(
    PoseProviderFrames frames,
    PoseProviderConfig config,
    TransformLookup lookup,
    SourceClock source_clock = {});

  PoseProviderResult sample(double steady_now_sec);
  PoseProviderResult sample(double source_now_sec, double steady_now_sec);

private:
  PoseProvider(
    PoseProviderFrames frames,
    PoseProviderConfig config,
    TransformLookup lookup,
    SourceClock source_clock);

  PoseProviderResult sampleWithClock(
    double steady_now_sec,
    const SourceClock & source_clock);

  PoseProviderFrames frames_;
  PoseProviderConfig config_;
  TransformLookup lookup_;
  SourceClock source_clock_;
  bool configuration_valid_{false};
  bool call_steady_initialized_{false};
  double last_call_steady_stamp_sec_{0.0};
  bool source_initialized_{false};
  double last_source_stamp_sec_{0.0};
  double last_unique_steady_stamp_sec_{0.0};
};

}  // namespace unitree_topo_nav

#endif  // UNITREE_TOPO_NAV__POSE_PROVIDER_HPP_
