#include "unitree_topo_nav/pose_provider.hpp"

#include <cmath>
#include <exception>
#include <sstream>
#include <utility>

#include "tf2/exceptions.h"
#include "tf2_ros/buffer_interface.h"

namespace unitree_topo_nav
{
namespace
{

bool isValidConfiguration(
  const PoseProviderFrames & frames,
  const PoseProviderConfig & config,
  const TransformLookup & lookup)
{
  return !frames.map_frame.empty() && !frames.odom_frame.empty() &&
         !frames.body_frame.empty() && frames.map_frame != frames.odom_frame &&
         frames.map_frame != frames.body_frame && frames.odom_frame != frames.body_frame &&
         std::isfinite(config.lookup_timeout_sec) && config.lookup_timeout_sec > 0.0 &&
         std::isfinite(config.source_stale_timeout_sec) &&
         config.source_stale_timeout_sec > 0.0 &&
         std::isfinite(config.source_future_tolerance_sec) &&
         config.source_future_tolerance_sec >= 0.0 && static_cast<bool>(lookup);
}

bool isValidStamp(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec >= 0 && stamp.nanosec < 1000000000U;
}

double stampSeconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

bool sameStamp(
  const builtin_interfaces::msg::Time & first,
  const builtin_interfaces::msg::Time & second)
{
  return first.sec == second.sec && first.nanosec == second.nanosec;
}

bool transformToPlanarPose(
  const geometry_msgs::msg::TransformStamped & transform,
  const std::string & expected_target,
  const std::string & expected_source,
  unitree_nav_safety::PlanarPose & pose)
{
  if (transform.header.frame_id != expected_target ||
    transform.child_frame_id != expected_source || !isValidStamp(transform.header.stamp))
  {
    return false;
  }

  const auto & translation = transform.transform.translation;
  const auto & rotation = transform.transform.rotation;
  if (!std::isfinite(translation.x) || !std::isfinite(translation.y) ||
    !std::isfinite(translation.z) || !std::isfinite(rotation.x) ||
    !std::isfinite(rotation.y) || !std::isfinite(rotation.z) ||
    !std::isfinite(rotation.w))
  {
    return false;
  }

  const double norm = std::sqrt(
    rotation.x * rotation.x + rotation.y * rotation.y +
    rotation.z * rotation.z + rotation.w * rotation.w);
  if (!std::isfinite(norm) || norm <= 1e-12) {
    return false;
  }

  const double x = rotation.x / norm;
  const double y = rotation.y / norm;
  const double z = rotation.z / norm;
  const double w = rotation.w / norm;
  const double yaw = std::atan2(
    2.0 * (w * z + x * y),
    1.0 - 2.0 * (y * y + z * z));
  if (!std::isfinite(yaw)) {
    return false;
  }

  pose = {translation.x, translation.y, yaw};
  return true;
}

PoseProviderResult failure(PoseProviderState state, std::string message)
{
  PoseProviderResult result;
  result.state = state;
  result.message = std::move(message);
  return result;
}

}  // namespace

PoseProvider::PoseProvider(
  tf2_ros::BufferInterface & buffer,
  PoseProviderFrames frames,
  PoseProviderConfig config,
  SourceClock source_clock)
: PoseProvider(
    std::move(frames), std::move(config),
    [&buffer](
      const std::string & target,
      const std::string & source,
      const tf2::TimePoint & time,
      const tf2::Duration & timeout)
    {
      return buffer.lookupTransform(target, source, time, timeout);
    },
    std::move(source_clock))
{
}

PoseProvider::PoseProvider(
  PoseProviderFrames frames,
  PoseProviderConfig config,
  TransformLookup lookup,
  SourceClock source_clock)
: frames_(std::move(frames)), config_(std::move(config)), lookup_(std::move(lookup)),
  source_clock_(std::move(source_clock))
{
  configuration_valid_ = isValidConfiguration(frames_, config_, lookup_);
}

std::unique_ptr<PoseProvider> PoseProvider::createForTest(
  PoseProviderFrames frames,
  PoseProviderConfig config,
  TransformLookup lookup,
  SourceClock source_clock)
{
  return std::unique_ptr<PoseProvider>(
    new PoseProvider(
      std::move(frames), std::move(config), std::move(lookup),
      std::move(source_clock)));
}

PoseProviderResult PoseProvider::sample(double steady_now_sec)
{
  if (!source_clock_) {
    return failure(
      PoseProviderState::kInvalidConfiguration,
      "pose provider has no source clock");
  }
  return sampleWithClock(steady_now_sec, source_clock_);
}

PoseProviderResult PoseProvider::sample(double source_now_sec, double steady_now_sec)
{
  return sampleWithClock(
    steady_now_sec, [source_now_sec]() {return source_now_sec;});
}

PoseProviderResult PoseProvider::sampleWithClock(
  double steady_now_sec,
  const SourceClock & source_clock)
{
  if (!configuration_valid_) {
    return failure(PoseProviderState::kInvalidConfiguration, "invalid pose provider configuration");
  }
  if (!source_clock || !std::isfinite(steady_now_sec) || steady_now_sec < 0.0) {
    return failure(PoseProviderState::kInvalidTime, "invalid pose provider clock sample");
  }
  if (call_steady_initialized_ && steady_now_sec < last_call_steady_stamp_sec_) {
    return failure(PoseProviderState::kSteadyRollback, "steady clock moved backwards");
  }
  call_steady_initialized_ = true;
  last_call_steady_stamp_sec_ = steady_now_sec;

  geometry_msgs::msg::TransformStamped map_body_transform;
  geometry_msgs::msg::TransformStamped odom_body_transform;
  try {
    const auto timeout = tf2::durationFromSec(config_.lookup_timeout_sec);
    map_body_transform = lookup_(
      frames_.map_frame, frames_.body_frame, tf2::TimePointZero, timeout);

    unitree_nav_safety::PlanarPose unused_map_pose;
    if (!transformToPlanarPose(
        map_body_transform, frames_.map_frame, frames_.body_frame, unused_map_pose))
    {
      return failure(PoseProviderState::kInvalidTransform, "invalid map->body transform");
    }

    odom_body_transform = lookup_(
      frames_.odom_frame, frames_.body_frame,
      tf2_ros::fromMsg(map_body_transform.header.stamp), timeout);
  } catch (const tf2::TransformException & error) {
    return failure(PoseProviderState::kLookupFailure, error.what());
  } catch (const std::exception & error) {
    return failure(PoseProviderState::kLookupFailure, error.what());
  }

  CoherentPoseSample sample;
  if (!transformToPlanarPose(
      map_body_transform, frames_.map_frame, frames_.body_frame, sample.map_body) ||
    !transformToPlanarPose(
      odom_body_transform, frames_.odom_frame, frames_.body_frame, sample.odom_body))
  {
    return failure(PoseProviderState::kInvalidTransform, "invalid coherent TF transform pair");
  }
  sample.map_body_z = map_body_transform.transform.translation.z;
  if (!sameStamp(map_body_transform.header.stamp, odom_body_transform.header.stamp)) {
    return failure(
      PoseProviderState::kIncoherentTransform,
      "odom->body transform was not sampled at the frozen map->body stamp");
  }

  double source_now_sec = 0.0;
  try {
    source_now_sec = source_clock();
  } catch (const std::exception & error) {
    return failure(
      PoseProviderState::kInvalidTime,
      std::string("source clock failed: ") + error.what());
  } catch (...) {
    return failure(PoseProviderState::kInvalidTime, "source clock failed");
  }
  if (!std::isfinite(source_now_sec) || source_now_sec < 0.0) {
    return failure(PoseProviderState::kInvalidTime, "invalid pose provider source clock sample");
  }

  sample.source_stamp_sec = stampSeconds(map_body_transform.header.stamp);
  if (sample.source_stamp_sec <= 0.0 ||
    sample.source_stamp_sec > source_now_sec + config_.source_future_tolerance_sec)
  {
    std::ostringstream message;
    message << "map->body source stamp is invalid or beyond future tolerance: stamp="
            << sample.source_stamp_sec << ", now=" << source_now_sec
            << ", tolerance=" << config_.source_future_tolerance_sec;
    return failure(PoseProviderState::kInvalidTime, message.str());
  }
  if (source_now_sec - sample.source_stamp_sec > config_.source_stale_timeout_sec) {
    return failure(PoseProviderState::kSourceStale, "map->body source stamp is stale");
  }
  if (source_initialized_ && sample.source_stamp_sec < last_source_stamp_sec_) {
    return failure(PoseProviderState::kSourceRollback, "map->body source stamp rolled back");
  }

  sample.steady_stamp_sec = steady_now_sec;
  sample.unique_source_sample =
    !source_initialized_ || sample.source_stamp_sec > last_source_stamp_sec_;

  if (!sample.unique_source_sample) {
    if (steady_now_sec - last_unique_steady_stamp_sec_ >
      config_.source_stale_timeout_sec)
    {
      return failure(PoseProviderState::kSourceStale, "duplicate TF sample exceeded freshness");
    }
  } else {
    if (source_initialized_ && steady_now_sec <= last_unique_steady_stamp_sec_) {
      return failure(
        PoseProviderState::kSteadyRollback,
        "new TF source sample did not advance steady time");
    }
    source_initialized_ = true;
    last_source_stamp_sec_ = sample.source_stamp_sec;
    last_unique_steady_stamp_sec_ = steady_now_sec;
  }

  PoseProviderResult result;
  result.state = PoseProviderState::kReady;
  result.sample = sample;
  return result;
}

}  // namespace unitree_topo_nav
