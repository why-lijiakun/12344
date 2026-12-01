#pragma once

namespace localizer
{

struct InitialPoseRequest
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
};

struct LiveLocalPose
{
  double z{0.0};
  double roll{0.0};
  double pitch{0.0};
};

inline InitialPoseRequest normalizeInitialPose(
  const InitialPoseRequest & request,
  const LiveLocalPose & live_pose,
  bool preserve_live_z_roll_pitch,
  bool use_request_z = false,
  bool use_request_roll_pitch = false)
{
  auto result = request;
  if (!use_request_z) {
    result.z = live_pose.z;
  }
  if (preserve_live_z_roll_pitch && !use_request_roll_pitch) {
    result.roll = live_pose.roll;
    result.pitch = live_pose.pitch;
  }
  return result;
}

}  // namespace localizer
