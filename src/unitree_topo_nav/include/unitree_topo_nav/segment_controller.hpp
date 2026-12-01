#pragma once

#include "unitree_topo_nav/topology_types.hpp"

namespace unitree_topo_nav
{

struct VelocityCommand
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct SegmentControllerConfig
{
  double kp_x{0.8};
  double kp_y{0.8};
  double kp_yaw{1.5};
  double max_vx{0.35};
  double max_vy{0.2};
  double max_wz{0.5};
  double min_vx{0.0};
  double min_wz{0.0};  // 仅用于到点位置/朝向精调，沿边纠偏不施加角速度下限。
  double min_vy{0.0};
  double heading_align_tolerance{0.8};
  double max_line_heading_correction{0.6};
  bool allow_reverse{false};
  bool allow_strafe{false};
};

class SegmentController
{
 public:
  explicit SegmentController(SegmentControllerConfig config);

  VelocityCommand computeCommand(const Pose2D & current, const Pose2D & target) const;
  VelocityCommand computeLineCommand(
    const Pose2D & current,
    const Pose2D & segment_start,
    const Pose2D & target) const;
  VelocityCommand computeFinalPositionCommand(const Pose2D & current, const Pose2D & target) const;
  VelocityCommand computeYawCommand(const Pose2D & current, const Pose2D & target) const;

 private:
  VelocityCommand computePositionCommand(
    const Pose2D & current, const Pose2D & target, double min_wz) const;
  VelocityCommand computeForwardHeadingCommand(
    const Pose2D & current,
    double desired_heading,
    double distance_for_vx) const;

  SegmentControllerConfig config_;
};

double normalizeAngle(double angle);

}  // namespace unitree_topo_nav
