#include "tetra_lio_sam/map_odom_math.hpp"

#include <cmath>

#include "tf2/LinearMath/Quaternion.h"

namespace tetra_lio_sam
{

Pose2D composePose(const Pose2D & parent_from_middle, const Pose2D & middle_from_child)
{
  const double cos_yaw = std::cos(parent_from_middle.yaw);
  const double sin_yaw = std::sin(parent_from_middle.yaw);
  Pose2D composed;
  composed.x = parent_from_middle.x + cos_yaw * middle_from_child.x - sin_yaw * middle_from_child.y;
  composed.y = parent_from_middle.y + sin_yaw * middle_from_child.x + cos_yaw * middle_from_child.y;
  composed.yaw = std::remainder(parent_from_middle.yaw + middle_from_child.yaw, 2.0 * M_PI);
  return composed;
}

Pose2D invertPose(const Pose2D & pose)
{
  const double cos_yaw = std::cos(pose.yaw);
  const double sin_yaw = std::sin(pose.yaw);
  Pose2D inverse;
  inverse.x = -(cos_yaw * pose.x + sin_yaw * pose.y);
  inverse.y = -(-sin_yaw * pose.x + cos_yaw * pose.y);
  inverse.yaw = std::remainder(-pose.yaw, 2.0 * M_PI);
  return inverse;
}

Pose2D projectToPlane(const tf2::Transform & pose)
{
  const tf2::Vector3 forward_axis = pose.getBasis().getColumn(0);
  Pose2D planar;
  planar.x = pose.getOrigin().x();
  planar.y = pose.getOrigin().y();
  planar.yaw = std::atan2(forward_axis.y(), forward_axis.x());
  return planar;
}

Pose2D computeMapToOdom(const Pose2D & map_from_base, const Pose2D & odom_from_base)
{
  return composePose(map_from_base, invertPose(odom_from_base));
}

void LioSamMapAnchor::anchor(const tf2::Transform & lio_from_base_at_start)
{
  if (anchored_) {return;}
  map_from_lio_ = invertPose(projectToPlane(lio_from_base_at_start));
  lio_origin_height_ = -lio_from_base_at_start.getOrigin().z();
  anchored_ = true;
}

Pose2D LioSamMapAnchor::mapFromBase(const tf2::Transform & lio_from_base) const
{
  return composePose(map_from_lio_, projectToPlane(lio_from_base));
}

tf2::Transform LioSamMapAnchor::mapFromLio() const
{
  tf2::Quaternion rotation;
  rotation.setRPY(0.0, 0.0, map_from_lio_.yaw);
  return tf2::Transform(rotation, tf2::Vector3(map_from_lio_.x, map_from_lio_.y, lio_origin_height_));
}

tf2::Transform lioFromBase(const tf2::Transform & lio_from_lidar, const tf2::Transform & lidar_from_base)
{
  return lio_from_lidar * lidar_from_base;
}

}  // namespace tetra_lio_sam
