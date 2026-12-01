#include <gtest/gtest.h>

#include <cmath>

#include "tetra_lio_sam/map_odom_math.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace
{

using tetra_lio_sam::composePose;
using tetra_lio_sam::computeMapToOdom;
using tetra_lio_sam::invertPose;
using tetra_lio_sam::lioFromBase;
using tetra_lio_sam::LioSamMapAnchor;
using tetra_lio_sam::Pose2D;
using tetra_lio_sam::projectToPlane;

constexpr double TOLERANCE = 1e-9;

tf2::Transform makeTransform(double x, double y, double z, double roll, double pitch, double yaw)
{
  tf2::Quaternion rotation;
  rotation.setRPY(roll, pitch, yaw);
  return tf2::Transform(rotation, tf2::Vector3(x, y, z));
}

tf2::Transform planarTransform(const Pose2D & pose)
{
  return makeTransform(pose.x, pose.y, 0.0, 0.0, 0.0, pose.yaw);
}

void expectPoseNear(const Pose2D & actual, const Pose2D & expected, double tolerance = TOLERANCE)
{
  EXPECT_NEAR(actual.x, expected.x, tolerance);
  EXPECT_NEAR(actual.y, expected.y, tolerance);
  EXPECT_NEAR(std::remainder(actual.yaw - expected.yaw, 2.0 * M_PI), 0.0, tolerance);
}

// MH URDF: base_footprint→base_link z 0.085, base_link→livox_frame (-0.0915, 0, 0.404)
const tf2::Transform BASE_FROM_LIDAR = makeTransform(-0.0915, 0.0, 0.489, 0.0, 0.0, 0.0);

}  // namespace

TEST(MapOdomMath, ComposeAndInvertAreConsistent)
{
  const Pose2D pose{1.0, -2.0, 2.5};
  expectPoseNear(composePose(pose, invertPose(pose)), Pose2D{});
  expectPoseNear(composePose(invertPose(pose), pose), Pose2D{});
  // 앞으로 1 m 간 뒤 왼쪽으로 90° 돌고 다시 앞으로 1 m
  expectPoseNear(composePose(Pose2D{1.0, 0.0, M_PI / 2}, Pose2D{1.0, 0.0, 0.0}), Pose2D{1.0, 1.0, M_PI / 2});
}

TEST(MapOdomMath, ProjectToPlaneKeepsHeadingUnderRollAndPitch)
{
  const Pose2D planar = projectToPlane(makeTransform(3.0, 4.0, 1.2, 0.05, -0.08, 0.7));
  EXPECT_NEAR(planar.x, 3.0, TOLERANCE);
  EXPECT_NEAR(planar.y, 4.0, TOLERANCE);
  // 작은 기울기에서는 x 축 투영 방향이 yaw 와 거의 같다 (차이는 roll·pitch 곱 차수)
  EXPECT_NEAR(planar.yaw, 0.7, 0.01);
}

TEST(MapOdomMath, MapToOdomMakesOdomPlusMapToOdomEqualTheSlamPose)
{
  const Pose2D map_from_base{5.0, 1.0, 0.3};
  const Pose2D odom_from_base{4.6, 1.4, 0.25};
  const Pose2D map_from_odom = computeMapToOdom(map_from_base, odom_from_base);
  // TF 를 따라가면 map→odom→base_footprint 가 SLAM 자세와 같아야 한다
  expectPoseNear(composePose(map_from_odom, odom_from_base), map_from_base);
}

TEST(MapOdomMath, LioFromBaseAppliesTheLidarMountOffset)
{
  // 라이다는 로봇 중심보다 0.0915 m 뒤에 있다. LIO-SAM 이 라이다가 (2, 0, 0)에서 왼쪽(+y)을 보고 있다고 하면
  // 로봇 중심은 라이다의 앞, 곧 (2, 0.0915) 이고 바닥은 라이다보다 0.489 m 아래다
  const tf2::Transform lio_from_lidar = makeTransform(2.0, 0.0, 0.0, 0.0, 0.0, M_PI / 2);
  const tf2::Transform lio_from_base = lioFromBase(lio_from_lidar, BASE_FROM_LIDAR.inverse());
  EXPECT_NEAR(lio_from_base.getOrigin().x(), 2.0, TOLERANCE);
  EXPECT_NEAR(lio_from_base.getOrigin().y(), 0.0915, TOLERANCE);
  EXPECT_NEAR(lio_from_base.getOrigin().z(), -0.489, TOLERANCE);
}

TEST(MapOdomMath, MapOriginIsTheRobotPoseAtMappingStart)
{
  // LIO-SAM 은 시작 때 라이다 자리를 원점으로 잡는다 (useImuHeadingInitialization false → yaw 0)
  const tf2::Transform lidar_from_base = BASE_FROM_LIDAR.inverse();
  LioSamMapAnchor anchor;
  EXPECT_FALSE(anchor.isAnchored());
  const tf2::Transform lio_from_base_at_start = lioFromBase(tf2::Transform::getIdentity(), lidar_from_base);
  anchor.anchor(lio_from_base_at_start);
  ASSERT_TRUE(anchor.isAnchored());
  expectPoseNear(anchor.mapFromBase(lio_from_base_at_start), Pose2D{});

  // 한 번 정한 원점은 바뀌지 않는다
  anchor.anchor(makeTransform(9.0, 9.0, 0.0, 0.0, 0.0, 1.0));
  expectPoseNear(anchor.mapFromBase(lio_from_base_at_start), Pose2D{});

  // map→lio_sam_odom 을 거치면 시작 때 로봇 바닥이 map 원점·z 0 에 온다 (RViz 에 LIO-SAM 점구름을 겹칠 때)
  const tf2::Transform map_from_base_3d = anchor.mapFromLio() * lio_from_base_at_start;
  EXPECT_NEAR(map_from_base_3d.getOrigin().length(), 0.0, TOLERANCE);
}

TEST(MapOdomMath, RobotDrivingWithDriftingOdometryStaysOnTheSlamTrack)
{
  // 로봇이 매핑 시작 때 odom (10, 5, 90°) 에 있었고 실제로는 map 에서 앞으로 2 m, 왼쪽으로 30° 돌았다.
  // 바퀴 오도메트리는 그동안 0.1 m·0.05 rad 를 잘못 셌다
  const tf2::Transform lidar_from_base = BASE_FROM_LIDAR.inverse();
  const Pose2D true_map_from_base{2.0, 0.0, M_PI / 6};
  const Pose2D odom_from_base_at_start{10.0, 5.0, M_PI / 2};

  // LIO-SAM 프레임 원점은 시작 때 라이다 자리다: lio_T_lidar(t) = lidar_T_base · (시작 로봇 기준 참 이동) · base_T_lidar
  const tf2::Transform lio_from_lidar_at_start = tf2::Transform::getIdentity();
  const tf2::Transform lio_from_lidar_now =
    BASE_FROM_LIDAR.inverse() * planarTransform(true_map_from_base) * BASE_FROM_LIDAR;

  LioSamMapAnchor anchor;
  anchor.anchor(lioFromBase(lio_from_lidar_at_start, lidar_from_base));
  const Pose2D map_from_base = anchor.mapFromBase(lioFromBase(lio_from_lidar_now, lidar_from_base));
  expectPoseNear(map_from_base, true_map_from_base);

  const Pose2D drifted_odom_from_base =
    composePose(odom_from_base_at_start, Pose2D{true_map_from_base.x - 0.1, 0.0, true_map_from_base.yaw - 0.05});
  const Pose2D map_from_odom = computeMapToOdom(map_from_base, drifted_odom_from_base);
  // map→odom 이 오도메트리 오차를 메워 TF 상 로봇 위치는 SLAM 자세 그대로다
  expectPoseNear(composePose(map_from_odom, drifted_odom_from_base), true_map_from_base);
}
