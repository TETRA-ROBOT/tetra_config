// LIO-SAM 의 라이다 자세로 로봇 TF map→odom 을 만드는 계산.
// LIO-SAM 은 자기 프레임(lio_sam_odom: 시작 때 라이다 위치, 중력 정렬)에서 라이다 자세만 낸다.
// 관제·지도 저장·grid mapper 는 map→odom→base_footprint 를 보므로, 바퀴/EKF 의 odom→base_footprint 는 그대로 두고
// map→odom 만 우리가 낸다 (AMCL·Cartographer 와 같은 자리). 지도는 2D 라 x, y, yaw 만 쓴다.
// ROS 노드와 떨어진 순수 계산이라 단위 테스트로 확인한다 (test/test_map_odom_math.cpp).
#ifndef TETRA_LIO_SAM__MAP_ODOM_MATH_HPP_
#define TETRA_LIO_SAM__MAP_ODOM_MATH_HPP_

#include "tf2/LinearMath/Transform.h"

namespace tetra_lio_sam
{

struct Pose2D
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

/**
 * 두 2D 자세를 잇는다 (parent_T_middle ∘ middle_T_child).
 * @param parent_from_middle 부모 프레임에서 본 중간 프레임
 * @param middle_from_child 중간 프레임에서 본 자식 프레임
 * @return 부모 프레임에서 본 자식 프레임 (yaw 는 -pi~pi)
 */
Pose2D composePose(const Pose2D & parent_from_middle, const Pose2D & middle_from_child);

/**
 * 2D 자세의 역변환.
 * @param pose a_T_b
 * @return b_T_a
 */
Pose2D invertPose(const Pose2D & pose);

/**
 * 3D 자세를 바닥 평면에 내린다. yaw 는 자식 x 축을 수평면에 투영한 방향이다
 * (roll·pitch 가 조금 있어도 진행 방향이 흔들리지 않게 쿼터니언 yaw 대신 x 축으로 잰다).
 * @param pose 중력 정렬된 부모 프레임에서 본 3D 자세
 * @return x, y, yaw
 */
Pose2D projectToPlane(const tf2::Transform & pose);

/**
 * map→odom 을 구한다: map_T_odom = map_T_base ∘ (odom_T_base)⁻¹.
 * @param map_from_base 같은 시각 SLAM 이 본 로봇 자세
 * @param odom_from_base 같은 시각 바퀴/EKF 오도메트리 자세
 * @return map_T_odom
 */
Pose2D computeMapToOdom(const Pose2D & map_from_base, const Pose2D & odom_from_base);

/**
 * LIO-SAM 프레임을 map 에 묶는다. 매핑 시작 때 로봇(base_footprint) 자리를 map 원점으로 한다 (Cartographer 와 같음).
 * 그래서 map_T_base(t) = (lio_T_base(t0))⁻¹ ∘ lio_T_base(t).
 */
class LioSamMapAnchor
{
public:
  /**
   * 첫 자세로 map 원점을 정한다. 이미 정했으면 아무것도 하지 않는다.
   * @param lio_from_base_at_start 첫 LIO-SAM 자세에서 구한 로봇 자세 (lio_sam_odom 기준, 3D)
   */
  void anchor(const tf2::Transform & lio_from_base_at_start);

  bool isAnchored() const {return anchored_;}

  /**
   * @param lio_from_base LIO-SAM 프레임에서 본 로봇 자세
   * @return map 에서 본 로봇 자세 (2D)
   */
  Pose2D mapFromBase(const tf2::Transform & lio_from_base) const;

  /**
   * RViz·관제에서 LIO-SAM 점구름(lio_sam_odom 프레임)을 지도에 겹쳐 보도록 map→lio_sam_odom 을 낸다.
   * 둘 다 중력 정렬이라 회전은 yaw 만, 높이는 시작 때 로봇 바닥이 map z=0 이 되게 둔다.
   * @return map_T_lio
   */
  tf2::Transform mapFromLio() const;

private:
  bool anchored_ = false;
  Pose2D map_from_lio_;
  double lio_origin_height_ = 0.0;
};

/**
 * LIO-SAM 라이다 자세를 로봇 자세로 바꾼다: lio_T_base = lio_T_lidar ∘ lidar_T_base (URDF 고정 TF).
 * @param lio_from_lidar LIO-SAM mapping/odometry 의 자세
 * @param lidar_from_base URDF livox_frame→base_footprint
 * @return lio_T_base
 */
tf2::Transform lioFromBase(const tf2::Transform & lio_from_lidar, const tf2::Transform & lidar_from_base);

}  // namespace tetra_lio_sam

#endif  // TETRA_LIO_SAM__MAP_ODOM_MATH_HPP_
