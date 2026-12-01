// LIO-SAM 의 라이다 자세(lio_sam/mapping/odometry)로 로봇 TF map→odom 을 낸다.
// LIO-SAM 은 자기 이름의 프레임(lio_sam_odom, lio_sam_lidar)에만 TF 를 내도록 설정해 로봇 TF(map, odom, base_*)와 겹치지 않는다.
// 로봇 쪽은 바퀴/EKF 의 odom→base_footprint 를 그대로 두고, 이 노드가 AMCL·Cartographer 자리인 map→odom 을 채운다.
// 그래서 관제 지도 위 로봇 위치(/footprint), grid mapper 의 /map, 지도 저장이 2D 매핑 때와 똑같이 동작한다.
// 계산은 map_odom_math(순수 함수)에 있고 여기는 TF 조회·발행만 한다.
#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tetra_lio_sam/map_odom_math.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace tetra_lio_sam
{
namespace
{

tf2::Transform toTransform(const geometry_msgs::msg::Transform & message)
{
  const tf2::Quaternion rotation(message.rotation.x, message.rotation.y, message.rotation.z, message.rotation.w);
  return tf2::Transform(rotation, tf2::Vector3(message.translation.x, message.translation.y, message.translation.z));
}

tf2::Transform toTransform(const geometry_msgs::msg::Pose & pose)
{
  const tf2::Quaternion rotation(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
  return tf2::Transform(rotation, tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
}

geometry_msgs::msg::Transform toMessage(const tf2::Transform & transform)
{
  geometry_msgs::msg::Transform message;
  message.translation.x = transform.getOrigin().x();
  message.translation.y = transform.getOrigin().y();
  message.translation.z = transform.getOrigin().z();
  const tf2::Quaternion rotation = transform.getRotation();
  message.rotation.x = rotation.x();
  message.rotation.y = rotation.y();
  message.rotation.z = rotation.z();
  message.rotation.w = rotation.w();
  return message;
}

tf2::Transform planarToTransform(const Pose2D & pose)
{
  tf2::Quaternion rotation;
  rotation.setRPY(0.0, 0.0, pose.yaw);
  return tf2::Transform(rotation, tf2::Vector3(pose.x, pose.y, 0.0));
}

}  // namespace

class MapOdomBridgeNode : public rclcpp::Node
{
public:
  MapOdomBridgeNode()
  : Node("lio_sam_map_bridge")
  {
    const std::string odometry_topic = declare_parameter<std::string>("odometry_topic", "/lio_sam/mapping/odometry");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    // LIO-SAM 이 자세를 내는 라이다의 로봇 TF 이름 (URDF, livox_ros_driver2 frame_id 와 같음)
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "livox_frame");
    lio_sam_frame_ = declare_parameter<std::string>("lio_sam_frame", "lio_sam_odom");
    publish_lio_sam_frame_ = declare_parameter<bool>("publish_lio_sam_frame", true);
    const double publish_rate = declare_parameter<double>("publish_rate", 20.0);
    // AMCL transform_tolerance 와 같은 뜻: 앞당겨 찍어 두어야 최신 스캔 시각으로 map→base 를 찾는 쪽이 기다리지 않는다
    transform_tolerance_ = rclcpp::Duration::from_seconds(declare_parameter<double>("transform_tolerance", 0.1));
    odom_lookup_timeout_ = rclcpp::Duration::from_seconds(declare_parameter<double>("odom_lookup_timeout", 0.1));

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    // 리스너는 자기 스레드로 /tf 를 받는다. 그래서 콜백 안에서 odom TF 를 시간 제한을 두고 기다릴 수 있다
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr odometry) {onOdometry(*odometry);});
    publish_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate), [this]() {publishMapToOdom();});
    waiting_timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {warnIfWaiting();});
    RCLCPP_INFO(
      get_logger(), "LIO-SAM %s (%s) → TF %s→%s", odometry_topic.c_str(), lidar_frame_.c_str(), map_frame_.c_str(),
      odom_frame_.c_str());
  }

private:
  bool lookupLidarFromBase()
  {
    if (lidar_from_base_) {return true;}
    try {
      // URDF 고정 TF 라 한 번만 읽는다 (robot_state_publisher /tf_static)
      lidar_from_base_ = toTransform(
        tf_buffer_->lookupTransform(lidar_frame_, base_frame_, tf2::TimePointZero).transform);
      return true;
    } catch (const tf2::TransformException & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "No TF %s→%s (is %s in this robot's URDF?): %s", lidar_frame_.c_str(),
        base_frame_.c_str(), lidar_frame_.c_str(), error.what());
      return false;
    }
  }

  std::optional<tf2::Transform> lookupOdomFromBase(const rclcpp::Time & stamp)
  {
    try {
      return toTransform(tf_buffer_->lookupTransform(odom_frame_, base_frame_, stamp, odom_lookup_timeout_).transform);
    } catch (const tf2::TransformException & error) {
      // 이번 스캔만 건너뛰고 예전 map→odom 을 계속 낸다. 다음 스캔(0.1 s 뒤)에 다시 맞춘다
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No odom TF at LIO-SAM pose time: %s", error.what());
      return std::nullopt;
    }
  }

  void onOdometry(const nav_msgs::msg::Odometry & odometry)
  {
    received_odometry_ = true;
    if (!lookupLidarFromBase()) {return;}
    const rclcpp::Time stamp(odometry.header.stamp, get_clock()->get_clock_type());
    const std::optional<tf2::Transform> odom_from_base = lookupOdomFromBase(stamp);
    if (!odom_from_base) {return;}

    const tf2::Transform lio_from_base = lioFromBase(toTransform(odometry.pose.pose), *lidar_from_base_);
    if (!map_anchor_.isAnchored()) {
      map_anchor_.anchor(lio_from_base);
      publishLioSamFrame();
      RCLCPP_INFO(get_logger(), "LIO-SAM pose received - map origin is the robot pose at mapping start");
    }
    map_to_odom_ = computeMapToOdom(map_anchor_.mapFromBase(lio_from_base), projectToPlane(*odom_from_base));
    publishMapToOdom();
  }

  void publishLioSamFrame()
  {
    if (!publish_lio_sam_frame_) {return;}
    geometry_msgs::msg::TransformStamped map_to_lio;
    map_to_lio.header.stamp = now();
    map_to_lio.header.frame_id = map_frame_;
    map_to_lio.child_frame_id = lio_sam_frame_;
    map_to_lio.transform = toMessage(map_anchor_.mapFromLio());
    static_broadcaster_->sendTransform(map_to_lio);
  }

  void publishMapToOdom()
  {
    // 첫 LIO-SAM 자세 전에는 내지 않는다. 가짜 map→odom 을 내면 grid mapper 가 바퀴 오도메트리만으로 지도를 그려 실패가 숨는다
    if (!map_to_odom_) {return;}
    const rclcpp::Time current_time = now();
    if (current_time.nanoseconds() == 0) {return;}
    geometry_msgs::msg::TransformStamped map_to_odom;
    map_to_odom.header.stamp = current_time + transform_tolerance_;
    map_to_odom.header.frame_id = map_frame_;
    map_to_odom.child_frame_id = odom_frame_;
    map_to_odom.transform = toMessage(planarToTransform(*map_to_odom_));
    tf_broadcaster_->sendTransform(map_to_odom);
  }

  void warnIfWaiting()
  {
    if (map_to_odom_) {return;}
    if (!received_odometry_) {
      RCLCPP_WARN(
        get_logger(), "Waiting for LIO-SAM pose (needs the Livox cloud and IMU). map→odom is not published yet");
    }
  }

  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string lidar_frame_;
  std::string lio_sam_frame_;
  bool publish_lio_sam_frame_ = true;
  bool received_odometry_ = false;
  rclcpp::Duration transform_tolerance_{0, 0};
  rclcpp::Duration odom_lookup_timeout_{0, 0};
  std::optional<tf2::Transform> lidar_from_base_;
  std::optional<Pose2D> map_to_odom_;
  LioSamMapAnchor map_anchor_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr waiting_timer_;
};

}  // namespace tetra_lio_sam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tetra_lio_sam::MapOdomBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
