// livox_ros_driver2 /livox/lidar 를 LIO-SAM imageProjection 이 읽는 점 모양(ring, time)으로 바꿔 다시 낸다.
// 계산은 convertLivoxCloud(순수 함수)에 있고 여기는 ROS 연결만 한다.
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tetra_lio_sam/livox_cloud_conversion.hpp"

namespace tetra_lio_sam
{

class LivoxCloudConverterNode : public rclcpp::Node
{
public:
  LivoxCloudConverterNode()
  : Node("livox_cloud_converter")
  {
    const std::string input_topic = declare_parameter<std::string>("input_topic", "/livox/lidar");
    const std::string output_topic = declare_parameter<std::string>("output_topic", "/lio_sam/points");
    options_.num_lines = static_cast<uint16_t>(declare_parameter<int64_t>("num_lines", 4));
    options_.first_return_only = declare_parameter<bool>("first_return_only", true);
    // 점이 너무 적은 스캔은 LIO-SAM 이 특징점을 못 찾고, 0 개면 imageProjection 이 points.back() 에서 죽는다
    min_points_ = static_cast<std::size_t>(declare_parameter<int64_t>("min_points", 100));

    // 드라이버는 reliable 로 내지만 LIO-SAM 은 best effort(깊이 5)로 받는다. 늦은 스캔은 버리는 편이 낫다
    cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, rclcpp::SensorDataQoS());
    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {onCloud(*cloud);});
    RCLCPP_INFO(
      get_logger(), "Livox → LIO-SAM cloud: %s → %s (lines %u)", input_topic.c_str(), output_topic.c_str(),
      options_.num_lines);
  }

private:
  void onCloud(const sensor_msgs::msg::PointCloud2 & livox_cloud)
  {
    auto lio_sam_cloud = std::make_unique<sensor_msgs::msg::PointCloud2>();
    const LivoxConversionResult result = convertLivoxCloud(livox_cloud, options_, *lio_sam_cloud);
    if (!result.ok) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Livox cloud not converted: %s", result.error.c_str());
      return;
    }
    if (result.output_points < min_points_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Livox cloud skipped: %zu of %zu points kept (min %zu)",
        result.output_points, result.input_points, min_points_);
      return;
    }
    // 10 Hz MID-360 은 0.1 s 근처다. 크게 벗어나면 timestamp 를 잘못 읽은 것이라 움직임 보정이 틀어진다
    if (result.scan_duration > 0.5) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "Livox scan spans %.3f s - check the timestamp field", result.scan_duration);
    }
    cloud_publisher_->publish(std::move(lio_sam_cloud));
  }

  LivoxConversionOptions options_;
  std::size_t min_points_ = 100;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
};

}  // namespace tetra_lio_sam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tetra_lio_sam::LivoxCloudConverterNode>());
  rclcpp::shutdown();
  return 0;
}
