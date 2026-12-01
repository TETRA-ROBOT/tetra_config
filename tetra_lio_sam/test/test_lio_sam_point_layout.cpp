// 변환 결과를 LIO-SAM imageProjection 과 똑같이 읽어 본다 (pcl::moveFromROSMsg → VelodynePointXYZIRT).
// PCL 은 필드를 이름·형식으로 짝지어 옮기고, 맞는 필드가 없으면 경고만 내고 0 으로 둔다. 그래서 필드 이름·형식이 틀리면
// LIO-SAM 은 ring 0, time 0 인 점을 받고도 조용히 돈다 — 이 테스트가 그 경우를 잡는다.
#define PCL_NO_PRECOMPILE
#include <gtest/gtest.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cstring>
#include <vector>

#include "sensor_msgs/msg/point_field.hpp"
#include "tetra_lio_sam/livox_cloud_conversion.hpp"

// tetra_dependency/LIO-SAM/src/imageProjection.cpp 의 정의를 그대로 옮겼다. 원본이 바뀌면 같이 바꾼다
struct VelodynePointXYZIRT
{
  PCL_ADD_POINT4D
  PCL_ADD_INTENSITY  // 원본은 끝에 ";" 가 있다 (매크로가 이미 끝내 -Wpedantic 경고만 다름)
  uint16_t ring;
  float time;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;
POINT_CLOUD_REGISTER_POINT_STRUCT(
  VelodynePointXYZIRT,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(uint16_t, ring, ring)(float, time, time))

namespace
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

#pragma pack(push, 1)
struct DriverPoint
{
  float x;
  float y;
  float z;
  float reflectivity;
  uint8_t tag;
  uint8_t line;
  double timestamp;
};
#pragma pack(pop)

PointField makeField(const std::string & name, uint32_t offset, uint8_t datatype)
{
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1;
  return field;
}

PointCloud2 makeDriverCloud(const std::vector<DriverPoint> & points, int64_t header_ns)
{
  PointCloud2 cloud;
  cloud.header.stamp.sec = static_cast<int32_t>(header_ns / 1000000000LL);
  cloud.header.stamp.nanosec = static_cast<uint32_t>(header_ns % 1000000000LL);
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(points.size());
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT32), makeField("y", 4, PointField::FLOAT32),
    makeField("z", 8, PointField::FLOAT32), makeField("intensity", 12, PointField::FLOAT32),
    makeField("tag", 16, PointField::UINT8), makeField("line", 17, PointField::UINT8),
    makeField("timestamp", 18, PointField::FLOAT64)};
  cloud.point_step = sizeof(DriverPoint);
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.resize(points.size() * sizeof(DriverPoint));
  std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
  return cloud;
}

}  // namespace

TEST(LioSamPointLayout, ImageProjectionReadsRingAndTime)
{
  constexpr int64_t start_ns = 1796112384000000000LL;
  const std::vector<DriverPoint> points = {
    DriverPoint{1.0f, 2.0f, 3.0f, 10.0f, 0, 0, static_cast<double>(start_ns)},
    DriverPoint{4.0f, 5.0f, 6.0f, 20.0f, 0, 2, static_cast<double>(start_ns + 40000000)},
    DriverPoint{7.0f, 8.0f, 9.0f, 30.0f, 0, 3, static_cast<double>(start_ns + 99000000)}};
  PointCloud2 converted;
  ASSERT_TRUE(
    tetra_lio_sam::convertLivoxCloud(makeDriverCloud(points, start_ns), tetra_lio_sam::LivoxConversionOptions{},
    converted).ok);

  pcl::PointCloud<VelodynePointXYZIRT> lio_sam_input;
  pcl::moveFromROSMsg(converted, lio_sam_input);
  ASSERT_EQ(lio_sam_input.size(), 3u);
  EXPECT_TRUE(lio_sam_input.is_dense);
  EXPECT_FLOAT_EQ(lio_sam_input.points[1].x, 4.0f);
  EXPECT_FLOAT_EQ(lio_sam_input.points[1].z, 6.0f);
  EXPECT_FLOAT_EQ(lio_sam_input.points[2].intensity, 30.0f);
  EXPECT_EQ(lio_sam_input.points[0].ring, 0u);
  EXPECT_EQ(lio_sam_input.points[1].ring, 2u);
  EXPECT_EQ(lio_sam_input.points[2].ring, 3u);
  EXPECT_NEAR(lio_sam_input.points[1].time, 0.040f, 1e-6);
  // imageProjection 은 마지막 점의 time 을 스캔 길이로 쓴다 (timeScanEnd)
  EXPECT_NEAR(lio_sam_input.points.back().time, 0.099f, 1e-6);
}
