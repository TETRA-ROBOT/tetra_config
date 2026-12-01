#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "sensor_msgs/msg/point_field.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tetra_lio_sam/livox_cloud_conversion.hpp"

namespace
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using tetra_lio_sam::convertLivoxCloud;
using tetra_lio_sam::LivoxConversionOptions;
using tetra_lio_sam::LivoxConversionResult;

// livox_ros_driver2 LivoxPointXyzrtlt (#pragma pack(1)) 과 같은 배치: 26 바이트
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

// lddc.cpp InitPointcloud2MsgHeader 와 같은 필드 (timestamp 는 절대 ns, header 는 첫 점 시각)
PointCloud2 makeDriverCloud(const std::vector<DriverPoint> & points, int64_t header_ns)
{
  PointCloud2 cloud;
  cloud.header.frame_id = "livox_frame";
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
  cloud.is_dense = true;
  cloud.data.resize(points.size() * sizeof(DriverPoint));
  std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
  return cloud;
}

constexpr int64_t SCAN_START_NS = 1796112384000000000LL;

DriverPoint makePoint(float x, uint8_t line, int64_t offset_ns, uint8_t tag = 0)
{
  return DriverPoint{x, 2.0f, 0.5f, 30.0f, tag, line, static_cast<double>(SCAN_START_NS + offset_ns)};
}

bool hasField(const PointCloud2 & cloud, const std::string & name, uint8_t datatype)
{
  for (const PointField & field : cloud.fields) {
    if (field.name == name && field.datatype == datatype) {return true;}
  }
  return false;
}

}  // namespace

TEST(LivoxCloudConversion, OutputsTheFieldsLioSamLooksUpByName)
{
  PointCloud2 converted;
  const LivoxConversionResult result = convertLivoxCloud(
    makeDriverCloud({makePoint(1.0f, 0, 0)}, SCAN_START_NS), LivoxConversionOptions{}, converted);
  ASSERT_TRUE(result.ok) << result.error;
  // imageProjection.cpp VelodynePointXYZIRT: pcl::fromROSMsg 는 이름과 형식이 모두 맞아야 값을 옮긴다
  EXPECT_TRUE(hasField(converted, "x", PointField::FLOAT32));
  EXPECT_TRUE(hasField(converted, "intensity", PointField::FLOAT32));
  EXPECT_TRUE(hasField(converted, "ring", PointField::UINT16));
  EXPECT_TRUE(hasField(converted, "time", PointField::FLOAT32));
  EXPECT_TRUE(converted.is_dense);
  EXPECT_EQ(converted.header.frame_id, "livox_frame");
}

TEST(LivoxCloudConversion, CopiesCoordinatesAndLineAsRing)
{
  PointCloud2 converted;
  const auto result = convertLivoxCloud(
    makeDriverCloud({makePoint(1.5f, 3, 0)}, SCAN_START_NS), LivoxConversionOptions{}, converted);
  ASSERT_TRUE(result.ok);
  ASSERT_EQ(result.output_points, 1u);
  sensor_msgs::PointCloud2ConstIterator<float> x_it(converted, "x");
  sensor_msgs::PointCloud2ConstIterator<float> intensity_it(converted, "intensity");
  sensor_msgs::PointCloud2ConstIterator<uint16_t> ring_it(converted, "ring");
  EXPECT_FLOAT_EQ(x_it[0], 1.5f);
  EXPECT_FLOAT_EQ(x_it[1], 2.0f);
  EXPECT_FLOAT_EQ(x_it[2], 0.5f);
  EXPECT_FLOAT_EQ(*intensity_it, 30.0f);
  EXPECT_EQ(*ring_it, 3u);
}

TEST(LivoxCloudConversion, TimesAreSecondsFromTheEarliestKeptPoint)
{
  // 첫 점(원점)은 버려지므로 시작은 두 번째 점 (20 ms). header 도 그 시각으로 옮겨야 LIO-SAM 의 IMU 구간이 맞는다
  const std::vector<DriverPoint> points = {
    DriverPoint{0.0f, 0.0f, 0.0f, 0.0f, 0, 0, static_cast<double>(SCAN_START_NS)},
    makePoint(1.0f, 0, 20000000), makePoint(1.0f, 1, 50000000), makePoint(1.0f, 2, 120000000)};
  PointCloud2 converted;
  const auto result = convertLivoxCloud(makeDriverCloud(points, SCAN_START_NS), LivoxConversionOptions{}, converted);
  ASSERT_TRUE(result.ok);
  ASSERT_EQ(result.output_points, 3u);
  const int64_t expected_stamp_ns = SCAN_START_NS + 20000000;
  EXPECT_EQ(converted.header.stamp.sec, static_cast<int32_t>(expected_stamp_ns / 1000000000LL));
  EXPECT_EQ(converted.header.stamp.nanosec, static_cast<uint32_t>(expected_stamp_ns % 1000000000LL));
  sensor_msgs::PointCloud2ConstIterator<float> time_it(converted, "time");
  // 절대 ns 를 double 로 받은 값이라 1 us 안에서만 같다
  EXPECT_NEAR(time_it[0], 0.0f, 1e-6);
  ++time_it;
  EXPECT_NEAR(*time_it, 0.030f, 1e-6);
  ++time_it;
  EXPECT_NEAR(*time_it, 0.100f, 1e-6);
  EXPECT_NEAR(result.scan_duration, 0.100, 1e-6);
}

TEST(LivoxCloudConversion, ReadsRelativeTimestampsFromOlderDrivers)
{
  // timestamp 가 header 기준 상대 ns 인 드라이버 버전
  std::vector<DriverPoint> points = {makePoint(1.0f, 0, 0), makePoint(1.0f, 0, 80000000)};
  points[0].timestamp = 0.0;
  points[1].timestamp = 80000000.0;
  PointCloud2 converted;
  const auto result = convertLivoxCloud(makeDriverCloud(points, SCAN_START_NS), LivoxConversionOptions{}, converted);
  ASSERT_TRUE(result.ok);
  EXPECT_NEAR(result.scan_duration, 0.080, 1e-9);
  EXPECT_EQ(converted.header.stamp.sec, static_cast<int32_t>(SCAN_START_NS / 1000000000LL));
}

TEST(LivoxCloudConversion, DropsInvalidPointsExtraLinesAndSecondReturns)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<DriverPoint> points = {
    makePoint(1.0f, 0, 0),
    DriverPoint{nan, 1.0f, 1.0f, 0.0f, 0, 0, static_cast<double>(SCAN_START_NS)},
    makePoint(1.0f, 4, 1000),         // MID-360 은 line 0~3
    makePoint(1.0f, 1, 2000, 0x20),   // 두 번째 반사
    makePoint(1.0f, 1, 3000, 0x10),   // 첫 반사 표시
    makePoint(1.0f, 1, 4000, 0x01)};  // 공간 신뢰도 비트만 선 점은 남긴다 (반사 번호만 본다)
  PointCloud2 converted;
  const auto result = convertLivoxCloud(makeDriverCloud(points, SCAN_START_NS), LivoxConversionOptions{}, converted);
  ASSERT_TRUE(result.ok);
  EXPECT_EQ(result.input_points, 6u);
  EXPECT_EQ(result.output_points, 3u);
  EXPECT_EQ(converted.width, 3u);

  LivoxConversionOptions keep_all_returns;
  keep_all_returns.first_return_only = false;
  const auto all_returns = convertLivoxCloud(makeDriverCloud(points, SCAN_START_NS), keep_all_returns, converted);
  EXPECT_EQ(all_returns.output_points, 4u);
}

TEST(LivoxCloudConversion, RejectsCloudsWithoutLivoxFields)
{
  PointCloud2 cloud = makeDriverCloud({makePoint(1.0f, 0, 0)}, SCAN_START_NS);
  cloud.fields[5].name = "ring";
  PointCloud2 converted;
  converted.width = 7;
  const auto result = convertLivoxCloud(cloud, LivoxConversionOptions{}, converted);
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.error.find("line"), std::string::npos);
  EXPECT_EQ(converted.width, 7u);  // 실패하면 출력은 건드리지 않는다
}

TEST(LivoxCloudConversion, RejectsTruncatedData)
{
  PointCloud2 cloud = makeDriverCloud({makePoint(1.0f, 0, 0), makePoint(1.0f, 0, 10)}, SCAN_START_NS);
  cloud.data.resize(cloud.point_step);
  PointCloud2 converted;
  EXPECT_FALSE(convertLivoxCloud(cloud, LivoxConversionOptions{}, converted).ok);
}
