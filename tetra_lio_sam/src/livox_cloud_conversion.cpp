#include "tetra_lio_sam/livox_cloud_conversion.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "sensor_msgs/msg/point_field.hpp"
#include "std_msgs/msg/header.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace tetra_lio_sam
{
namespace
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

constexpr int64_t NANOSECONDS_PER_SECOND = 1000000000LL;
// timestamp 가 header 와 이만큼(1 s) 안이면 절대 시각으로 본다. 상대 ns 는 한 스캔(0.1 s) 안이라 겹치지 않는다
constexpr double ABSOLUTE_STAMP_WINDOW_NS = 1.0e9;
constexpr uint8_t RETURN_NUMBER_MASK = 0x30;

// 필드 이름으로 읽을 바이트 위치. 형식이 다르면 다른 드라이버 버전이라 숫자를 잘못 읽게 되므로 찾지 못한 것으로 본다
struct LivoxFieldOffsets
{
  uint32_t x = 0;
  uint32_t y = 0;
  uint32_t z = 0;
  uint32_t intensity = 0;
  uint32_t line = 0;
  uint32_t timestamp = 0;
  bool has_tag = false;
  uint32_t tag = 0;
};

// 출력 한 점. 먼저 모아 시작 시각을 구한 뒤 time 을 채운다
struct StagedPoint
{
  float x;
  float y;
  float z;
  float intensity;
  uint16_t ring;
  int64_t offset_ns;
};

bool findField(const PointCloud2 & cloud, const std::string & name, uint8_t datatype, uint32_t & offset)
{
  for (const PointField & field : cloud.fields) {
    if (field.name == name && field.datatype == datatype && field.count == 1) {
      offset = field.offset;
      return true;
    }
  }
  return false;
}

std::string findLivoxFields(const PointCloud2 & cloud, LivoxFieldOffsets & offsets)
{
  const bool has_xyz = findField(cloud, "x", PointField::FLOAT32, offsets.x) &&
    findField(cloud, "y", PointField::FLOAT32, offsets.y) &&
    findField(cloud, "z", PointField::FLOAT32, offsets.z);
  if (!has_xyz) {return "x/y/z float32 fields missing";}
  if (!findField(cloud, "intensity", PointField::FLOAT32, offsets.intensity)) {
    return "intensity float32 field missing";
  }
  if (!findField(cloud, "line", PointField::UINT8, offsets.line)) {
    return "line uint8 field missing (is xfer_format 0 of livox_ros_driver2 used?)";
  }
  if (!findField(cloud, "timestamp", PointField::FLOAT64, offsets.timestamp)) {
    return "timestamp float64 field missing";
  }
  offsets.has_tag = findField(cloud, "tag", PointField::UINT8, offsets.tag);
  if (cloud.is_bigendian) {return "big-endian clouds are not supported";}
  return "";
}

template<typename ValueT>
ValueT readValue(const uint8_t * point_data, uint32_t offset)
{
  ValueT value;
  std::memcpy(&value, point_data + offset, sizeof(ValueT));
  return value;
}

int64_t stampToNanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * NANOSECONDS_PER_SECOND + static_cast<int64_t>(stamp.nanosec);
}

builtin_interfaces::msg::Time nanosecondsToStamp(int64_t nanoseconds)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(nanoseconds / NANOSECONDS_PER_SECOND);
  stamp.nanosec = static_cast<uint32_t>(nanoseconds % NANOSECONDS_PER_SECOND);
  return stamp;
}

bool keepPoint(
  const StagedPoint & point, uint8_t tag, const LivoxConversionOptions & options, bool has_tag)
{
  if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {return false;}
  // 반사가 없는 빔은 원점(0,0,0)으로 온다. LIO-SAM 거리 필터로도 빠지지만 시작 시각 계산에 섞이지 않게 먼저 뺀다
  if (point.x == 0.0f && point.y == 0.0f && point.z == 0.0f) {return false;}
  if (point.ring >= options.num_lines) {return false;}
  if (options.first_return_only && has_tag) {
    const uint8_t return_number = tag & RETURN_NUMBER_MASK;
    if (return_number != 0x00 && return_number != 0x10) {return false;}
  }
  return true;
}

std::vector<StagedPoint> stagePoints(
  const PointCloud2 & cloud, const LivoxFieldOffsets & offsets, const LivoxConversionOptions & options)
{
  const int64_t header_ns = stampToNanoseconds(cloud.header.stamp);
  const std::size_t point_count = static_cast<std::size_t>(cloud.width) * cloud.height;
  std::vector<StagedPoint> staged;
  staged.reserve(point_count);
  bool absolute_stamps = false;
  for (std::size_t index = 0; index < point_count; ++index) {
    const uint8_t * point_data = cloud.data.data() + index * cloud.point_step;
    const double raw_stamp = readValue<double>(point_data, offsets.timestamp);
    if (index == 0) {
      absolute_stamps = std::abs(raw_stamp - static_cast<double>(header_ns)) < ABSOLUTE_STAMP_WINDOW_NS;
    }
    StagedPoint point{};
    point.x = readValue<float>(point_data, offsets.x);
    point.y = readValue<float>(point_data, offsets.y);
    point.z = readValue<float>(point_data, offsets.z);
    point.intensity = readValue<float>(point_data, offsets.intensity);
    point.ring = readValue<uint8_t>(point_data, offsets.line);
    // 절대 ns(약 1.8e18)를 double 로 받은 값이라 256 ns 단위로만 정확하다. 점 간격(약 5 us)보다 충분히 작다
    point.offset_ns = absolute_stamps ?
      static_cast<int64_t>(raw_stamp - static_cast<double>(header_ns)) : static_cast<int64_t>(raw_stamp);
    const uint8_t tag = offsets.has_tag ? readValue<uint8_t>(point_data, offsets.tag) : 0;
    if (keepPoint(point, tag, options, offsets.has_tag)) {staged.push_back(point);}
  }
  return staged;
}

// 남긴 점들을 LIO-SAM 모양(x,y,z,intensity,ring,time)으로 쓴다. time 은 start_offset_ns 부터의 초
PointCloud2 writeLioSamCloud(
  const std::vector<StagedPoint> & staged, const std_msgs::msg::Header & livox_header, int64_t start_offset_ns)
{
  PointCloud2 converted;
  converted.header.frame_id = livox_header.frame_id;
  converted.header.stamp = nanosecondsToStamp(stampToNanoseconds(livox_header.stamp) + start_offset_ns);
  converted.height = 1;
  converted.is_dense = true;
  sensor_msgs::PointCloud2Modifier modifier(converted);
  modifier.setPointCloud2Fields(
    6, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32,
    "intensity", 1, PointField::FLOAT32, "ring", 1, PointField::UINT16, "time", 1, PointField::FLOAT32);
  modifier.resize(staged.size());

  sensor_msgs::PointCloud2Iterator<float> x_out(converted, "x");
  sensor_msgs::PointCloud2Iterator<float> intensity_out(converted, "intensity");
  sensor_msgs::PointCloud2Iterator<uint16_t> ring_out(converted, "ring");
  sensor_msgs::PointCloud2Iterator<float> time_out(converted, "time");
  // 점 순서는 그대로 둔다: LIO-SAM 은 livox 일 때 들어온 순서대로 줄마다 열 번호를 매기고 이웃 점으로 곡률을 잰다
  for (const StagedPoint & point : staged) {
    x_out[0] = point.x;
    x_out[1] = point.y;
    x_out[2] = point.z;
    *intensity_out = point.intensity;
    *ring_out = point.ring;
    *time_out = static_cast<float>(static_cast<double>(point.offset_ns - start_offset_ns) * 1e-9);
    ++x_out;
    ++intensity_out;
    ++ring_out;
    ++time_out;
  }
  return converted;
}

}  // namespace

LivoxConversionResult convertLivoxCloud(
  const PointCloud2 & livox_cloud, const LivoxConversionOptions & options, PointCloud2 & lio_sam_cloud)
{
  LivoxConversionResult result;
  result.input_points = static_cast<std::size_t>(livox_cloud.width) * livox_cloud.height;
  LivoxFieldOffsets offsets;
  result.error = findLivoxFields(livox_cloud, offsets);
  if (!result.error.empty()) {return result;}
  if (livox_cloud.data.size() < result.input_points * livox_cloud.point_step) {
    result.error = "cloud data is shorter than width * height * point_step";
    return result;
  }

  const std::vector<StagedPoint> staged = stagePoints(livox_cloud, offsets, options);
  int64_t start_offset_ns = 0;
  int64_t end_offset_ns = 0;
  if (!staged.empty()) {
    const auto [earliest, latest] = std::minmax_element(
      staged.begin(), staged.end(),
      [](const StagedPoint & left, const StagedPoint & right) {return left.offset_ns < right.offset_ns;});
    start_offset_ns = earliest->offset_ns;
    end_offset_ns = latest->offset_ns;
  }

  lio_sam_cloud = writeLioSamCloud(staged, livox_cloud.header, start_offset_ns);
  result.ok = true;
  result.output_points = staged.size();
  result.scan_duration = static_cast<double>(end_offset_ns - start_offset_ns) * 1e-9;
  return result;
}

}  // namespace tetra_lio_sam
