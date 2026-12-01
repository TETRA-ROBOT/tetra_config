// livox_ros_driver2 의 PointCloud2(xfer_format 0)를 LIO-SAM 이 읽는 점 모양으로 바꾼다.
// LIO-SAM(sensor: livox)은 점마다 ring(uint16)과 time(float32, 스캔 시작부터 초)을 필드 이름으로 찾는다.
// 드라이버는 같은 정보를 line(uint8)과 timestamp(float64, 절대 ns)로 내서 그대로 물리면 LIO-SAM 이
// "ring channel not available" 로 꺼지고, time 이 없으니 움직임 보정(deskew)도 하지 않는다.
// ROS 노드와 떨어진 순수 함수라 단위 테스트로 확인한다 (test/test_livox_cloud_conversion.cpp).
#ifndef TETRA_LIO_SAM__LIVOX_CLOUD_CONVERSION_HPP_
#define TETRA_LIO_SAM__LIVOX_CLOUD_CONVERSION_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

#include "sensor_msgs/msg/point_cloud2.hpp"

namespace tetra_lio_sam
{

struct LivoxConversionOptions
{
  // MID-360 은 레이저 4줄(line 0~3)이다. LIO-SAM N_SCAN 과 같아야 하고, 그보다 큰 line 은 버린다
  uint16_t num_lines = 4;
  // tag 비트 4~5 는 몇 번째 반사인지다. 첫 반사(0x00, 0x10)만 쓴다: FAST-LIO 의 Livox 처리와 같은 기준이며,
  // 두 번째 반사는 유리·가장자리 뒤의 점이라 특징점 추출을 흐린다
  bool first_return_only = true;
};

struct LivoxConversionResult
{
  bool ok = false;
  // ok 가 false 일 때 왜 바꾸지 못했는지 (필드 없음·형식 다름)
  std::string error;
  std::size_t input_points = 0;
  std::size_t output_points = 0;
  // 출력 첫 점과 마지막 점의 시각 차이 (초). 10 Hz 라이다면 0.1 근처여야 한다
  double scan_duration = 0.0;
};

/**
 * Livox PointCloud2 를 LIO-SAM 용 x,y,z,intensity,ring,time 클라우드로 바꾼다.
 *
 * 출력 header.stamp 는 남긴 점 중 가장 이른 점의 시각이고, time 은 그 시각부터의 초다 (LIO-SAM 은 header 를 스캔 시작으로 본다).
 * timestamp 가 header 와 1 초 안이면 절대 시각(ns)으로, 아니면 header 기준 상대 ns 로 읽는다 (드라이버 버전 차이).
 * 0 점·NaN 점은 버리고 is_dense 를 true 로 둔다 (LIO-SAM 은 dense 가 아니면 꺼진다).
 *
 * @param livox_cloud livox_ros_driver2 가 낸 클라우드 (x,y,z,intensity float32, tag·line uint8, timestamp float64)
 * @param options 줄 수·반사 필터
 * @param lio_sam_cloud 결과를 덮어쓸 클라우드
 * @return 변환 결과 (ok=false 면 lio_sam_cloud 는 바뀌지 않는다)
 */
LivoxConversionResult convertLivoxCloud(
  const sensor_msgs::msg::PointCloud2 & livox_cloud,
  const LivoxConversionOptions & options,
  sensor_msgs::msg::PointCloud2 & lio_sam_cloud);

}  // namespace tetra_lio_sam

#endif  // TETRA_LIO_SAM__LIVOX_CLOUD_CONVERSION_HPP_
