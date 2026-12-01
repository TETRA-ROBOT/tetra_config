cmake_minimum_required(VERSION 3.8)
project(tetra_lio_sam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# GTSAM 이 필요 없는 패키지다 (LIO-SAM 본체는 tetra_dependency/LIO-SAM). GTSAM 이 없는 로봇에서도 빌드되고,
# 그때는 런치가 "lio_sam 이 GTSAM 없이 빌드됨" 이라고 알리고 멈춘다
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# 순수 계산 (단위 테스트 대상)
add_library(lio_sam_bridge_core STATIC src/livox_cloud_conversion.cpp src/map_odom_math.cpp)
target_include_directories(lio_sam_bridge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(lio_sam_bridge_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(lio_sam_bridge_core sensor_msgs tf2)

add_executable(livox_cloud_converter src/livox_cloud_converter_node.cpp)
target_link_libraries(livox_cloud_converter lio_sam_bridge_core)
ament_target_dependencies(livox_cloud_converter rclcpp sensor_msgs)

add_executable(map_odom_bridge src/map_odom_bridge_node.cpp)
target_link_libraries(map_odom_bridge lio_sam_bridge_core)
ament_target_dependencies(map_odom_bridge rclcpp geometry_msgs nav_msgs tf2 tf2_ros)

install(TARGETS livox_cloud_converter map_odom_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch params DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_livox_cloud_conversion test/test_livox_cloud_conversion.cpp)
  target_link_libraries(test_livox_cloud_conversion lio_sam_bridge_core)
  ament_add_gtest(test_map_odom_math test/test_map_odom_math.cpp)
  target_link_libraries(test_map_odom_math lio_sam_bridge_core)
  # LIO-SAM 이 쓰는 pcl::fromROSMsg 로 변환 결과를 읽어 본다. PCL 은 lio_sam 과 같은 조건(있을 때만)으로 쓴다
  find_package(PCL QUIET COMPONENTS common)
  find_package(pcl_conversions QUIET)
  if(PCL_FOUND AND pcl_conversions_FOUND)
    ament_add_gtest(test_lio_sam_point_layout test/test_lio_sam_point_layout.cpp)
    target_link_libraries(test_lio_sam_point_layout lio_sam_bridge_core)
    target_include_directories(test_lio_sam_point_layout PRIVATE ${PCL_INCLUDE_DIRS})
    target_link_libraries(test_lio_sam_point_layout ${PCL_LIBRARIES})
    ament_target_dependencies(test_lio_sam_point_layout pcl_conversions)
  endif()
endif()

ament_package()
