"""launch/sensor_mounts.py 시험 (python3 -m pytest test/test_sensor_mounts.py). 관제 API sensor-mount-urdf.test.ts 와 같은 경우를 본다."""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'launch'))
import sensor_mounts  # noqa: E402

URDF = """<?xml version="1.0"?>
<robot name="tetraDS">
  <link name="base_link"/>
  <link name="laser"/>
  <joint name="laser_flag" type="fixed">
    <origin xyz="0.38013 -0.38013 0.15182" rpy="0 0 -0.78539815"/>
    <parent link="base_link"/>
    <child link="laser"/>
  </joint>
  <joint name="base_link_to_imu_link" type="fixed">
    <parent link="base_link"/>
    <child link="imu_link"/>
  </joint>
</robot>"""

FRONT = {'base': {'xyz': [0.38013, -0.38013, 0.15182], 'rpy': [0, 0, -0.78539815]},
         'xyz': [0.39, -0.37, 0.16], 'rpy': [0, 0.01, -0.8]}


def test_applies_saved_origin_and_keeps_default_in_comment():
    urdf, applied, stale = sensor_mounts.apply_sensor_mounts(URDF, {'laser_flag': FRONT})
    assert applied == ['laser_flag'] and stale == []
    assert sensor_mounts.joint_origin(urdf, 'laser_flag') == ([0.39, -0.37, 0.16], [0.0, 0.01, -0.8])
    assert sensor_mounts.comment_defaults(urdf)['laser_flag'] == ([0.38013, -0.38013, 0.15182], [0.0, 0.0, -0.78539815])


def test_applying_twice_keeps_the_first_default():
    once, _, _ = sensor_mounts.apply_sensor_mounts(URDF, {'laser_flag': FRONT})
    twice, applied, _ = sensor_mounts.apply_sensor_mounts(once, {'laser_flag': FRONT})
    assert applied == ['laser_flag']
    assert twice.count('tetra-sensor-mount') == 1
    assert sensor_mounts.comment_defaults(twice)['laser_flag'][0] == [0.38013, -0.38013, 0.15182]


def test_skips_mount_saved_for_another_default():
    moved = dict(FRONT, base={'xyz': [0.1, 0, 0], 'rpy': [0, 0, 0]})
    urdf, applied, stale = sensor_mounts.apply_sensor_mounts(URDF, {'laser_flag': moved})
    assert applied == [] and stale == ['laser_flag']
    assert urdf == URDF


def test_joint_without_origin_gets_one():
    mount = {'base': {'xyz': [0, 0, 0], 'rpy': [0, 0, 0]}, 'xyz': [0, 0, 0.13], 'rpy': [0, 0, 0]}
    urdf, applied, _ = sensor_mounts.apply_sensor_mounts(URDF, {'base_link_to_imu_link': mount})
    assert applied == ['base_link_to_imu_link']
    assert sensor_mounts.joint_origin(urdf, 'base_link_to_imu_link') == ([0.0, 0.0, 0.13], [0.0, 0.0, 0.0])


def test_unknown_joint_and_broken_file_are_ignored(tmp_path):
    urdf, applied, stale = sensor_mounts.apply_sensor_mounts(URDF, {'no_such_joint': FRONT, 'laser_flag': {'xyz': 'x'}})
    assert (urdf, applied, stale) == (URDF, [], [])
    broken = tmp_path / 'sensor_mounts.json'
    broken.write_text('{not json')
    assert sensor_mounts.load_sensor_mounts(str(broken)) == {}
    good = tmp_path / 'good.json'
    good.write_text(json.dumps({'version': 1, 'joints': {'laser_flag': FRONT}}))
    assert sensor_mounts.load_sensor_mounts(str(good)) == {'laser_flag': FRONT}


# SM xacro 결과처럼 옛 origin 을 주석으로 남긴 관절과, 통째로 주석 처리한 같은 이름의 관절
COMMENTED_URDF = """<robot name="tetra_sm">
  <!-- <joint name="laser_flag" type="fixed"><origin xyz="9 9 9" rpy="0 0 0"/></joint> -->
  <joint name="laser_flag" type="fixed">
    <!--<origin xyz="0.060 0 0.210" rpy="0 0 -0.296706" />-->
    <origin rpy="0 0 0" xyz="0.060 0 0.210"/>
    <parent link="base_link"/>
    <child link="laser"/>
  </joint>
</robot>"""


def test_ignores_origins_and_joints_inside_comments():
    assert sensor_mounts.joint_origin(COMMENTED_URDF, 'laser_flag') == ([0.06, 0.0, 0.21], [0.0, 0.0, 0.0])
    mounts = {'laser_flag': {'base': {'xyz': [0.06, 0, 0.21], 'rpy': [0, 0, 0]}, 'xyz': [0.07, 0, 0.21], 'rpy': [0, 0, 0.1]}}
    urdf, applied, stale = sensor_mounts.apply_sensor_mounts(COMMENTED_URDF, mounts)
    assert applied == ['laser_flag'] and stale == []
    assert sensor_mounts.joint_origin(urdf, 'laser_flag') == ([0.07, 0.0, 0.21], [0.0, 0.0, 0.1])
    # 주석은 그대로 두고 진짜 origin 만 바꾼다
    assert '<!--<origin xyz="0.060 0 0.210" rpy="0 0 -0.296706" />-->' in urdf
    assert '<origin xyz="9 9 9" rpy="0 0 0"/>' in urdf
    assert '<origin xyz="0.07 0 0.21" rpy="0 0 0.1"/>' in urdf
