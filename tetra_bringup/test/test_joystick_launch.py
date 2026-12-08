"""joystick_launch 시험 (python3 -m pytest test/test_joystick_launch.py).
joy_profile 에 따라 /joy 를 내는 노드가 바뀌고, 바퀴 드라이버가 같은 값을 받는지 본다."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'launch'))
import pytest  # noqa: E402

joystick_launch = pytest.importorskip('joystick_launch')


def _selected_executables(profile):
    from launch import LaunchContext
    from launch.actions import OpaqueFunction
    from launch_ros.actions import Node
    context = LaunchContext()
    if profile is not None:
        context.launch_configurations['joy_profile'] = profile
    group = joystick_launch.joystick_node()
    opaque = next(action for action in group.get_sub_entities() if isinstance(action, OpaqueFunction))
    nodes = [entity for entity in opaque.execute(context) if isinstance(entity, Node)]
    return [node.node_executable for node in nodes]


def test_default_is_logitech_joy_node():
    assert _selected_executables(None) == ['joy_node']


def test_dualsense_uses_game_controller_node():
    assert _selected_executables('dualsense') == ['game_controller_node']
    assert _selected_executables(' DualSense ') == ['game_controller_node']


def test_unknown_profile_falls_back_to_joy_node():
    assert _selected_executables('auto') == ['joy_node']


def test_driver_parameter_follows_launch_argument():
    from launch import LaunchContext
    context = LaunchContext()
    parameter = joystick_launch.joy_profile_parameter()['joy_profile']
    assert parameter.perform(context) == 'logitech'
    context.launch_configurations['joy_profile'] = 'dualsense'
    assert parameter.perform(context) == 'dualsense'


def test_bringup_common_reexports_for_model_launch_files():
    bringup_common = pytest.importorskip('bringup_common')
    assert bringup_common.joystick_node is joystick_launch.joystick_node
    assert bringup_common.joy_profile_parameter is joystick_launch.joy_profile_parameter
