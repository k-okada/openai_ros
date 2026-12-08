"""ROS2 launch test of realtime_node.py with ignore_blank, barge_in false and
vad_threshold against mock_realtime_server.py (no network, no key); the checks
are in check_realtime.py (ignore_blank), shared with ROS1's
test_realtime_ignore_blank.test."""

import os
import sys
import tempfile
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
from ament_index_python.packages import get_package_share_directory

PORT = '28770'
HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(tempfile.gettempdir(), 'openai_ros_test_realtime_ignore_blank_ros2.log')


def generate_test_description():
    venv_python = os.path.join(get_package_share_directory('openai_ros'), 'venv', 'bin', 'python3')
    mock = launch.actions.ExecuteProcess(
        cmd=[venv_python, os.path.join(HERE, 'mock_realtime_server.py'), PORT, LOG], output='screen')
    node = launch_ros.actions.Node(
        package='openai_ros', executable='realtime_node.py', name='realtime', output='screen',
        parameters=[{'key': 'not-needed-for-the-mock', 'url': 'ws://127.0.0.1:{}/v1/realtime'.format(PORT),
                     'language': 'ja', 'ignore_blank': True, 'barge_in': False,
                     'vad_threshold': 0.8}],
        remappings=[('~/input_audio', '/audio')])
    check = launch.actions.ExecuteProcess(
        cmd=[sys.executable, os.path.join(HERE, 'check_realtime.py'), LOG, 'ignore_blank'], output='screen')
    return launch.LaunchDescription([
        mock,
        # the node connects at its start: give the mock a moment to listen
        launch.actions.TimerAction(period=2.0, actions=[node]),
        check,
        launch_testing.actions.ReadyToTest(),
    ]), {'check': check}


class TestRealtime(unittest.TestCase):

    def test_check(self, proc_info, check):
        proc_info.assertWaitForShutdown(process=check, timeout=120)


@launch_testing.post_shutdown_test()
class TestRealtimeExit(unittest.TestCase):

    def test_check_passed(self, proc_info, check):
        launch_testing.asserts.assertExitCodes(proc_info, process=check)
