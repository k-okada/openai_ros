#!/usr/bin/env python3
"""Thin ROS1/ROS2 dispatcher of the node of the OpenAI Realtime API, as
openai_node.py: realtime_ros1.py / realtime_ros2.py (ROS-specific wiring)
and realtime_impl.py (the ROS-agnostic client of the API)."""

import os
import sys

ROS_VERSION = int(os.environ.get('ROS_VERSION', '1'))

# realtime_ros1/2.py and realtime_impl.py are next to this file. The devel
# relay of catkin_virtualenv runs this file by exec() of its source from
# stdin, where neither __file__ nor sys.path[0] is its directory, but it
# defines program_path, the path of this file.
sys.path.insert(0, os.path.dirname(os.path.realpath(globals().get('program_path') or __file__)))

if __name__ == '__main__':
    if ROS_VERSION == 2:
        import realtime_ros2
        realtime_ros2.main()
    else:
        import rospy

        import realtime_ros1
        try:
            realtime_ros1.main()
        except rospy.ROSInterruptException:
            pass
