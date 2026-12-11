#!/usr/bin/env python3
"""Thin ROS1/ROS2 dispatcher. The actual node logic lives in ros1_node.py /
ros2_node.py (ROS-specific wiring) and impl.py (ROS-agnostic OpenAI calls,
shared by both) -- see those files' own docstrings.
"""

import os

ROS_VERSION = int(os.environ.get('ROS_VERSION', '1'))

if __name__ == '__main__':
    if ROS_VERSION == 2:
        import ros2_node
        ros2_node.main()
    else:
        import rospy

        import ros1_node
        try:
            ros1_node.main()
        except rospy.ROSInterruptException:
            pass
