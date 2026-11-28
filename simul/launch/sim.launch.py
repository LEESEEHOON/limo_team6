#!/usr/bin/env python3
"""roboracer_sim (Ackermann) + RViz with limo_slam/config/mapping.rviz."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

RVIZ_CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "mapping.rviz")


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("limo_car"), "launch", "roboracer_sim.launch.py")),
        launch_arguments={"rviz": "false"}.items(),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.normpath(RVIZ_CONFIG), "--ros-args", "--log-level", "error"],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    return LaunchDescription([sim, TimerAction(period=4.0, actions=[rviz])])
