#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
    ExecuteProcess,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart
from launch.substitutions.path_join_substitution import PathJoinSubstitution
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, LifecycleNode

from ament_index_python.packages import get_package_share_directory
import datetime as dt
import os

import rclpy.logging

logger = rclpy.logging.get_logger("ag_robot_bringup.launch")


def launch_setup(context, *args, **kwargs) -> list:
    ENV_ROS_DOMAIN_ID = SetEnvironmentVariable(name="ROS_DOMAIN_ID", value="0")

    # ===============================
    # Launch configuration settings
    # ===============================

    # High-level launch configs
    record_bag = LaunchConfiguration("record_bag")
    record_loc = LaunchConfiguration("record_loc")
    mock_sensor_commands = LaunchConfiguration("mock_sensor_commands")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")

    # Linear slider
    linear_slider_tf_prefix = LaunchConfiguration("linear_slider_tf_prefix")

    # UR Robot
    ur_tf_prefix = LaunchConfiguration("ur_tf_prefix")
    ur_type = LaunchConfiguration("ur_type")
    ur_robot_ip = LaunchConfiguration("ur_robot_ip")
    headless_mode = LaunchConfiguration("headless_mode")
