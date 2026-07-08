#!/usr/bin/env python3
from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_share_directory

from ag_robot_bringup import launch_helpers as lh

import os
import xacro


import rclpy.logging
logger = rclpy.logging.get_logger("ag_robot_description.view_robot.launch")


# https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/rolling/launch/view_ur.launch.py
def launch_setup(context: LaunchContext, *args):
    # robot description
    ag_robot_description_dir = get_package_share_directory("ag_robot_description")

    robot_stack_config = lh.load_yaml(
        package_name="ag_robot_description", file_path=os.path.join("config", "robot_config.yaml")
    )
    logger.info(f"{type(robot_stack_config)}")
    robot_xacro_mappings = lh.build_xacro_args_from_robot_stack(robot_config=robot_stack_config, launch_context=context)
    logger.warn(robot_xacro_mappings)

    xacro_description = os.path.join(ag_robot_description_dir, "urdf", "ag_robot.urdf.xacro")
    xacro_doc = xacro.process_file(input_file_name=xacro_description)
    logger.warn(f"{xacro_doc.toprettyxml()}")


    # rviz
    rviz_config_file = os.path.join(ag_robot_description_dir, "rviz", "view_robot.rviz")
    _node_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="both",
        arguments=["-d", rviz_config_file],
    )

    _to_run = [
        _node_rviz
    ]

    return _to_run


def generate_launch_description():
    declared_configs = [

    ]

    declared_args = [DeclareLaunchArgument(**config) for config in declared_configs]

    ld = LaunchDescription(declared_args + [OpaqueFunction(function=launch_setup)])

    return ld